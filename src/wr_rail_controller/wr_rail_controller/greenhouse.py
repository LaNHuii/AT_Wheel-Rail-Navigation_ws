"""单端温室任务。只接受测量值；不读取 Gazebo 位姿或写入车体状态。"""
from dataclasses import dataclass
from statistics import median
import math
from . import runtime_transition as rt
from wr_person_following.follow_logic import FollowInputs, PersonFollowLogic, ON_RAIL, TARGET_TRACKED


def rail_offsets(lateral,heading):
    """双轨中心线相对车身中线的有符号垂距，依次取前轴、后轴、车前 1 m。"""
    slope=math.sin(heading)
    return tuple(lateral+x*slope for x in (.355,-.355,1.))


def aligned_for_entry(lateral,heading):
    # 26 mm 演示模型的最小静态侧隙估算为 3.4 mm。仅为仿真试验门限。
    front,rear,ahead=rail_offsets(lateral,heading)
    return (abs(heading)<=.004 and max(abs(front),abs(rear))<=.003
            and abs(ahead)<=.005)


def aligned_on_road(lateral,heading):
    # 在仍可纠偏的水泥路面给测距噪声留出余量，近场沿用原有硬限值。
    front,rear,ahead=rail_offsets(lateral,heading)
    return (abs(heading)<=.0035 and max(abs(front),abs(rear))<=.0025
            and abs(ahead)<=.0045)


class AlignmentWindow:
    """相同点云不能重复计数，错误或中断的测量打断连续性。"""
    def __init__(self):
        self.clear()

    def clear(self):
        self.count=0
        self.last=None

    def observe(self,r):
        if r is None or not aligned_for_entry(r[1],r[2]):
            self.clear()
            return False
        stamp=r[5]
        if self.last is not None and (stamp<self.last or stamp-self.last>.22):
            self.clear()
        if stamp!=self.last:
            self.count+=1
            self.last=stamp
        return self.count>=6


@dataclass
class Inputs:
    now: float
    distance: float = 0.  # 轮速积分，前进为正，倒退为负
    ready: bool = False   # 轮速、IMU、点云和舵轮反馈新鲜
    manual: bool = False
    stop: bool = False
    return_home: bool = False
    low: bool = False
    nav: str = 'idle'
    nav_cmd: tuple = (0.,0.,0.)
    road: bool = False
    at_goal: bool = False
    rail: object = None   # (入口距车体原点, 横向, 航向, 置信度, 遮挡, 时间戳)
    person: object = None  # (车头间距, 横向, 是否在移动)
    person_key: object = None  # (session_id, binding_id)，跟踪器内部编号可以更换
    surfaces: int = -1  # 低四位为各承轨辊支承，高四位为胎面碰管，-1 为反馈过期
    wheel_motion: tuple = (0.,0.)  # 四轮横向速度、前后轴差分角速度的积分
    feedback: object = None  # (序号, 状态, 掩码, 接触位, 实测转角)


@dataclass
class Output:
    velocity: tuple = (0.,0.,0.)
    clamp: tuple = ()      # 动作、掩码、序号
    goal: tuple = ()
    cancel_nav: bool = False
    reason: str = ''


class Mission:
    def __init__(self, plan):
        self.plan = plan
        self.order = plan['order']
        if not self.order or any(t not in plan['tracks'] for t in self.order):
            raise ValueError('unknown track or empty task')
        self.index = 0
        self.phase = 'navigate'
        self.home = False
        self.sequence = 0
        self.support_since=None
        self.alignment=AlignmentWindow()
        self.correction=None
        self.settle_until=0.
        self.corrections=0
        self.turn_start=None
        self.last_turn=None
        self.residuals=[]
        self.rear_check=None
        self.expected_mask = 0
        self.sent = False
        self.anchor = None
        self.started = 0.
        self.samples = []
        self.last_scan = None
        self.guide=None
        self.follow = PersonFollowLogic()
        self.transition = None
        self.fault = ''

    @property
    def track(self):
        return self.order[self.index]

    @property
    def goal(self):
        return tuple(self.plan['home'] if self.phase=='home' else
                     self.plan['tracks'][self.track]['approach'])

    def change(self, state, now):
        self.phase, self.started = state, now
        if state in ('wait','navigate','home'):
            self.guide=None
            self.last_scan=None
        self.sent = False
        self.samples.clear()
        self.support_since=None
        self.alignment.clear()
        self.rear_check=None
        self.correction=None
        self.settle_until=0.
        self.corrections=0
        self.turn_start=None
        self.last_turn=None
        self.residuals=[]

    def align_on_road(self,d,r,depth):
        # 零纵向命令不能排除轮胎滑移。入口进入雷达近场盲区后不能再用可见线段
        # 的起点估计入口，只在远场对照锁定的入口与轮速里程。
        if depth<-.80 and depth+r[0]<-.075:
            return self.halt('rail getting closer without encoder travel')
        if d.surfaces<0 or not all(map(math.isfinite,d.wheel_motion)):
            return self.halt('alignment feedback unavailable')
        if d.surfaces>0:
            return self.halt('unexpected rail contact during alignment')
        if self.correction is not None:
            if depth>=-.56:
                return self.halt('correction crossed approach limit')
            start,origin,vy,wz,duration=self.correction
            # 投影到计划运动方向。转向等待期间轮速为零，不能算作已完成的位移。
            dy=d.wheel_motion[0]-origin[0]
            yaw=d.wheel_motion[1]-origin[1]
            progress=(vy*dy+.355**2*wz*yaw)/(vy**2+(.355*wz)**2)
            elapsed=d.now-start
            if elapsed<0. or progress<-.10 or (elapsed>=2.5 and progress<.05):
                return self.halt('alignment wheel motion missing or reversed')
            if elapsed<2.5 and progress<duration-.025:
                return Output(velocity=(0.,vy,wz),reason='encoder correction')
            if self.turn_start is not None and elapsed<2.5 and yaw*wz>0.:
                self.last_turn=(self.turn_start,yaw,d.now)
            self.turn_start=None
            self.correction=None
            self.settle_until=d.now+.50
        if (d.now<self.settle_until or not d.feedback or
                any(not math.isfinite(a) or abs(a)>.02 for a in d.feedback[4])):
            self.alignment.clear()
            self.residuals.clear()
            self.settle_until=max(self.settle_until,d.now)
            return Output(reason='settling steering before new scan')
        if r[5]<self.settle_until:
            return Output(reason='waiting for scan after steering settled')
        if aligned_on_road(r[1],r[2]):
            self.last_turn=None
            self.residuals.clear()
            return None
        self.alignment.clear()
        # 只有连续三帧均未对准才修正。中位数不参与前进放行判断。
        if self.residuals and not 0.<=r[5]-self.residuals[-1][5]<=.22:
            self.residuals.clear()
        if not self.residuals or r[5]!=self.residuals[-1][5]:
            self.residuals.append(r)
        if len(self.residuals)<3:
            return Output(reason='confirming alignment residual')
        dy,yaw=(median(row[i] for row in self.residuals) for i in (1,2))
        self.residuals.clear()
        previous,self.last_turn=self.last_turn,None
        if aligned_on_road(dy,yaw):
            return Output(reason='inconsistent residual, holding position')
        if depth>=-.56 or self.corrections>=5:
            return self.halt('alignment outside margin; stop before further correction')
        # 小余量时分开修正。先转正再重新测横偏，避免两个方向的编码器互相抵消。
        if abs(dy)<=.012 and abs(yaw)<=.035:
            if abs(yaw)>.003:
                dy=0.
                self.turn_start=yaw
                # 只在紧邻的两次同向原地转动之间补偿。轮速推算转角减去回正后
                # 三帧雷达实测的净转角，估计这次调舵、回正和轮胎滑移的合计损失。
                if previous is not None:
                    before,travel,stop=previous
                    loss=travel-(before-yaw)
                    if (0.5<=d.now-stop<=1.5 and before*yaw>0. and travel*yaw>0.
                            and loss*yaw>0. and .001<=abs(loss)<=.012
                            and abs(yaw)<=abs(before)+.002):
                        yaw+=math.copysign(min(abs(loss),abs(yaw),.008),yaw)
            else:
                yaw=0.
            duration=max(.30,abs(dy)/.025,abs(yaw)/.055)
        else:
            duration=max(.50,abs(dy)/.05,abs(yaw)/.10)
        vy,wz=.96*dy/duration,.96*yaw/duration
        self.correction=(d.now,d.wheel_motion,vy,wz,duration)
        self.corrections+=1
        return Output(velocity=(0.,vy,wz),reason='encoder correction')

    def command(self, action, mask, cancel=False):
        self.sequence += 1
        self.expected_mask = mask
        return Output(clamp=(action,mask,self.sequence),cancel_nav=cancel)

    def halt(self, reason):
        was_entry = self.phase in ('enter','abort_zero')
        self.phase = 'fault'
        self.fault = reason
        out = self.command(rt.CLAMP_CANCEL,15,True) if was_entry else Output(cancel_nav=True)
        out.reason = reason
        return out

    def feedback_ok(self, msg):
        return msg and msg[0]==self.sequence and msg[2]==self.expected_mask

    def measured_zero(self, msg):
        return (self.feedback_ok(msg) and msg[1]==rt.CLAMP_IDLE and
                all(abs(x)<=math.radians(.5) for i,x in enumerate(msg[4])
                    if self.expected_mask & (1<<i)))

    def step(self, d):
        if self.phase in ('fault','done'):
            return Output(reason=self.fault or 'home reached')
        if d.manual:
            return self.halt('manual takeover; do not resume previous goal')
        self.home |= d.return_home or d.low
        if self.home and self.phase in ('navigate','wait'):
            self.change('home',d.now)
            return Output(cancel_nav=True)
        if self.home and self.phase=='enter':
            self.change('abort_zero',d.now)
            return self.command(rt.CLAMP_RELEASE,15)
        if self.phase=='follow' and self.home:
            self.change('reverse',d.now)
        if not d.ready or d.stop or not math.isfinite(d.distance):
            if self.phase in ('enter','abort_zero'):
                return self.halt('entry interrupted; re-evaluate before restart')
            return Output(reason='waiting for live sensors or stop clearance')
        if self.phase in ('navigate','home'):
            if not d.road:
                return Output(reason='waiting for road localization')
            if not self.sent:
                if d.nav!='idle':
                    return Output(reason='waiting for navigation cancellation')
                self.sent = True
                return Output(goal=self.goal)
            if d.nav=='failed':
                return self.halt('Nav2 failed')
            if d.nav=='arrived':
                if not d.at_goal:
                    return self.halt('Nav2 pose outside staging tolerance')
                self.change('done' if self.phase=='home' else 'wait',d.now)
            elif d.nav=='running' and all(math.isfinite(x) for x in d.nav_cmd):
                return Output(velocity=d.nav_cmd)
            return Output()
        r=d.rail
        valid=bool(r and all(math.isfinite(x) for x in r) and
                   r[3]>=.62 and not r[4] and abs(r[1])<.32 and abs(r[2])<.28)
        if self.phase in ('wait','follow','reverse'):
            valid=valid and -.02<=d.now-r[5]<=.22
        if self.phase=='wait':
            # 从车头前缘到人的距离加前悬，要求人已越过对应入口。
            if not (d.road and d.at_goal and valid and d.feedback and d.person and
                    d.person_key and d.person_key[1]>0 and
                    d.person[2] and all(map(math.isfinite,d.person[:2])) and
                    abs(d.person[1]-r[1])<.28 and d.person[0]+.46>r[0]+.15
                    and .60<r[0]<1.38 and max(map(abs,d.feedback[4]))<.03):
                self.samples.clear()
                return Output(reason='waiting for person, alignment view and centred wheels')
            if self.guide!=d.person_key or (self.last_scan is not None
                    and not 0.<=r[5]-self.last_scan<=.22):
                self.samples.clear()
                self.guide=d.person_key
            if r[5]!=self.last_scan:
                self.last_scan=r[5]
                self.samples.append(d.distance+r[0])
            if len(self.samples)>=5:
                if max(self.samples)-min(self.samples)>.12:
                    self.samples.clear()
                    return Output(reason='unstable rail endpoint')
                self.anchor = sorted(self.samples)[2]
                self.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig(
                    front_probe_entry_x=-.15, rear_advance_distance=.72,
                    rear_advance_speed=.05, lateral_tolerance=.003,
                    heading_tolerance=.004, alignment_samples=1))
                self.change('enter',d.now)
            return Output()
        if self.anchor is None:
            return self.halt('no measured entry reference')
        depth = d.distance-self.anchor  # 车体中心相对入口，入口内为正
        if self.phase=='abort_zero':
            if self.measured_zero(d.feedback):
                self.change('reverse',d.now)
            elif d.now-self.started>14:
                return self.halt('return zero timeout')
            return Output()
        if self.phase=='enter':
            if d.now-self.started>120:
                return self.halt('entry deadline')
            m=self.transition
            fb=d.feedback
            ok=bool(self.feedback_ok(fb))
            if ok and fb[1]==rt.CLAMP_IDLE:
                ok=bool(self.measured_zero(fb))
            if not valid or not -.02<=d.now-r[5]<=.22:
                self.alignment.clear()
                self.residuals.clear()
                self.turn_start=None
                self.last_turn=None
                if self.correction is not None:
                    self.correction=None
                    self.settle_until=d.now+.50
                if m.phase==rt.REAR_ADVANCE and self.rear_check is None:
                    return self.halt('rail lost during rear advance')
                if m.phase in (rt.FRONT_PROBE,rt.FINAL_PROBE) and ok and fb[1] in (rt.CLAMP_PROBING,2):
                    return self.halt('rail lost during active probe')
                return Output(reason='rail not visible or blocked')
            # 6 帧的计数只在 AlignmentWindow 内进行，20 Hz 的控制循环不代表 20 Hz 的新点云。
            stable=True
            if m.phase in (rt.ALIGN,rt.APPROACH):
                if m.phase==rt.ALIGN or depth<-.56 or self.correction is not None:
                    correction=self.align_on_road(d,r,depth)
                    if correction is not None:
                        return correction
                stable=self.alignment.observe(r)
                if not stable:
                    return Output(reason='waiting for both axles and forward rail direction')
            if m.phase==rt.REAR_ADVANCE:
                if self.rear_check is not None:
                    if d.now-self.rear_check>3.:
                        return self.halt('rear axle alignment not confirmed after steering zero')
                    if not self.measured_zero(fb):
                        self.alignment.clear()
                        return Output(reason='waiting for front steering zero')
                    if not self.alignment.observe(r):
                        return Output(reason='checking axle alignment after front release')
                    self.rear_check=None
                if (self.alignment.last is not None and
                        not 0.<=r[5]-self.alignment.last<=.22):
                    return self.halt('rail scan interrupted during rear advance')
                self.alignment.last=r[5]
                if not aligned_for_entry(r[1],r[2]):
                    return self.halt('rail alignment lost during advance')
                if d.surfaces<0:
                    return self.halt('surface feedback lost during advance')
                if d.surfaces & 0xf0:
                    return self.halt('tire hit rail during advance')
            # 到达近场后入口会移出视野，锁定初始入口，继续用当帧双轨修正方向。
            value=rt.RuntimeTransitionInput(
                estimate_valid=True, traversable=True, entry_x=-depth-.355,
                alignment_permitted=stable,
                lateral_error=r[1], heading_error=r[2], travelled=d.distance,
                feedback_valid=ok, clamp_state=fb[1] if ok else 0,
                clamp_mask=fb[2] if ok else 0, contacts=fb[3] if ok else (False,)*4)
            # 前轴已过入口，必须先退到轨外，再按新扫描对准。
            if m.phase==rt.RETRY_RELEASE and ok and fb[1]==rt.CLAMP_IDLE:
                if depth>-.65:
                    return Output(velocity=(-.04,0.,0.),reason='back out before alignment')
                if not d.road or abs(r[0]+depth)>.22:
                    return self.halt('cannot confirm retry staging pose')
                self.anchor=d.distance+r[0]
            if m.phase==rt.FINAL_PROBE and self.support_since is not None:
                if d.surfaces<0 or d.surfaces & 0xf0 or d.surfaces & 12 != 12:
                    return self.halt('rear support lost before final probe')
                if d.now-self.support_since<.2:
                    return Output(reason='checking rear roller support')
                self.support_since=None
            prev=m.phase
            o=m.update(value)
            if prev!=m.phase:
                self.alignment.clear()
            if prev==rt.FRONT_RELEASE and m.phase==rt.REAR_ADVANCE:
                self.rear_check=d.now
            if prev==rt.ALIGN and m.phase==rt.APPROACH:
                # 原地回正时转向轴有偏心，下一帧必须重新检查，避免带着偏航推进。
                o.vy=o.wz=0.
            if prev==rt.APPROACH:
                o.vy=o.wz=0.
            if prev==rt.REAR_ADVANCE and m.phase==rt.FINAL_PROBE:
                # 到达设定里程只能停车。左右后辊均有支承且无轮胎碰管才准许探测。
                if d.surfaces<0 or d.surfaces & 0xf0 or d.surfaces & 12 != 12:
                    return self.halt('rear roller support missing at end of advance')
                if self.support_since is None:
                    self.support_since=d.now
                return Output(reason='checking rear roller support')
            if o.failed:
                return self.halt(o.reason)
            if o.done:
                self.follow.start()
                self.change('follow',d.now)
                return Output()
            if o.clamp_action:
                return self.command(o.clamp_action,o.module_mask)
            return Output(velocity=(o.vx,o.vy,o.wz),reason=o.reason)
        if self.phase=='follow':
            if depth>=self.plan['tracks'][self.track]['stop_m']:
                self.change('reverse',d.now)
                return Output()
            if (not valid or not d.person or not all(map(math.isfinite,d.person[:2]))
                    or abs(d.person[1])>.38 or abs(r[1])>.06 or abs(r[2])>.10):
                return Output(reason='person or rail unavailable')
            if not self.guide or self.guide!=d.person_key:
                return Output(reason='waiting for the original guide')
            gap,_,moving=d.person
            result=self.follow.update(FollowInputs(
                now=d.now,chassis_mode=ON_RAIL,chassis_ok=True,safety_fresh=True,
                target_state=TARGET_TRACKED,target_session_id=self.guide[0],
                binding_id=self.guide[1],activity=1 if moving else 2,
                longitudinal_distance=gap,nearest_body_distance=gap))
            return Output(velocity=(result.vx if depth>.52 or result.vx>0 else 0.,0.,0.))
        if self.phase=='reverse':
            # 仅限受控仿真。车尾无传感器，不把前视点云解释为后方畅通。
            if d.now-self.started>130:
                return self.halt('reverse deadline')
            if not valid or abs(r[1])>.06 or abs(r[2])>.10:
                return Output(reason='lost rail on return')
            if depth<=-.90:
                if d.surfaces!=0:
                    return self.halt('exit surface contact or missing feedback')
                if not d.road or r[0]<.76 or abs(r[0]+depth)>.22:
                    return self.halt('odometry and measured exit disagree')
                self.change('clear',d.now)
                return self.command(rt.CLAMP_RELEASE,15)
            return Output(velocity=(-.05,0.,0.))
        if self.phase=='clear':
            if self.measured_zero(d.feedback) and d.road and d.surfaces==0:
                self.anchor=None
                if self.home or self.index+1==len(self.order):
                    self.change('home',d.now)
                else:
                    self.index+=1
                    self.change('navigate',d.now)
            elif d.now-self.started>14:
                return self.halt('exit zero or road pose unavailable')
            return Output()
        return self.halt('invalid state')
