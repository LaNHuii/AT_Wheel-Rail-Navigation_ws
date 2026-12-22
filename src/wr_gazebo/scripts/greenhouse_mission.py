#!/usr/bin/python3
"""Gazebo 专用调度。输入来自传感器、Nav2 及模拟人物，不提供实车启动入口。"""
import math
import csv
import os
from pathlib import Path
import yaml
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, String, UInt8
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from wr_interfaces.msg import (ChassisState, RailClampFeedback, RailClampCommand,
                               RailEntryEstimate, TrackedPerson)
from wr_rail_controller.greenhouse import Mission, Inputs, rail_offsets

NAMES=('front_left','front_right','rear_right','rear_left')
SIGNS=(-1,1,-1,-1)


def wheel_twist(msg, radii):
    ix={s:i for i,s in enumerate(msg.name)}
    pairs=[]
    for prefix,sign,radius in zip(NAMES,SIGNS,radii):
        steer=msg.position[ix[prefix+'_steering_joint']]
        speed=msg.velocity[ix[prefix+'_wheel_joint']]*sign*radius
        pairs.append((speed*math.cos(steer),speed*math.sin(steer)))
    vx,vy=zip(*pairs)
    # FL、FR 在前轴，RR、RL 在后轴。前后轴横向速度差除以轴距。
    return sum(vx)/4, sum(vy)/4, (sum(vy[:2])-sum(vy[2:]))/(2*.71)


def rolling_for_correction(msg, correction, half_track):
    """不要把偏心轮调舵时的被动滚动算作主动纠偏。角度等价解相差 π。"""
    if correction is None:
        return False
    _,_,vy,wz,_=correction
    ix={name:i for i,name in enumerate(msg.name)}
    for name,x,y in zip(NAMES,(.355,.355,-.355,-.355),
                        (half_track,-half_track,-half_track,half_track)):
        vx_i,vy_i=-wz*y,vy+wz*x
        a=msg.position[ix[name+'_steering_joint']]
        if not math.isfinite(a) or abs(math.sin(a-math.atan2(vy_i,vx_i)))>.035:
            return False
    return True


def stamp(t):
    return t.sec+t.nanosec*1e-9


class Greenhouse(Node):
    def __init__(self):
        super().__init__('greenhouse_mission')
        with open(self.declare_parameter('plan','').value,encoding='utf-8') as f:
            plan=yaml.safe_load(f)
        self.m=Mission(plan)
        self.fake=self.declare_parameter('simulate_person',True).value
        self.nav=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self)
        self.nav_state='idle'
        self.stage='localization'
        self.pending_start=None
        self.live_since=None
        self.managers={k:self.create_client(ManageLifecycleNodes,
                        f'/lifecycle_manager_{k}/manage_nodes')
                       for k in ('localization','navigation')}
        self.goal_handle=None
        self.pending_cancel=False
        self.last={}
        self.flags={'manual':False,'stop':False,'low':False,'return':False}
        self.distance=0.
        self.wheel_motion=(0.,0.)
        self.half_track=self.declare_parameter('half_track',.361).value
        self.rolling=False
        self.steer_angles=[0.]*4
        self.joint_time=None
        self.imu_z=0.
        self.last_phase=''
        self.last_log=-10.
        folder=Path(os.environ.get('ROS_LOG_DIR','/tmp'))
        self.entry_file=(folder/'entry_alignment.csv').open('w',newline='',buffering=1)
        self.entry_log=csv.writer(self.entry_file)
        self.entry_log.writerow(('sim_s','track','phase','scan_s','dy_m','yaw_rad',
                                 'front_mm','rear_mm','ahead_mm','good_scans','depth_m',
                                 'vx','vy','wz','surfaces','reason','wheel_y_m','wheel_yaw_rad','corrections','rolling',
                                 'fl_rad','fr_rad','rr_rad','rl_rad'))
        self.last_feedback=None
        self.velocity=self.create_publisher(Twist,'/mission/velocity',10)
        self.request=self.create_publisher(RailClampCommand,'rail_clamp_request',10)
        self.status=self.create_publisher(String,'/mission/status',10)
        self.track=self.create_publisher(String,'/mission/track',10)
        self.chassis=self.create_publisher(ChassisState,'chassis_state',10)
        self.create_subscription(JointState,'joint_states',self.joints,qos_profile_sensor_data)
        self.create_subscription(Imu,'imu/data_raw',self.imu,qos_profile_sensor_data)
        self.create_subscription(UInt8,'/sim/rail_surfaces',lambda msg:self.record('surfaces',msg),1)
        for topic,kind,key in [('cmd_vel_navigation',Twist,'nav'),
                               ('rail_entry_estimate',RailEntryEstimate,'rail'),
                               ('rail_clamp_feedback',RailClampFeedback,'fb'),
                               ('tracked_person',TrackedPerson,'person')]:
            self.create_subscription(kind,topic,lambda v,k=key:self.record(k,v),10)
        for key,topic in [('stop','/sim/stop'),('manual','/sim/manual_override'),
                          ('low','/sim/low_battery'),('return','/mission/return_home')]:
            self.create_subscription(Bool,topic,lambda v,k=key:self.flag(k,v.data),10)
        if self.fake:
            self.people=self.create_publisher(TrackedPerson,'tracked_person',10)
            self.create_timer(.1,self.simulate)
        self.create_timer(.05,self.tick)

    def now_s(self):
        return self.get_clock().now().nanoseconds*1e-9

    def flag(self,key,value):
        self.flags[key]=value
        if value and key=='manual':
            self.velocity.publish(Twist())
            self.emit(self.m.halt('manual takeover'))
        if value and key in ('return','low'):
            self.m.home=True

    def record(self,key,value):
        t=stamp(value.header.stamp) if hasattr(value,'header') else self.now_s()
        self.last[key]=(t,value)
        if key=='fb' and (value.sequence_id,value.state)!=self.last_feedback:
            self.last_feedback=(value.sequence_id,value.state)
            self.get_logger().info('seq=%d state=%d mask=%x hold=%s angle_deg=%s torque=%s'%(
                value.sequence_id,value.state,value.active_module_mask,
                [round(v,2) for v in value.contact_hold_time],
                [round(math.degrees(v),1) for v in value.steering_angle],
                [round(v,2) for v in value.steering_torque]))

    def fresh(self,key,timeout=.32):
        t,v=self.last.get(key,(-1.,None))
        return v if -.02<=self.now_s()-t<=timeout else None

    def imu(self,v):
        if math.isfinite(v.angular_velocity.z):
            self.imu_z=v.angular_velocity.z
            self.record('imu',v)

    def joints(self,v):
        # 仿真通过关节转速模拟编码器。不读取 /gazebo/model_states。
        depth=self.distance-self.m.anchor if self.m.anchor is not None else -10.
        radii=[.04 if depth+x>.10 else .0935 for x in (.355,.355,-.355,-.355)]
        if self.m.phase=='enter' and self.m.transition.phase=='rear_advance':
            radii=[.04,.04,.0935,.0935]
        try:
            vx,vy,wz=wheel_twist(v,radii)
            self.rolling=rolling_for_correction(v,self.m.correction,self.half_track)
            self.steer_angles=[v.position[v.name.index(n+'_steering_joint')] for n in NAMES]
        except (KeyError,IndexError):
            return
        if not all(map(math.isfinite,(vx,vy,wz))):
            return
        t=stamp(v.header.stamp)
        if self.joint_time is not None and 0<t-self.joint_time<.20:
            dt=t-self.joint_time
            self.distance+=vx*dt
            if self.rolling:
                self.wheel_motion=(self.wheel_motion[0]+vy*dt,self.wheel_motion[1]+wz*dt)
        self.joint_time=t
        self.record('joints',v)
        c=ChassisState()
        c.header=v.header
        c.header.frame_id='base_link'
        c.enabled=not self.flags['manual']
        c.active_control_source=c.SOURCE_AUTONOMOUS if c.enabled else c.SOURCE_MANUAL
        c.active_mode={'enter':1,'follow':2,'reverse':3,'clear':3,'abort_zero':3}.get(self.m.phase,0)
        c.measured_twist.linear.x=vx
        c.measured_twist.linear.y=vy
        c.measured_twist.angular.z=self.imu_z
        self.chassis.publish(c)

    def simulate(self):
        # 沿目标作物行运动的相对人物输入。进轨时先留出机械动作距离。
        if self.m.phase not in ('wait','enter','follow'):
            return
        dt=self.now_s()-self.m.started
        if self.m.phase=='wait' and dt<2:
            return
        gap=1.85
        if self.m.anchor is not None:
            progress=self.distance-self.m.anchor
            gap=1.26-progress+(.10*dt if self.m.phase=='follow' else 0.)
        p=TrackedPerson()
        p.header.stamp=self.get_clock().now().to_msg()
        p.header.frame_id='base_link'
        p.binding_id=1
        p.tracking_state=p.TRACKED
        p.activity=p.MOVING
        p.longitudinal_distance=p.nearest_body_distance=float(max(.05,gap))
        p.position.x=gap+.46
        p.original_target=True
        self.people.publish(p)

    def goal_reply(self,future):
        handle=future.result()
        if handle is None or not handle.accepted:
            self.nav_state='idle' if self.pending_cancel else 'failed'
            self.pending_cancel=False
            return
        self.goal_handle=handle
        self.nav_state='running'
        handle.get_result_async().add_done_callback(self.goal_result)
        if self.pending_cancel:
            handle.cancel_goal_async()

    def goal_result(self,future):
        self.goal_handle=None
        if self.pending_cancel:
            self.nav_state='idle'
        else:
            self.nav_state=('arrived' if future.result().status==GoalStatus.STATUS_SUCCEEDED
                            else 'failed')
        self.pending_cancel=False

    def pose(self):
        self.pose_status='missing'
        try:
            tf=self.tf.lookup_transform('map','base_footprint',rclpy.time.Time())
        except TransformException:
            return False,False
        age=self.now_s()-stamp(tf.header.stamp)
        if abs(age)>.65:
            self.pose_status=f'stale({age:.2f}s)'
            return False,False
        x,y=tf.transform.translation.x,tf.transform.translation.y
        q=tf.transform.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.pose_status=f'({x:.3f},{y:.3f},{yaw:.3f})'
        plan=self.m.plan
        half=plan['road_width']/2
        cross=plan['cross_start']
        margin=.60
        road=((abs(x)<half-margin and -half+margin<y<cross+2*half-margin)
              or (abs(x)<plan['cross_half']-margin and cross+margin<y<cross+2*half-margin))
        a,b,c=self.m.goal
        return road,math.hypot(x-a,y-b)<.26 and abs(math.remainder(c-yaw,2*math.pi))<.15

    def emit(self,out):
        cmd=Twist()
        cmd.linear.x,cmd.linear.y,cmd.angular.z=map(float,out.velocity)
        self.velocity.publish(cmd)
        if out.cancel_nav:
            if self.nav_state in ('pending','running'):
                self.pending_cancel=True
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
            else:
                self.nav_state='idle'
        if out.goal:
            x,y,yaw=out.goal
            g=NavigateToPose.Goal()
            g.pose.header.frame_id='map'
            g.pose.header.stamp=self.get_clock().now().to_msg()
            g.pose.pose.position.x=float(x)
            g.pose.pose.position.y=float(y)
            g.pose.pose.orientation.z=math.sin(yaw/2)
            g.pose.pose.orientation.w=math.cos(yaw/2)
            self.nav_state='pending'
            self.last.pop('nav',None)
            self.nav.send_goal_async(g).add_done_callback(self.goal_reply)
        if out.clamp:
            c=RailClampCommand()
            c.header.stamp=self.get_clock().now().to_msg()
            c.action,c.module_mask,c.sequence_id=out.clamp
            c.max_probe_angle=math.radians(45.)
            c.probe_angular_speed=math.radians(10.)
            c.timeout=12.
            self.request.publish(c)

    def start_stack(self,t,live,road):
        # 仅在温室任务启动时请求一次，服务响应成功后才能进入下一阶段。
        # 启动失败可能留下部分已激活的节点，禁止重复发送 STARTUP。
        if self.stage in ('active','failed'):
            return self.stage=='active'
        if self.pending_start is not None:
            if not self.pending_start.done():
                return False
            try:
                ok=self.pending_start.result().success
            except Exception as exc:
                self.get_logger().error(f'{self.stage} service failed: {exc}')
                ok=False
            self.pending_start=None
            if not ok:
                self.get_logger().error(f'{self.stage} startup failed; motion inhibited')
                self.stage='failed'
                return False
            self.stage='navigation' if self.stage=='localization' else 'active'
            self.get_logger().info(f'Nav2 startup stage={self.stage}')
            return self.stage=='active'
        if not live:
            self.live_since=None
            return False
        if self.live_since is None:
            self.live_since=t
        client=self.managers[self.stage]
        if (t-self.live_since<1. or not client.service_is_ready()
                or (self.stage=='navigation' and not road)):
            return False
        req=ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        self.pending_start=client.call_async(req)
        self.get_logger().info(f'Starting {self.stage}')
        return False

    def tick(self):
        t=self.now_s()
        road,at_goal=self.pose()
        d=Inputs(t,distance=self.distance,wheel_motion=self.wheel_motion,manual=self.flags['manual'],stop=self.flags['stop'],
                 low=self.flags['low'],return_home=self.flags['return'],
                 nav=self.nav_state,road=road,at_goal=at_goal)
        surfaces=self.fresh('surfaces',.12)
        if surfaces is not None:
            d.surfaces=surfaces.data
        v=self.fresh('nav',.2)
        if v:
            d.nav_cmd=(v.linear.x,v.linear.y,v.angular.z)
        r=self.fresh('rail',.45)
        if r and r.traversability in (r.PASSABLE,r.BLOCKED):
            d.rail=(r.entry_pose.pose.position.x,r.lateral_error,r.heading_error,
                    r.confidence,r.traversability==r.BLOCKED,stamp(r.header.stamp))
        f=self.fresh('fb')
        if f:
            d.feedback=(f.sequence_id,f.state,f.active_module_mask,f.contact_confirmed,
                        f.steering_angle)
        p=self.fresh('person')
        if p and p.tracking_state==p.TRACKED and p.binding_id:
            d.person_key=(p.session_id,p.binding_id)
            d.person=(p.longitudinal_distance,p.lateral_offset,p.activity==p.MOVING)
        d.ready=bool(self.fresh('joints') and self.fresh('imu') and f and r
                     and r.traversability!=r.SENSOR_FAULT)
        if not self.start_stack(t,d.ready,road):
            d.ready=False
        if self.m.phase in ('navigate','home') and not self.nav.server_is_ready():
            d.ready=False
        before=self.m.phase
        out=self.m.step(d)
        if before!=self.m.phase and self.nav_state=='arrived':
            self.nav_state='idle'
        self.emit(out)
        self.track.publish(String(data=self.m.track))
        phase=self.m.phase
        if phase=='enter':
            phase+='/'+self.m.transition.phase
            scan=['']*6
            if d.rail:
                scan=[d.rail[5],d.rail[1],d.rail[2]]+[
                    1000*v for v in rail_offsets(d.rail[1],d.rail[2])]
            self.entry_log.writerow([round(t,3),self.m.track,phase,*scan,self.m.alignment.count,
                self.distance-self.m.anchor,*out.velocity,d.surfaces,out.reason,*self.wheel_motion,self.m.corrections,
                int(self.rolling),*self.steer_angles])
        if phase!=self.last_phase or t-self.last_log>1.:
            msg=f'{self.m.track} {phase} s={self.distance:.2f} m {out.reason}'
            self.status.publish(String(data=msg))
            sensors=','.join(k for k in ('joints','imu','fb','person') if self.fresh(k))
            rail=(f'{r.traversability}/{r.confidence:.2f} x={r.entry_pose.pose.position.x:.3f}'
                  f' dy={r.lateral_error:.3f} yaw={r.heading_error:.3f} {r.reason}' if r else 'missing')
            axes=''
            if d.rail:
                front,rear,ahead=rail_offsets(r.lateral_error,r.heading_error)
                axes=(f' front_mm={1000*front:.2f} rear_mm={1000*rear:.2f}'
                      f' ahead_mm={1000*ahead:.2f} good_scans={self.m.alignment.count}')
            self.get_logger().info(
                f't={t:.2f} {msg} live={sensors} map={self.pose_status} road={int(road)} '
                f'stack={self.stage} surfaces={d.surfaces:#04x} nav={self.nav_state}/{int(self.nav.server_is_ready())} '
                f'cmd={tuple(round(float(x),3) for x in out.velocity)} rail={rail}{axes}')
            self.last_log=t
            self.last_phase=phase


def main():
    rclpy.init()
    node=Greenhouse()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.velocity.publish(Twist())
            rclpy.shutdown()
        node.entry_file.close()
        node.destroy_node()


if __name__=='__main__':
    main()
