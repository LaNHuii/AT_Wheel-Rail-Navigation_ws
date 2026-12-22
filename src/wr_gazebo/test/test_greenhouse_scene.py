"""Launch 组装、SDF 对象关系及局部射线与双圆管交点测试；不启动 Gazebo。"""
import importlib.util
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET
import numpy as np
import pytest
from launch import LaunchContext
import yaml
from wr_rail_perception.rail_geometry import RailGeometryConfig,detect_rail_geometry

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'launch'))
from rail_simulation import build_rail_robot_description

def load(name,path):
    spec=importlib.util.spec_from_file_location(name,PKG/path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def test_scene_and_nodes():
    launch=load('greenhouse_sim','launch/greenhouse.launch.py')
    load('greenhouse_ros','scripts/greenhouse_mission.py')
    for bench in ['false','true']:
        ctx=LaunchContext()
        ctx.launch_configurations.update(gui='false',bench=bench,simulate_person='true',module_y_offset='0.028')
        assert launch.setup(ctx)
    plan=yaml.safe_load((PKG/'config/greenhouse.yaml').read_text())
    root=ET.parse(PKG/'worlds/greenhouse.world')
    models={m.attrib['name'] for m in root.findall('.//model')}
    assert len(plan['tracks'])==6
    for key in plan['tracks']:
        for side in ('left','right'):
            assert {key+'_'+side+'_entry_ramp',key+'_'+side+'_rail'}<=models

def test_only_disk_and_real_sensors():
    model=ET.fromstring(build_rail_robot_description(
        str(PKG/'urdf/wr_chassis_gazebo.urdf.xacro'),.028,True,True))
    contacts=model.findall(".//sensor[@type='contact']")
    assert len(contacts)==4
    for c in contacts:
        assert len(c.findall('contact/collision'))==1
        assert 'flange' in c.findtext('contact/collision')
    assert model.find(".//sensor[@type='ray']/plugin/output_type").text=='sensor_msgs/PointCloud2'
    assert model.find(".//sensor[@type='imu']") is not None

def ray_hits(entry,offset=0.,heading=0.,seed=91,pitch=0.,lift=0.):
    # 简化前方 ROI。平地 + 入口斜轨 + 水平双圆管，取每条射线最先相交的表面。
    h,v=np.meshgrid(np.linspace(-math.pi,math.pi,720),np.linspace(-.55,.85,56))
    x,y,z=(np.cos(h)*np.cos(v)).ravel(),(np.sin(h)*np.cos(v)).ravel(),np.sin(v).ravel()
    c,s=math.cos(math.radians(20)),math.sin(math.radians(20))
    x,z=x*c+z*s,-x*s+z*c
    cp,sp=math.cos(pitch),math.sin(pitch)
    x0,z0=.385*cp-.355*sp,.253+lift+.385*sp+.355*cp
    dx,dz=x*cp-z*sp,x*sp+z*cp
    hit=np.where(dz<0,-z0/dz,100.)
    c,s=math.cos(heading),math.sin(heading)
    u0,v0=x0*c,-x0*s
    du,dv=dx*c+y*s,y*c-dx*s
    for side in [offset-.3,offset+.3]:
        for start,end,m,b in [(entry,entry+.7,.025/.7,.025),(entry+.7,entry+5.7,0.,.05)]:
            k=math.hypot(1,m)
            a1=(z0-b-m*(u0-start))/k
            a2=(dz-du*m)/k
            A=dv*dv+a2*a2
            B=(v0-side)*dv+a1*a2
            C=(v0-side)**2+a1*a1-.025**2
            D=B**2-A*C
            t=(-B-np.sqrt(np.maximum(D,0)))/A
            ok=(t>0)&(D>=0)&(u0+du*t>=start)&(u0+du*t<=end)
            hit[ok]=np.minimum(hit[ok],t[ok])
    hit+=np.random.default_rng(seed).normal(0,.002,len(x))
    return np.column_stack((.385+x*hit,y*hit,.355+z*hit))[hit<20]

@pytest.mark.parametrize('entry,dy',[(.95,0),(.95,.12),(.95,-.10),(.20,0),(-.52,0),(-3.35,0)])
def test_cloud_entry(entry,dy):
    cfg=RailGeometryConfig(roi_min_x=.65,roi_max_x=3.85,roi_half_width=.82,
        minimum_line_points=15,line_distance_threshold=.027,minimum_visible_length=.68,maximum_heading=.32)
    r=detect_rail_geometry(ray_hits(entry,dy),cfg)
    assert r.detected and not r.blocked and r.confidence>=.62
    assert abs(r.lateral_error-dy)<.015
    assert abs(r.heading)<.025
    if entry>.9:
        assert abs(r.entry_x-entry)<.10


def test_bench_rejects_stale_sequence_and_partial_holds():
    from types import SimpleNamespace
    b=load('static_bench','scripts/greenhouse_bench.py')
    msg=b.Fb()
    msg.header.stamp.sec=5
    msg.sequence_id=101
    msg.active_module_mask=15
    msg.state=b.Fb.PROBE_CONFIRMED
    msg.contact_confirmed=[True]*4
    msg.contact_hold_time=[3.]*4
    node=SimpleNamespace(index=2,sample=msg,now=lambda:5.,last_joint=5.,sent=1.,
        steps=b.Bench.steps,finished=False,failed=False,pub=SimpleNamespace(get_subscription_count=lambda:1),
        get_logger=lambda:SimpleNamespace(info=lambda *_:None))
    b.Bench.tick(node)
    assert node.index==2
    msg.sequence_id=103
    msg.contact_hold_time=[3.,3.,2.9,3.]
    b.Bench.tick(node)
    assert node.index==2
    msg.contact_hold_time=[3.]*4
    b.Bench.tick(node)
    assert node.index==3 and node.sent is None


def test_greenhouse_does_not_start_legacy_four_wheel_probe():
    launch=load('greenhouse_params','launch/greenhouse.launch.py')
    p=launch.controller_parameters()
    assert launch.controller_parameters(.026)["module_y"]==pytest.approx([.361,-.361,-.361,.361])
    assert p['initial_mode']==0 and not p['auto_start_probe']
    assert p['use_simulated_joint_effort'] and p['use_sim_time']
    assert not p['straighten_after_simulated_contact']
    assert p['hard_effort_limit']==35. and p['contact_hold_duration']==3.
    assert p['clamp_directions']==[-1.,1.,1.,-1.]


def test_bench_first_command_requires_two_seconds_and_targets_front():
    from types import SimpleNamespace
    module=load('check_start','scripts/greenhouse_bench.py')
    fb=module.Fb()
    sent=[]
    node=SimpleNamespace(sample=fb,sent=None,finished=False,index=0,steps=module.Bench.steps,
        stable=None,pub=SimpleNamespace(get_subscription_count=lambda:1),
        send=lambda action,mask:sent.append((action,mask)))
    for i in range(41):
        t=i*.05
        node.now=lambda:t
        node.last_joint=t+.008
        fb.header.stamp.sec=i//20
        fb.header.stamp.nanosec=(i%20)*50000000
        module.Bench.tick(node)
        if i<40:
            assert sent==[]
    assert sent==[(module.Cmd.START_PROBE,3)]


def test_bench_audit_is_measurement_only():
    import csv
    from io import StringIO
    from types import SimpleNamespace
    module=load('check_trace','scripts/greenhouse_bench.py')
    fb=module.Fb()
    fb.steering_torque=[-2.,3.,0.,0.]
    output=StringIO()
    node=SimpleNamespace(finished=False,writer=csv.writer(output),last_report=0.,
        sent=0.,pose=[float('nan')]*7,support=[1.,1.,0.,0.])
    module.Bench.receive(node,fb)
    row=next(csv.reader(StringIO(output.getvalue())))
    assert len(row)==39 and list(map(float,row[19:23]))==[-2.,3.,0.,0.]


def test_solver_only_accepts_target_flange():
    from types import SimpleNamespace
    match=load('check_pairs','scripts/simulated_rail_contact.py').is_rail_contact
    def pair(robot,rail):
        return SimpleNamespace(collision1_name=robot,collision2_name=rail)
    flange='wheel_rail_chassis::front_left_wheel_link::front_left_wheel_link_fixed_joint_lump__rail_flange_collision_collision_2'
    rail='R1_left_rail::link::collision'
    assert match(pair(flange,rail),0,'R1',True)
    assert match(pair('greenhouse::'+rail,flange),0,'R1',True)
    assert not match(pair(flange,rail),1,'R1',True)
    assert not match(pair(flange,rail),0,'L1',True)
    assert not match(pair(flange.replace('flange','roller'),rail),0,'R1',True)
    assert not match(pair(flange,rail.replace('left','right')),0,'R1',True)
    assert not match(pair(flange,rail.replace('rail','stand')),0,'R1',True)


def test_solver_rejects_replayed_contacts_and_accepts_current_pair():
    from types import SimpleNamespace
    import rclpy.time
    from gazebo_msgs.msg import ContactsState,ContactState
    from builtin_interfaces.msg import Time
    mod=load('check_solver','scripts/simulated_rail_contact.py')
    n=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:rclpy.time.Time(seconds=6)),
        track='R1',solver=True,require_track=True,seen_pairs=set(),collision_received_at=[None]*4,
        collision_contacts=[False]*4,last_positive_collision_at=[None]*4,
        get_logger=lambda:SimpleNamespace(info=lambda *_:None))
    msg=ContactsState()
    msg.states=[ContactState(collision1_name='wheel_rail_chassis::front_left_wheel_link::rail_flange_collision',
                             collision2_name='R1_left_rail::link::collision')]
    msg.header.stamp=Time(sec=5)
    mod.SimulatedRailContact.on_collision(n,0,msg)
    assert not any(n.collision_contacts)
    msg.header.stamp=Time(sec=6)
    mod.SimulatedRailContact.on_collision(n,0,msg)
    assert n.collision_contacts==[True,False,False,False]


@pytest.mark.parametrize('state,expected',[(4,True),(5,False),(6,False),(7,False)])
def test_batch_next_run_only_after_timeout_and_measured_zero(state,expected):
    from types import SimpleNamespace
    b=load('sweep_bench','scripts/greenhouse_bench.py')
    msg=b.Fb()
    msg.header.stamp.sec=5
    msg.sequence_id=101
    msg.active_module_mask=3
    msg.state=state
    logger=SimpleNamespace(info=lambda *_:None,error=lambda *_:None)
    n=SimpleNamespace(index=0,sample=msg,now=lambda:5.,last_joint=5.,sent=1.,
        steps=b.Bench.steps,finished=False,failed=False,pub=SimpleNamespace(get_subscription_count=lambda:1),
        get_logger=lambda:logger,batch=True,next_trial=False)
    b.Bench.tick(n)
    assert not n.next_trial
    if expected:
        n.sent=4.
        msg.sequence_id=102
        msg.state=msg.IDLE
        msg.steering_angle=[.01]*4
        b.Bench.tick(n)
        assert not n.next_trial
        msg.steering_angle=[.002]*4
        b.Bench.tick(n)
    assert n.finished and n.next_trial==expected


def test_contact_trace_cap_preserves_feedback():
    import csv
    import io
    import rclpy.time
    from types import SimpleNamespace
    from builtin_interfaces.msg import Time
    from gazebo_msgs.msg import ContactsState, ContactState
    from geometry_msgs.msg import Vector3
    mod=load('check_capped_solver','scripts/simulated_rail_contact.py')
    trace=io.StringIO()
    n=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:rclpy.time.Time(seconds=6)),
        track='R1',solver=True,require_track=True,seen_pairs=set(),collision_received_at=[None]*4,
        collision_contacts=[False]*4,last_positive_collision_at=[None]*4,
        trace=trace,writer=csv.writer(trace),trace_rows=255,trace_limit=1,
        get_logger=lambda:SimpleNamespace(info=lambda *_:None))
    msg=ContactsState()
    msg.header.stamp=Time(sec=6)
    msg.states=[ContactState(collision1_name='wheel_rail_chassis::front_left_wheel_link::rail_flange_collision',
                             collision2_name='R1_left_rail::link::collision',
                             contact_positions=[Vector3()], contact_normals=[Vector3(y=1.)], depths=[.001])]
    mod.SimulatedRailContact.on_collision(n,0,msg)
    assert trace.closed and n.collision_contacts[0]
    n.collision_contacts[0]=False
    mod.SimulatedRailContact.on_collision(n,0,msg)
    assert n.collision_contacts[0] and n.trace_rows==256


@pytest.mark.parametrize('success',[True,False])
def test_mission_waits_for_stack_activation(success):
    from concurrent.futures import Future
    from types import SimpleNamespace
    g=load('greenhouse_navigation','scripts/greenhouse_mission.py')
    sent=[]
    def client(name):
        def start(req):
            assert req.command==req.STARTUP
            sent.append(name)
            return Future()
        return SimpleNamespace(service_is_ready=lambda:True,call_async=start)
    n=SimpleNamespace(stage='localization',pending_start=None,live_since=None,
        managers={k:client(k) for k in ['navigation','localization']},
        get_logger=lambda:SimpleNamespace(info=lambda _:None,error=lambda _:None))
    def run(t,live=True,road=False):
        return g.Greenhouse.start_stack(n,t,live,road)
    assert not run(0) and not run(.8,False) and not run(1.5) and not sent
    assert not run(2.6) and not run(2.8) and sent==['localization']
    n.pending_start.set_result(SimpleNamespace(success=success))
    assert not run(3) and not run(4) and sent==['localization']
    assert not run(5,road=True)
    if success:
        assert sent==['localization','navigation']
        n.pending_start.set_result(SimpleNamespace(success=True))
        assert run(6,road=True) and run(7,road=True) and len(sent)==2
    else:
        assert n.stage=='failed' and not run(6,road=True) and len(sent)==1


@pytest.mark.parametrize("entry,dy,yaw",[(.95,.118,-.077),(.95,-.11,.07),(.95,.0,.0),
                                          (.2,-.008,.026),(-.52,0.,.0),(-3.35,0.,.0)])
def test_pipe_fit_with_measured_direction(entry,dy,yaw):
    cfg=RailGeometryConfig(roi_min_x=.65,roi_max_x=3.85,roi_half_width=.82,
        minimum_line_points=15,line_distance_threshold=.027,minimum_visible_length=.68,
        maximum_heading=.32,pipe_radius=.025)
    for seed in (12,42,91):
        r=detect_rail_geometry(ray_hits(entry,dy,yaw,seed),cfg)
        assert r.detected and r.confidence>.62 and not r.blocked
        assert abs(r.lateral_error-dy)<.003 and abs(r.heading-yaw)<.0015
    cloud=ray_hits(entry,dy,yaw)
    assert not detect_rail_geometry(cloud[cloud[:,1]>0],cfg).detected


def test_wheel_motion_reconstruction():
    from types import SimpleNamespace
    from wr_rail_controller.swerve_math import calculate_swerve_commands
    mod=load('wheel_reconstruction','scripts/greenhouse_mission.py')
    for cmd in [(0.,.04,-.029),(0.,0.,.06),(.05,0.,0.)]:
        steer,omega=calculate_swerve_commands([.355,.355,-.355,-.355],
            [.361,-.361,-.361,.361],.0935,2.88,30.,*cmd,[0.]*4)
        names=[n+role for role in ['_steering_joint','_wheel_joint'] for n in mod.NAMES]
        msg=SimpleNamespace(name=names,position=steer+[0.]*4,
                            velocity=[0.]*4+[w*k for w,k in zip(omega,mod.SIGNS)])
        assert mod.wheel_twist(msg,[.0935]*4)==pytest.approx(cmd)


@pytest.mark.parametrize('entry,pitch,lift',[(.2,.003,.001),(-.1,.016,.006),
                                            (-.36,.030,.011),(-.52,.024,.013)])
def test_ramp_pitch_does_not_hide_yaw(entry,pitch,lift):
    cfg=RailGeometryConfig(roi_min_x=.65,roi_max_x=3.85,roi_half_width=.82,
        minimum_line_points=15,line_distance_threshold=.027,minimum_visible_length=.68,
        maximum_heading=.32,pipe_radius=.025)
    for yaw in (0.,.026):
        cloud=ray_hits(entry,-.008,yaw,seed=3,pitch=pitch,lift=lift)
        r=detect_rail_geometry(cloud,cfg)
        assert r.detected and not r.blocked and r.confidence>=.62
        assert abs(r.lateral_error+.008)<.002 and abs(r.heading-yaw)<.001


def test_correction_report_separates_steering_and_rolling():
    import csv
    import io
    import runpy
    report=runpy.run_path(str(PKG.parents[1]/'tools/correction_report.py'))['report']
    rows=[]
    for i in range(20):
        t=i*.05
        rows.append(dict(track='R1',phase='enter/align',sim_s=str(t),scan_s=str(t),
            wheel_y_m=str(max(0,min(i-2,5))*.001),wheel_yaw_rad='0',dy_m='.02',yaw_rad='.01',
            front_mm='1',rear_mm='1',ahead_mm='1',vy='.02',wz='0',corrections='1',
            reason='encoder correction' if i<7 else ''))
    out=io.StringIO()
    report(rows,out)
    m=next(csv.DictReader(io.StringIO(out.getvalue())))
    assert float(m['encoder_onset_s'])==pytest.approx(.15)
    assert float(m['y_enc_mm'])==pytest.approx(5.)
    assert float(m['settled_s'])==pytest.approx(.85)


def test_pivot_scrub_does_not_count_toward_drive():
    from types import SimpleNamespace
    from wr_rail_controller.swerve_math import calculate_swerve_commands
    mod=load('rolling_feedback','scripts/greenhouse_mission.py')
    msg=SimpleNamespace(name=[name+'_steering_joint' for name in mod.NAMES],
                        position=[0.]*4)
    for vy,wz in [(0.,.029),(-.011,0.),(.048,-.030)]:
        correction=(0.,(0.,0.),vy,wz,.5)
        target,_=calculate_swerve_commands([.355,.355,-.355,-.355],
            [.361,-.361,-.361,.361],.0935,2.88,30.,0.,vy,wz,[0.]*4)
        msg.position=[x*.8 for x in target]
        assert not mod.rolling_for_correction(msg,correction,.361)
        msg.position=target[:]
        msg.position[-1]+=.04
        assert not mod.rolling_for_correction(msg,correction,.361)
        msg.position=target[:]
        assert mod.rolling_for_correction(msg,correction,.361)
        assert not mod.rolling_for_correction(msg,None,.361)


def test_independent_steering_audit_pairs_command_with_next_feedback():
    import csv
    import io
    import runpy
    audit=runpy.run_path(str(PKG.parents[1]/'tools/audit_steering.py'))['audit']
    first=dict(track='R1',corrections='2',reason='encoder correction',sim_s='1.',
               vy='.02',wz='0',rolling='0',wheel_y_m='0.',wheel_yaw_rad='0.')
    rolling=dict(first,sim_s='1.10',vy='0',reason='settling',rolling='1',
                 fl_rad=-math.pi/2,fr_rad=-math.pi/2,rr_rad=math.pi/2,rl_rad=math.pi/2)
    rows=[first,dict(first,sim_s='1.05'),rolling]
    out=io.StringIO()
    assert not audit(rows,.361,out)
    record=next(csv.DictReader(io.StringIO(out.getvalue())))
    assert float(record['wait_s'])==pytest.approx(.1)
    rolling['rl_rad']=0.
    assert audit(rows,.361,io.StringIO())==[('1.10','rl_rad','wrong steering direction')]
