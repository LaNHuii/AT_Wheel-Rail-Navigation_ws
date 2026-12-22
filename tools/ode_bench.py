"""隔离试验。使用模型中的轴位和实体盘，调用生产控制器的判据。"""
import ctypes as C
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import subprocess
import math
import csv
import sys
from rclpy.time import Time
from wr_rail_controller.clamp_logic import ClampDetector,OvertorqueDetector
from wr_rail_controller.rail_controller_node import RailControllerNode as Node,MODULE_NAMES
from flange_clearance import root, model, build_rail_robot_description, ET, vec, Rotation

def run(lib,offset,mask,writer,sequence=False):
    robot=ET.fromstring(build_rail_robot_description(model,offset,True))
    arms=[]
    for name in MODULE_NAMES:
        origin=lambda role: robot.find("joint[@name='%s_%s_joint']/origin"%(name,role))
        drive=origin('wheel')
        disk=robot.find("link[@name='%s_wheel_link']/collision[@name='rail_flange_collision']/origin"%name)
        c=vec(drive,'xyz')+Rotation.from_euler('xyz',vec(drive,'rpy')).apply(vec(disk,'xyz'))
        pivot=vec(origin('steering'),'xyz')[1]
        arms.append(lib.new_axis(pivot,c[0],c[1],1 if pivot>0 else -1))
    n=SimpleNamespace(
        positions=[0.]*4,velocities=[0.]*4,efforts=[0.]*4,detector=ClampDetector(
            confirmation_duration=3.,latch_contacts=False),overtorque_detector=OvertorqueDetector(effort_limit=35.),
        simulated_geometric_efforts=[0.]*4,simulate_contact=True,use_simulated_joint_effort=True,
        clamp_directions=(-1,1,1,-1),simulated_feedback_filter_time=.12,clamp_timeout=12.,
        max_angle=math.pi/4,clamp_speed=math.pi/18,feedback_timeout=.20,simulation_stage_dwell=0.,
        selected_indices=Node.selected_indices,auto_start_probe=False,sequence_id=1,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=t*20000000)),
        get_logger=lambda:SimpleNamespace(info=lambda x:None,error=lambda x:None),
        feedback_is_fresh=lambda *a,**k:True,publish_semantic_command=lambda *a:None,
        next_sequence=lambda *a:None)
    n.simulated_detector_inputs=lambda: Node.simulated_detector_inputs(n)
    n.fail_clamp=lambda *a:Node.fail_clamp(n,*a)
    t=0
    def advance():
        nonlocal t
        t+=1
        for j,arm in enumerate(arms):
            v=(C.c_double*4)()
            lib.advance(arm,n.hold_angles[j],v)
            n.positions[j],n.velocities[j],n.efforts[j],n.simulated_geometric_efforts[j]=v
        n.geometric_feedback_at=n.get_clock().now()
        n.feedback_received_at=[n.geometric_feedback_at]*4

    if sequence:
        n.probe_window=.30
        n.simulated_feedback_filter_time=.25
    for mask in ([3,15] if sequence else [mask]):
        start=t
        Node.start_clamp(n,mask)
        while n.probe_active and t-start<601:
            advance()
            Node.update_entry(n)
            for j in Node.selected_indices(mask):
                writer.writerow([offset,mask,t*.02,MODULE_NAMES[j],*[round(v,6) for v in (
                    math.degrees(n.hold_angles[j]),math.degrees(n.positions[j]),n.velocities[j],
                    n.efforts[j],n.filtered_probe_efforts[j],n.simulated_geometric_efforts[j],
                    n.detector.hold_times[j])],n.feedback_state])
        print('offset',offset,'mask',hex(mask),'time',round((t-start)*.02,3),'state',n.feedback_state,
              'deg',[round(math.degrees(v),2) for v in n.positions],
              'hold',[round(v,2) for v in n.detector.hold_times],n.failed_reason)
        if sequence:
            passed=n.feedback_state==3
            Node.start_release(n,mask)
            start=t
            while n.release_active and t-start<602:
                advance()
                Node.update_release(n)
            print('release',hex(mask),round((t-start)*.02,3),'state',n.feedback_state,
                  'deg',[round(math.degrees(v),3) for v in n.positions])
            if n.feedback_state!=0:
                raise RuntimeError('release failed')
            if not passed:
                break
    if sequence and offset==.028 and n.active_mode!=2:
        raise RuntimeError('isolated sequence did not complete')
    for a in arms:
        lib.dispose(a)

with TemporaryDirectory() as tmp,open(sys.argv[1],'w') as trace:
    so=tmp+'/ode.so'
    subprocess.run(['g++','-std=c++17','-fPIC','-shared',str(root/'tools/ode_bench.cpp'),'-lode','-o',so],check=True)
    lib=C.CDLL(so)
    lib.new_axis.restype=C.c_void_p
    lib.new_axis.argtypes=[C.c_double]*4
    lib.advance.argtypes=[C.c_void_p,C.c_double,C.POINTER(C.c_double)]
    lib.advance.restype=None
    lib.dispose.argtypes=[C.c_void_p]
    lib.dispose.restype=None
    writer=csv.writer(trace)
    writer.writerow('offset mask time wheel target_deg measured_deg speed torque filtered contacts_ms hold state'.split())
    for offset in (.046,.028):
        if '--sequence' in sys.argv:
            run(lib,offset,3,writer,True)
        else:
            for mask in (3,15):
                run(lib,offset,mask,writer)
