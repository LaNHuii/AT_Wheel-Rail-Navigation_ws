#!/usr/bin/env python3
"""Offline closed loop through the road approach, using synthetic lidar and ODE."""
import ctypes as C
import argparse
from math import cos, sin
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import subprocess
from rclpy.time import Time
from benchmark_pipe_fit import ray_hits, config, detect_rail_geometry
from wr_rail_controller.rail_controller_node import RailControllerNode, FREE_SURFACE
from wr_rail_controller.greenhouse import Mission, Inputs, aligned_for_entry
from wr_rail_controller.runtime_transition import RuntimeRailTransition, RuntimeTransitionConfig

folder=Path(__file__).resolve().parent
adapter=run_path(str(folder.parent/'src/wr_gazebo/scripts/greenhouse_mission.py'))
cfg=config()


def trial(lib,rig,offset,angle):
    cmd=(C.c_double*8)()
    state=(C.c_double*11)()
    mission=Mission(dict(order=['R1'],tracks={'R1':{}}))
    mission.phase='enter'
    mission.anchor=.95
    mission.transition=RuntimeRailTransition('enter',RuntimeTransitionConfig(
        lateral_tolerance=.003,heading_tolerance=.004,alignment_samples=1))
    def send(steer,omega):
        cmd[:]=list(steer)+list(omega)
    clock=SimpleNamespace(now=lambda:Time(nanoseconds=k*10000000))
    node=SimpleNamespace(split_drive=True,centring_correction=False,active_mode=FREE_SURFACE,
        feedback_is_fresh=lambda _:True,probe_active=False,failed_reason='',release_active=False,
        auto_centre=True,command_timeout=.2,get_clock=lambda:clock,publish_commands=send,
        publish_state=lambda *_:None,module_x=[.355,.355,-.355,-.355],module_y=[.361,-.361,-.361,.361],
        tire_radius=.0935,steering_limit=2.88,max_wheel_angular_velocity=30.)
    names=[n+role for role in ('_steering_joint','_wheel_joint') for n in adapter['NAMES']]
    distance=lat=yaw=peak=0.
    last=None
    started=False
    max_error=0.
    steering_yaw=0.
    steering_y=0.
    print('start',offset,angle)
    for k in range(2501):
        t=k*.01
        x,y,a=state[8:]
        peak=max(peak,abs(x))
        dx=x*cos(angle)+y*sin(angle)
        dy=offset+x*sin(angle)-y*cos(angle)
        da=angle-a
        if mission.correction and mission.correction[3]==0.:
            steering_y=max(steering_y,abs(dy))
            steering_yaw=max(steering_yaw,abs(da))
        if k%10==0:
            # Pose only feeds the ray generator and the independent audit below.
            r=detect_rail_geometry(ray_hits(.95-dx,dy,da,k//10),cfg)
            rail=(r.entry_x,r.lateral_error,r.heading,r.confidence,r.blocked,t) if r.detected else None
        if k%5==0:
            d=Inputs(t,distance=distance,ready=True,surfaces=0,rail=rail,wheel_motion=(lat,yaw),
                     feedback=(0,0,0,[False]*4,state[:4]))
            out=mission.step(d)
            if last!=out.velocity:
                print('  %.2f lateral_mm=%+.2f yaw_mrad=%+.2f vy=%+.4f wz=%+.4f %s' %
                      (t,1000*dy,1000*da,*out.velocity[1:],out.reason))
                last=out.velocity
            if out.velocity[0]>0:
                if not aligned_for_entry(dy,da) or mission.alignment.count<6:
                    print('FAIL forward command outside true tolerance',t,dy,da,mission.alignment.count)
                    return False
                if not started:
                    print('FORWARD %.2fs corrections=%d peak_abs_x_mm=%.2f'%(t,mission.corrections,1000*peak))
                    started=True
                max_error=max(max_error,abs(dy)+.355*abs(sin(da)))
                if distance>=.39:
                    print('Peak abs residual during pure lateral command (mm, mrad) %.2f %.2f'%(steering_y*1000,steering_yaw*1000))
                    print('APPROACH %.2fs forward_m=%.3f worst_axle_mm=%.2f'%(t,dx,1000*max_error))
                    return True
            if mission.phase=='fault':
                print('STOP',out.reason)
                return False
            node.command_vx,node.command_vy,node.command_wz=out.velocity
            node.last_command_at=clock.now()
        if k%2==0:
            node.positions=state[:4]
            RailControllerNode.on_timer(node)
        lib.run_rig(rig,cmd,state)
        msg=SimpleNamespace(name=names,position=state[:4],
            velocity=[0.]*4+[w*s for w,s in zip(state[4:8],adapter['SIGNS'])])
        vx,vy,wz=adapter['wheel_twist'](msg,[.0935]*4)
        distance+=vx*.01
        if adapter['rolling_for_correction'](msg,mission.correction,.361):
            lat+=vy*.01
            yaw+=wz*.01
    print('TIMEOUT')
    return False


def load_ode(tmp,gazebo=False):
    so=Path(tmp)/'rig.so'
    flags=['-DGAZEBO_ODE','-isystem','/usr/include/gazebo-11','-lgazebo_ode'] if gazebo else ['-lode']
    subprocess.run(['g++','-std=c++17','-O2','-shared','-fPIC',str(folder/'ode_alignment.cpp'),
                    *flags,'-o',str(so)],check=True)
    lib=C.CDLL(str(so))
    lib.make_rig.argtypes=[C.c_int]
    lib.make_rig.restype=C.c_void_p
    lib.drop_rig.argtypes=[C.c_void_p]
    lib.drop_rig.restype=None
    lib.run_rig.argtypes=[C.c_void_p,C.POINTER(C.c_double),C.POINTER(C.c_double)]
    lib.run_rig.restype=None
    return lib


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--gazebo-ode',action='store_true')
    parser.add_argument('--direct-velocity',action='store_true')
    parser.add_argument('--initial',nargs=2,type=float,metavar=('METRES','RADIANS'))
    args=parser.parse_args()
    with TemporaryDirectory() as tmp:
        lib=load_ode(tmp,args.gazebo_ode)
        print('Approximate flat-road model, synthetic lidar, no Gazebo server, rail contact or hardware.')
        print('Gazebo ODE library:',args.gazebo_ode,'direct velocity:',args.direct_velocity)
        results=[]
        cases=[(.11759,-.07699),(-.11759,.07699),(-.008,.026),(.01,0.),(0.,0.),
               (.11607,-.07367),(-.003,.009),(.11438,-.05472),(-.00532,.00940)]
        for case in [args.initial] if args.initial else cases:
            rig=lib.make_rig(args.direct_velocity)
            if not rig:
                raise RuntimeError('ODE initialization failed')
            try:
                results.append(trial(lib,rig,*case))
            finally:
                lib.drop_rig(rig)
        print('Reached final straight approach:',sum(results),'/',len(results))
        raise SystemExit(0 if all(results) else 1)
