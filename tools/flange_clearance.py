#!/usr/bin/python3
"""静态截面检查。取直轨、轮心距轨轴 R+r；无车体侧倾，正值为净空。"""
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize_scalar
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/wr_gazebo/launch'))
from rail_simulation import build_rail_robot_description
model=str(root/'src/wr_gazebo/urdf/wr_chassis_gazebo.urdf.xacro')

def vec(elem, key):
    return np.fromstring(elem.get(key),sep=' ')

def sweep(offset):
    robot=ET.fromstring(build_rail_robot_description(model,offset,True))
    for name,side in [('front_left',1),('front_right',-1),('rear_right',-1),('rear_left',1)]:
        def origin(j):
            return robot.find("joint[@name='%s_%s_joint']/origin"%(name,j))
        steer,drive=origin('steering'),origin('wheel')
        disk=robot.find("link[@name='%s_wheel_link']/collision[@name='rail_flange_collision']"%name)
        cylinder=disk.find('geometry/cylinder')
        radius,half=float(cylinder.get('radius')),float(cylinder.get('length'))/2
        axis=Rotation.from_euler('xyz',vec(drive,'rpy')).apply([0,0,1])
        c=vec(drive,'xyz')+axis*vec(disk.find('origin'),'xyz')[2]
        def gap(deg):
            t=vec(steer,'rpy')[2]-side*math.radians(deg)
            y=np.array([math.sin(t),math.cos(t),0.])
            dot=abs(axis@y)
            dy=side*(vec(steer,'xyz')[1]+c@y)-.30-half*dot
            def cost(z):
                inward=math.sqrt(max(0,1-dot*dot)*max(0,radius**2-z**2))
                return math.hypot(max(0,dy-inward),.065+z)-.025
            return 1000*minimize_scalar(cost,bounds=(-radius,radius),method='bounded').fun
        angles=np.arange(0,45.01,.25)
        clear=np.array([gap(x) for x in angles])
        first=next((a for a,v in zip(angles,clear) if v<=0),None)
        print(f'{offset:.4f} {name:12s} zero_mm={clear[0]:.2f} min_mm={clear.min():.2f} first_deg={first}')
if __name__=='__main__':
    for offset in map(float,sys.argv[1:] or [.046]):
        sweep(offset)
