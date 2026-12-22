#!/usr/bin/python3
"""在同一坐标系生成 T 道、两侧作物行、六条单端轨道、栅格图和作业点。"""
from pathlib import Path
from math import pi, atan2, hypot
import xml.etree.ElementTree as E
import yaml
import numpy as np

pkg = Path(__file__).resolve().parents[1]/'src/wr_gazebo'
config = pkg/'config'
source = E.parse(pkg/'worlds/rail_entry.world').getroot()
world = source.find('world')
world.set('name','greenhouse')
E.SubElement(world,'plugin',name='wr_solver_contacts',filename='libwr_solver_contacts.so')
for ref in world.findall('include'):
    world.remove(ref)
world.append(E.fromstring("""<light name="daylight" type="directional">
    <cast_shadows>true</cast_shadows><pose>0 0 9 0 0 0</pose>
    <diffuse>0.75 0.75 0.72 1</diffuse><specular>0.12 0.12 0.12 1</specular>
    <direction>0.4 -0.3 -0.9</direction></light>"""))
for model in list(world.findall('model')):
    world.remove(model)
road, length, pitch, ramp = 2.4, 5.7, 1.6, .70
half = road/2
levels = [round(2.2+i*pitch,3) for i in range(3)]
home = [0.,0.,0.]
side = half+length
top = levels[-1]+1.55
scale = .05
origin = [-8.,-2.,0.]
grid = np.full((260,320),254,dtype=np.uint8)
Y,X = np.indices(grid.shape)
X,Y = origin[0]+scale*(X+.5),origin[1]+scale*(Y+.5)
route = dict(home=home, road_width=road, cross_start=top,
             cross_half=side, order=['R1','L2','R3'], tracks={})

def fmt(vals):
    return ' '.join(f'{x:.8g}' for x in vals)

def shape(name, point, dims, color, solid=True, pitch=0., yaw=0., mapped=False):
    m=E.SubElement(world,'model',name=name)
    E.SubElement(m,'static').text='true'
    E.SubElement(m,'pose').text=fmt((*point,0,pitch,yaw))
    link=E.SubElement(m,'link',name='link')
    for tag in (['collision','visual'] if solid else ['visual']):
        block=E.SubElement(link,tag,name=tag)
        g=E.SubElement(block,'geometry')
        if len(dims)==3:
            E.SubElement(E.SubElement(g,'box'),'size').text=fmt(dims)
        else:
            cyl=E.SubElement(g,'cylinder')
            E.SubElement(cyl,'radius').text=str(dims[0])
            E.SubElement(cyl,'length').text=str(dims[1])
        if tag=='visual':
            mat=E.SubElement(block,'material')
            for key in ['ambient','diffuse']:
                E.SubElement(mat,key).text=fmt((*color,1))
        elif len(dims)==2:
            ode=E.SubElement(E.SubElement(E.SubElement(block,'surface'),'friction'),'ode')
            for key in ('mu','mu2'):
                E.SubElement(ode,key).text='0.65'
    if mapped:
        grid[(abs(X-point[0])<=dims[0]/2)&(abs(Y-point[1])<=dims[1]/2)] = 0

gray=(.66,.67,.65)
steel=(.57,.62,.67)
shape('soil',(0,4,-.081),(16,13,.16),(.32,.20,.12))
shape('concrete_stem',(0,(top-half)/2,-.05),(road,top+half,.1),gray)
shape('concrete_cross',(0,top+half,-.05),(side*2,road,.1),gray)
# 车道在世界坐标 +y 方向，右侧作业朝+x，左侧朝-x。轨道左右按车头定义。
for sign,prefix in [(1,'R'),(-1,'L')]:
    yaw=0. if sign==1 else pi
    for i,y in enumerate(levels,1):
        key=prefix+str(i)
        route['tracks'][key]=dict(approach=[sign*(half-.95),y,yaw],
                                  entrance=[sign*half,y],stop_m=3.35)
        for hand,d in [('left',1),('right',-1)]:
            ry=y+.30*d*sign
            shape(f'{key}_{hand}_entry_ramp',(sign*(half+ramp/2),ry,.0375),
                  (.025,hypot(ramp,.025)),steel,True,atan2(ramp,.025),yaw)
            shape(f'{key}_{hand}_rail',(sign*(half+(ramp+length)/2),ry,.05),
                  (.025,length-ramp),steel,True,pi/2,yaw)
            shape(f'{key}_{hand}_stand',(sign*(half+(ramp+length)/2),ry,.0125),
                  (length-ramp,.035,.025),(.34,.35,.37))
    for i in range(len(levels)+1):
        y=levels[0]+(i-.5)*pitch
        name=f'{prefix}_bed{i}'
        shape(name,(sign*(half+length/2),y,.40),(length-.12,.39,.80),
              (.16,.38,.14),mapped=True)
        for j in range(11):
            x=sign*(half+.32+.49*j)
            shape(f'{name}_leaf{j}',(x,y,.87+(.07 if j%2 else 0)),
                  (.22,.32),(.23,.52,.13),False)
    shape(prefix+'_wall',(sign*(side+.08),4,.7),(.12,11.0,1.4),gray,mapped=True)
for i,y in enumerate([-half-.08,top+road+.08]):
    shape(f'end_wall{i}',(0,y,.7),(2*side,.12,1.4),gray,mapped=True)
# 左右不对称的定位立柱，避免重复作物行完全对称。
for i,(x,y) in enumerate([(-1.42,.25),(1.46,6.58),(-4.5,6.66)]):
    shape(f'post{i}',(x,y,.9),(.22,.22,1.8),(.92,.65,.10),mapped=True)
E.indent(source)
E.ElementTree(source).write(pkg/'worlds/greenhouse.world',encoding='utf-8',xml_declaration=True)
(config/'greenhouse.yaml').write_text(yaml.safe_dump(route,sort_keys=False))
(config/'greenhouse_map.pgm').write_bytes(b'P5\n320 260\n255\n'+grid[::-1].tobytes())
(config/'greenhouse_map.yaml').write_text(yaml.safe_dump(dict(
    image='greenhouse_map.pgm',mode='trinary',resolution=scale,origin=origin,
    negate=0,occupied_thresh=.65,free_thresh=.25)))

# 使用现有全局导航配置，单独生成仿真初始位姿和更严格的到站容差。
nav=yaml.safe_load((pkg.parent/'wr_global_navigation/config/nav2_return.yaml').read_text())
nav['amcl']['ros__parameters'].update(set_initial_pose=True,
    initial_pose=dict(x=home[0],y=home[1],z=0.,yaw=home[2]),
    base_frame_id='base_footprint', update_min_d=.045, update_min_a=.045)
ctl=nav['controller_server']['ros__parameters']
ctl['general_goal_checker'].update(xy_goal_tolerance=.11,yaw_goal_tolerance=.065)
ctl['odom_topic']='/odometry/filtered'
ctl['controller_plugins']=['FollowPath']
ctl['FollowPath']['CostCritic']={'consider_footprint':True}
ctl.pop('DWB')
nav['planner_server']['ros__parameters']['planner_plugins']=['GridBased']
nav['planner_server']['ros__parameters'].pop('NavFn')
(config/'greenhouse_nav.yaml').write_text(yaml.safe_dump(nav,sort_keys=False))
