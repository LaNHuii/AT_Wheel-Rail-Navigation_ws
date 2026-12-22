#!/usr/bin/python3
"""Check recorded R1 heading against rear tire contact geometry and the new gate."""
import csv
import gzip
import math
from pathlib import Path
from wr_rail_controller.greenhouse import Mission,Inputs,rail_offsets
from wr_rail_controller import runtime_transition as rt

root=Path(__file__).resolve().parents[1]
evidence=root/'docs/evidence'
with gzip.open(evidence/'contacts_105152.csv.gz','rt') as f:
    items=list(csv.DictReader(f))
contacts={(float(r['from_s']),r['wheel']):(float(r['x']),float(r['y']))
          for r in items if r['surface']=='tire' and r['model']=='concrete_stem'}
with (evidence/'mission_105152.csv').open() as f:
    estimates={float(r['sim_s']):r for r in csv.DictReader(f)}
print('Approximate R1 yaw with near-straight rear tires, positive = rail left of heading.')
print('t_s lidar_deg contact_deg front_mm rear_mm')
for t in (48.60,53.,58.95,69.45):
    slot=math.floor(t*10)/10
    left,right=contacts[slot,'rear_left'],contacts[slot,'rear_right']
    dx,dy=left[0]-right[0],left[1]-right[1]
    # For R1 only, rail axis +X. URDF rear wheel X offsets differ by 44.66 mm.
    yaw=math.atan2(dx,dy)-math.asin(.04466132/math.hypot(dx,dy))
    row=estimates[t]
    a=float(row['yaw_rad'])
    front,rear,_=rail_offsets(float(row['dy_m']),a)
    print(f'{t:.2f} {math.degrees(a):.3f} {math.degrees(yaw):.3f} {front*1000:.2f} {rear*1000:.2f}')
    if t==69.45:
        assert abs(yaw-a)<.005
print('Isolated single-sample checks, not a continuous LiDAR replay:')
for t in (58.95,60.,69.45):
    row=estimates[t]
    m=Mission(dict(order=['R1'],tracks={'R1':{}}))
    m.phase='enter'
    m.started=36.95
    m.anchor=1.76
    m.transition=rt.RuntimeRailTransition('enter')
    m.transition.phase=rt.REAR_ADVANCE
    m.transition._phase_travel_origin=1.58
    if t==58.95:
        m.rear_check=t
    d=Inputs(now=t,distance=1.58,ready=True,feedback=(0,0,0,[False]*4,[0.]*4),
             surfaces=1,rail=(float(row['entry_m']),float(row['dy_m']),float(row['yaw_rad']),
                              float(row['confidence']),False,t))
    out=m.step(d)
    print(t,m.phase,out.velocity,out.reason)
    assert out.velocity==(0.,0.,0.)
    if t>58.95:
        assert m.phase=='fault'
