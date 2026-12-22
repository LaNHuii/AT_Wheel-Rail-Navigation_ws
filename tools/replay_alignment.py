#!/usr/bin/python3
"""Isolate the measured entrance/odometry disagreement on the recorded R1 run."""
from pathlib import Path
import csv
from wr_rail_controller.greenhouse import Mission, Inputs
from wr_rail_controller.runtime_transition import RuntimeRailTransition

evidence=Path(__file__).resolve().parents[1]/'docs/evidence'
with (evidence/'mission_105732.csv').open() as file:
    entry={float(row['sim_s']):row for row in csv.DictReader(file) if row['phase']=='enter/align'}
# The previous log recorded the estimated depth at 20 Hz. Pair it with
# the nearest available entry distance in the 1 Hz status log.
with (evidence/'entry_105732.csv').open() as file:
    records=[row for row in csv.DictReader(file) if row['phase']=='enter/align']
m=Mission(dict(order=['R1'],tracks={'R1':{}}))
m.phase='enter'
m.anchor=0.
m.started=min(entry)
m.transition=RuntimeRailTransition('enter')
for t,row in entry.items():
    if row['rail_status']!='1':
        continue
    tick=min(records,key=lambda r:abs(float(r['sim_s'])-t))
    depth=float(tick['depth_m'])
    x=float(row['entry_m'])
    # Exercise the distance interlock only. Keep feedback centred and exclude any retry count.
    d=Inputs(t,ready=True,feedback=(0,0,0,[False]*4,[0.]*4),surfaces=0)
    r=(x,float(row['dy_m']),float(row['yaw_rad']),.9,False,t)
    print(f't={t:.2f} entry={x:.3f} depth={depth:.3f} delta={depth+x:.3f}')
    if depth<-.80 and depth+x<-.075:
        out=m.align_on_road(d,r,depth)
        assert m.phase=='fault' and out.velocity==(0.,0.,0.)
        print('STOP',out.reason)
        assert t<60.40
        break
else:
    raise AssertionError('recorded uncommanded creep not detected')
