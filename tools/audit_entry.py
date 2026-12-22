#!/usr/bin/python3
"""Independently check observed scans before forward entry commands. No ROS traffic."""
import csv
import math
from itertools import groupby
from pathlib import Path
import sys


def inspect_rows(rows):
    faults=[]
    if not rows:
        return ['no entry samples']
    for phase,block in groupby(rows,key=lambda r:r['phase']):
        group=list(block)
        scans=[]
        moving=[]
        valid_count=0
        peak=0.
        for row in group:
            t=row['sim_s']
            forward=float(row['vx'])>0.
            ok=False
            if row['scan_s']:
                scan=float(row['scan_s'])
                dy=float(row['dy_m'])
                yaw=float(row['yaw_rad'])
                f,b,a=[1000*(dy+x*math.sin(yaw)) for x in (.355,-.355,1.)]
                ok=(abs(yaw)<=.004 and abs(f)<=3 and abs(b)<=3 and abs(a)<=5
                    and -.02<=float(t)-scan<=.22 and int(row['good_scans'])>0)
                if ok:
                    valid_count+=1
                    if scans and (scan<scans[-1] or scan-scans[-1]>.22):
                        scans=[]
                    if not scans or scan!=scans[-1]:
                        scans.append(scan)
                if forward:
                    peak=max(peak,abs(f),abs(b))
            if not ok:
                scans=[]
            if not forward:
                continue
            if phase not in ('enter/approach','enter/rear_advance'):
                faults.append(f'{t} forward during {phase}')
            if not ok or len(scans)<6 or int(row['good_scans'])<6:
                faults.append(f'{t} forward without six aligned scans')
            if (phase=='enter/approach' and 'rolling' in row and float(row['depth_m'])<-.56
                    and row['scan_s'] and (abs(yaw)>.0035 or max(abs(f),abs(b))>2.5 or abs(a)>4.5)):
                faults.append(f'{t} forward outside the road alignment margin')
            if phase=='enter/rear_advance' or float(row['depth_m'])>=-.56:
                if abs(float(row['vy']))>1.e-8 or abs(float(row['wz']))>1.e-8:
                    faults.append(f'{t} non-longitudinal command near ramp')
            moving.append((t,len(scans)))
        print(phase,group[0]['sim_s'],group[-1]['sim_s'],'ticks',len(group),
              'aligned_ticks',valid_count,'forward_ticks',len(moving),
              'first_forward_and_scan_count',moving[0] if moving else 'none',
              'max_moving_axle_mm',round(peak,3) if moving else 'n/a')
    return faults


if __name__=='__main__':
    path=Path(sys.argv[1]) if len(sys.argv)>1 else max(Path('log').glob('greenhouse_*/ros/entry_alignment.csv'))
    with path.open() as f:
        rows=list(csv.DictReader(f))
    problems=inspect_rows(rows)
    if problems:
        print(*problems[:8],sep='\n')
        sys.exit(1)
    print('No out-of-tolerance forward command in recorded interval. Does not certify completion.')
