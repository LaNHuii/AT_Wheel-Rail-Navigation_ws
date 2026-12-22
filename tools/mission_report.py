#!/usr/bin/python3
"""Read-only comparison of the map pose and tire contact centroid on concrete."""
from pathlib import Path
import argparse
import csv
import math
import re
import sys


def report(folder,stream):
    contacts={}
    with (folder/'ros/solver_contacts.csv').open() as f:
        for r in csv.DictReader(f):
            if ('tire_collision' in (r['robot'] or '') and
                    (r['other'] or '').startswith('concrete_') and r['depth']):
                contacts.setdefault(round(float(r['sim_s'])*100),{})[r['wheel']]=(float(r['x']),float(r['y']))
    writer=csv.writer(stream)
    writer.writerow(['sim_s','track','phase','map_x','map_y','map_yaw','tire_mean_x','tire_mean_y',
                     'centroid_difference_m','rail_status','confidence','entry_m','dy_m','yaw_rad'])
    with (folder/'launch.log').open() as f:
        for line in f:
            m=re.search(r'\[greenhouse_mission\]: t=([\d.]+) (\w+) (\S+) .*?map=\((.*?)\) .*?rail=(\d)/(\S+) x=(\S+) dy=(\S+) yaw=(\S+)',line)
            if not m:
                continue
            t,track,phase,pose,*rail=m.groups()
            x,y,yaw=map(float,pose.split(','))
            k=round(float(t)*100)
            group=next((contacts[j] for offset in range(6) for j in (k-offset,k+offset)
                        if len(contacts.get(j,{}))==4),None)
            extra=['']*3
            if group:
                a,b=[sum(v)/4 for v in zip(*group.values())]
                extra=[round(v,4) for v in (a,b,math.hypot(x-a,y-b))]
            writer.writerow([t,track,phase,x,y,yaw,*extra,*rail])


if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('folder',type=Path,nargs='?')
    folder=args.parse_args().folder or max(p.parent for p in Path('log').glob('greenhouse_2*/launch_args.txt')
                                           if 'bench:=true' not in p.read_text())
    report(folder,sys.stdout)
