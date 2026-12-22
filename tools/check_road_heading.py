#!/usr/bin/env python3
"""R1 stationary comparison with left/right road contacts. Never used for control."""
import csv
import gzip
import math
from pathlib import Path
import sys


def report(file,contacts,stream):
    with gzip.open(contacts,'rt') as f:
        points={(float(r['from_s']),r['wheel']):(float(r['x']),float(r['y']))
                for r in csv.DictReader(f) if r['surface']=='tire' and r['model']=='concrete_stem'}
    writer=csv.writer(stream)
    writer.writerow(['sim_s','scan_s','lidar_mrad','front_contact_mrad','rear_contact_mrad',
                     'lidar_front_mm','lidar_rear_mm'])
    with file.open() as f:
        for r in csv.DictReader(f):
            if (r['track']!='R1' or not r['scan_s'] or r['reason'] not in (
                'confirming alignment residual','waiting for both axles and forward rail direction')):
                continue
            t=round(float(r['sim_s']),2)
            if t!=round(t,1):
                continue
            angles=[]
            for axle in ['front','rear']:
                a=points.get((t,axle+'_left'))
                b=points.get((t,axle+'_right'))
                if not a or not b:
                    break
                x,y=a[0]-b[0],a[1]-b[1]
                if not .67<math.hypot(x,y)<.78:
                    break
                # Left and right wheel centres are 44.66 mm apart longitudinally at zero steer.
                angles.append(math.atan2(x,y)-math.asin(.04466/math.hypot(x,y)))
            if len(angles)==2:
                writer.writerow([t,r['scan_s'],*[round(1000*a,3) for a in
                    (float(r['yaw_rad']),*angles)],round(float(r['front_mm']),3),round(float(r['rear_mm']),3)])


if __name__=='__main__':
    report(Path(sys.argv[1]),Path(sys.argv[2]),sys.stdout)
