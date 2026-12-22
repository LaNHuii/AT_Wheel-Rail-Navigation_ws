#!/usr/bin/env python3
"""Check the sampled steering directions independently against the last command."""
from pathlib import Path
from itertools import groupby
import csv
import math
import sys


def audit(rows, half_track, stream):
    writer=csv.writer(stream)
    writer.writerow(('track','attempt','first_cmd_s','first_rolling_s','wait_s','samples',
                     'rolling_samples','max_rolling_angle_error_rad','max_pre_roll_encoder_mm'))
    errors=[]
    keys=('fl_rad','fr_rad','rr_rad','rl_rad')
    # A row records the latest joint sample and the output for the NEXT control interval.
    for (track,index),pairs in groupby(zip(rows,rows[1:]),lambda pair:
            (pair[0]['track'],pair[0]['corrections']) if pair[0]['reason']=='encoder correction'
            else ('',0)):
        if not track:
            continue
        pairs=list(pairs)
        first=pairs[0][0]
        start=float(first['sim_s'])
        rolling=[]
        drift=0.
        for cmd,row in pairs:
            vy,wz=float(cmd['vy']),float(cmd['wz'])
            if int(row['rolling']):
                diffs=[]
                for k,x,y in zip(keys,(.355,.355,-.355,-.355),
                                 (half_track,-half_track,-half_track,half_track)):
                    a=float(row[k])
                    vx_i,vy_i=-wz*y,vy+x*wz
                    e=abs(vx_i*math.sin(a)-vy_i*math.cos(a))/math.hypot(vx_i,vy_i)
                    if not math.isfinite(e) or e>.03500001:
                        errors.append((row['sim_s'],k,'wrong steering direction'))
                    diffs.append(math.asin(min(1.,e)))
                rolling.append((float(row['sim_s']),max(diffs)))
            elif not rolling:
                dy=float(row['wheel_y_m'])-float(first['wheel_y_m'])
                da=float(row['wheel_yaw_rad'])-float(first['wheel_yaw_rad'])
                drift=max(drift,1000*math.hypot(dy,.355*da))
        writer.writerow([track,index,start,rolling[0][0] if rolling else '',
                         round(rolling[0][0]-start,3) if rolling else '',len(pairs),len(rolling),
                         round(max(e for _,e in rolling),6) if rolling else '',round(drift,4)])
    return errors


if __name__=='__main__':
    with Path(sys.argv[1]).open() as f:
        rows=list(csv.DictReader(f))
    if not rows or 'rolling' not in rows[0]:
        sys.exit('Need entry samples with joint directions')
    faults=audit(rows,float(sys.argv[2]) if len(sys.argv)>2 else .361,sys.stdout)
    if faults:
        sys.exit(str(faults[:8]))
