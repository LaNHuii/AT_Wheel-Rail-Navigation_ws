#!/usr/bin/env python3
"""Compare encoder onset, integrated travel and residuals after centring."""
import csv
from itertools import groupby
from pathlib import Path
import sys


def report(rows, stream):
    writer=csv.writer(stream)
    writer.writerow(['track','attempt','start_s','stop_s','encoder_onset_s','y_cmd_mm',
                     'y_enc_mm','turn_cmd_mrad','turn_enc_mrad','before_mm','before_mrad',
                     'settled_s','after_mm','after_mrad','front_mm','rear_mm','ahead_mm'])
    def number(r,k):
        return float(r[k]) if r.get(k) else None
    def mm(r,k):
        return round(number(r,k)*1000,3) if r and r.get(k) else ''
    def travel(a,b,k):
        return 1000*(number(b,k)-number(a,k))
    for (track,phase),block in groupby(rows,key=lambda row:(row['track'],row['phase'])):
        if phase not in ('enter/align','enter/approach'):
            continue
        group=list(block)
        for i,a in enumerate(group):
            if a['reason']!='encoder correction' or (i and group[i-1]['reason']==a['reason']):
                continue
            j=next((k for k in range(i+1,len(group)) if group[k]['reason']!=a['reason']),None)
            if j is None:
                continue
            b=group[j]
            t=number(a,'sim_s')
            dt=number(b,'sim_s')-t
            start=next((r for r in group[i+1:j+1]
                        if abs(travel(a,r,'wheel_y_m'))+.355*abs(travel(a,r,'wheel_yaw_rad'))>.15),None)
            settled=next((r for r in group[j:] if r['scan_s'] and
                          number(r,'scan_s')>=number(b,'sim_s')+.50
                          and r['reason'] not in ('settling steering before new scan',
                                                  'waiting for scan after steering settled')),None)
            residual=[settled['sim_s'],mm(settled,'dy_m'),mm(settled,'yaw_rad')]+[
                round(number(settled,k),3) for k in ('front_mm','rear_mm','ahead_mm')] if settled else ['']*6
            writer.writerow([track,a['corrections'],t,b['sim_s'],
                round(number(start,'sim_s')-t,3) if start else '',
                round(mm(a,'vy')*dt,3),round(travel(a,b,'wheel_y_m'),3),
                round(mm(a,'wz')*dt,3),round(travel(a,b,'wheel_yaw_rad'),3),
                mm(a,'dy_m'),mm(a,'yaw_rad'),*residual])


if __name__=='__main__':
    with Path(sys.argv[1]).open() as f:
        report(csv.DictReader(f),sys.stdout)
