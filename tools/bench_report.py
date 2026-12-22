#!/usr/bin/python3
"""在任意终端读取静置 CSV，无需 ROS。各次探测分开汇总。"""
import argparse
import csv
import math
from pathlib import Path

WHEELS=('FL','FR','RR','RL')


def read(path):
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            if None not in row.values():
                yield row


def report(trace):
    rows=list(read(trace))
    for seq in sorted(set(int(r['seq']) for r in rows) - {0}):
        block=[r for r in rows if int(r['seq'])==seq]
        first,last=block[0],block[-1]
        print(f"seq={seq} mask={last['mask']} t={first['sim_s']}..{last['sim_s']} state={last['state']}")
        def values(key):
            return [float(r[key]) for r in block]
        for wheel in WHEELS:
            def peak(metric):
                return max(map(abs,values(wheel+'_'+metric)))
            print(f"  {wheel} angle_peak={peak('angle_deg'):.2f}° torque_peak={peak('torque_Nm'):.2f} Nm "
                  f"contact={peak('support')>0} hold_max={peak('hold_s'):.2f} s "
                  f"final_angle={last[wheel+'_angle_deg']}° final_hold={last[wheel+'_hold_s']} s")
        if all(math.isfinite(float(first[k])) for k in 'xyz'):
            print('  body excursion (mm):',*(f'{k}={1000*max(abs(v-float(first[k])) for v in values(k)):.2f}' for k in 'xyz'))
    pairs=trace.with_name('solver_contacts.csv')
    if pairs.exists():
        by_pair={}
        for r in read(pairs):
            if not rows or float(r['sim_s'])>float(rows[-1]['sim_s']):
                continue
            key=(r['wheel'],r['robot'].split('::')[-1],r['other'].split('::')[-3],r['accepted'])
            by_pair.setdefault(key,[]).append(r)
        for key,block in sorted(by_pair.items()):
            print(' '.join(key),f"n={len(block)} contact_z_mm={min(float(r['z']) for r in block)*1000:.1f}..{max(float(r['z']) for r in block)*1000:.1f}")


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('file',nargs='?',type=Path)
    arg=p.parse_args()
    target=arg.file or max((Path(__file__).resolve().parents[1]/'log').glob('greenhouse_*/ros/greenhouse_bench.csv'),default=None)
    if not target:
        p.error('no bench CSV yet')
    print(target.name)
    report(target)
