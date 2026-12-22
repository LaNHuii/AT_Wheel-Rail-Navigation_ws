#!/usr/bin/python3
"""按 0.1 秒分组记录各轮实际接触。用于诊断，不向 ROS 发布。"""
import csv
import sys
from pathlib import Path
from collections import defaultdict


def timeline(path,out):
    bins=defaultdict(lambda:defaultdict(list))
    with path.open() as src:
        for r in csv.DictReader(src):
            if not r.get('depth'):
                continue
            kind=next((k for k in ('tire','rail_flange','rail_roller')
                       if k+'_collision' in r['robot']),None)
            if kind:
                key=(round(float(r['sim_s'])*100)//10,r['wheel'],kind,r['other'].split('::')[0],r['accepted'])
                bins[key]['points'].append(tuple(float(r[c]) for c in ('x','y','z','ny')))
    writer=csv.writer(out)
    writer.writerow(('from_s','wheel','surface','model','matched','samples','x','y','z','ny'))
    for (t,wh,kind,model,ok),bucket in sorted(bins.items()):
        values=bucket['points']
        writer.writerow([t/10,wh,kind,model,ok,len(values)]+[round(sum(x)/len(values),6) for x in zip(*values)])


if __name__=='__main__':
    timeline(Path(sys.argv[1]),sys.stdout)
