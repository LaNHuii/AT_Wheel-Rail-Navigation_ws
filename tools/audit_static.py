#!/usr/bin/python3
"""根据 Gazebo 的逐帧反馈检查两轮、四轮与回正顺序。只读，不发命令。"""
import csv
import itertools
from pathlib import Path
import sys

WHEELS = ('FL','FR','RR','RL')


def audit(rows):
    reports=[]
    steps=[(101,3,3),(102,3,0),(103,15,3),(104,15,0)]
    groups=[(k,list(g)) for k,g in itertools.groupby(rows,lambda r:int(r['seq'])) if k]
    for j,(seq,mask,expected) in enumerate(steps):
        if len(groups)<=j or groups[j][0]!=seq:
            return False,reports+[f'{seq} missing or out of order']
        selected=[w for i,w in enumerate(WHEELS) if mask&(1<<i)]
        block=groups[j][1]
        if any(int(r['mask'])!=mask or int(r['state']) not in
               ((1,2,3) if expected==3 else (8,0)) for r in block):
            return False,reports+[f'{seq} mask mismatch, fault or invalid state']
        done=next((i for i,r in enumerate(block) if int(r['state'])==expected),None)
        if done is None:
            return False,reports+[f'{seq} not completed']
        r=block[done]
        if expected==3:
            times=[float(a['sim_s']) for a in block[:done+1]]
            if (times[-1]-times[0]<2.98 or
                    any(not 0<=b-a<=.081 for a,b in zip(times,times[1:]))):
                return False,reports+[f'{seq} incomplete feedback history']
            for k in selected:
                if not (int(r[k+'_confirmed']) and float(r[k+'_hold_s'])>=3.
                        and .5<=abs(float(r[k+'_angle_deg']))<=46.):
                    return False,reports+[f'{seq} {k} invalid confirmation']
                for sample in block[:done+1]:
                    dt=times[-1]-float(sample['sim_s'])
                    if dt<2.96 and (float(sample[k+'_support'])!=1. or
                                    not float(sample[k+'_hold_s'])>=2.96-dt):
                        return False,reports+[f'{seq} {k} missing continuous evidence']
            reports.append(f"{seq} t={r['sim_s']} hold_s "+' '.join(k+'='+r[k+'_hold_s'] for k in selected))
        else:
            if not all(abs(float(r[k+'_angle_deg']))<=.5 for k in selected):
                return False,reports+[f'{seq} not centered']
            reports.append(f"{seq} t={r['sim_s']} zero_deg "+' '.join(k+'='+r[k+'_angle_deg'] for k in selected))
    return len(groups)==len(steps),reports


if __name__=='__main__':
    file=(Path(sys.argv[1]) if len(sys.argv)>1 else
          max((Path(__file__).resolve().parents[1]/'log').glob('greenhouse_*/ros/greenhouse_bench.csv')))
    with file.open(newline='') as stream:
        ok,report=audit(csv.DictReader(stream))
    print(file.name,*report,'STATIC FEEDBACK PASS' if ok else 'INCOMPLETE / FAIL',sep='\n')
    sys.exit(0 if ok else 1)
