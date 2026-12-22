#!/usr/bin/python3
"""以历史 Gazebo 反馈重算判据。只评估已记录轨迹，不预测更改控制后的物理运动。"""
import argparse
import csv
import math
from pathlib import Path
from wr_rail_controller.clamp_logic import ClampDetector, SimulatedProbeFilter

WHEELS=('FL','FR','RR','RL')


def replay(file):
    with file.open(newline='') as f:
        rows=list(csv.DictReader(f))
    for seq in sorted({int(r['seq']) for r in rows if r['state'] in ('1','2','3')}):
        frames=[r for r in rows if int(r['seq'])==seq and r['state'] in ('1','2','3','4')]
        mask=int(frames[0]['mask'])
        selected=[i for i in range(4) if mask & (1<<i)]
        filt=SimulatedProbeFilter()
        detector=ClampDetector(latch_contacts=False,confirmation_duration=3.)
        best=0.
        first=None
        for r in frames:
            def data(key):
                return [float(r[w+'_'+key]) for w in WHEELS]
            t=float(r['sim_s'])
            angles=list(map(math.radians,data('angle_deg')))
            speeds,efforts,dt=filt.update(t,angles,data('torque_Nm'),data('support'))
            ok=detector.update(angles,speeds,efforts,dt=dt)
            common=min(detector.hold_times[i] for i in selected)
            best=max(best,common)
            if first is None and all(ok[i] for i in selected):
                first=t
        print(f'{file.name} seq={seq} recorded_last={frames[-1]["state"]} replay_common_max_s={best:.3f} replay_first_s={first}')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('csv',nargs='+',type=Path)
    for file in p.parse_args().csv:
        replay(file)
