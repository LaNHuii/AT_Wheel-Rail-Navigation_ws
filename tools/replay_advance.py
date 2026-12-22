#!/usr/bin/python3
"""Replay R1 rear-advance interlocks against saved Gazebo contact pairs."""
import csv
import gzip
import sys
import yaml
from pathlib import Path
from types import SimpleNamespace
from wr_rail_controller.greenhouse import Mission, Inputs
from wr_rail_controller import runtime_transition as rt
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/wr_gazebo/scripts'))
from simulated_rail_contact import is_rail_contact, MODULES


def replay(folder):
    plan=yaml.safe_load((root/'src/wr_gazebo/config/greenhouse.yaml').read_text())
    m=Mission(plan)
    m.phase='enter'
    m.started=36.95
    m.anchor=1.795
    m.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig())
    m.transition.phase=rt.REAR_ADVANCE
    m.transition._phase_travel_origin=1.58
    last=[-100.]*8
    wheel=[v[0] for v in MODULES]
    raw=folder/'ros/solver_contacts.csv' if folder.is_dir() else folder
    with (gzip.open(raw,'rt') if raw.suffix=='.gz' else raw.open()) as src:
        rows=sorted((r for r in csv.DictReader(src) if 62.0<=float(r['sim_s'])<=78.55),
                    key=lambda r:float(r['sim_s']))
    cursor=0
    for tick in range(6230,7856,5):
        t=tick/100.
        while cursor<len(rows) and float(rows[cursor]['sim_s'])<=t:
            r=rows[cursor]
            cursor+=1
            i=wheel.index(r['wheel'])
            pair=SimpleNamespace(collision1_name=r['robot'],collision2_name=r['other'])
            if is_rail_contact(pair,i,m.track,True,'rail_roller_collision') and abs(float(r['nz']))>.7:
                last[i]=float(r['sim_s'])
            if is_rail_contact(pair,i,m.track,True,'tire_collision'):
                last[i+4]=float(r['sim_s'])
        mask=sum(1<<i for i,v in enumerate(last) if t-v<=.12)
        # 仅重放支承保护。用单调合成里程与无障碍输入隔离里程、雷达等其他因素。
        d=Inputs(t,distance=1.58+.72*(tick-6230)/1625,ready=True,
                 surfaces=mask,rail=(.78,0.,0.,.89,False,t))
        out=m.step(d)
        if m.phase=='fault':
            print(f't={t:.2f} mask={mask:#04x} reason={out.reason} velocity={out.velocity} clamp={out.clamp}')
            assert out.velocity==(0.,0.,0.) and out.clamp[0]==rt.CLAMP_CANCEL and t<78.55
            return
    raise RuntimeError('recorded obstruction was not intercepted')


if __name__=='__main__':
    replay(Path(sys.argv[1]))
