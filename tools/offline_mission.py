#!/usr/bin/env python3
"""Logic-only greenhouse regression. Never imports ROS or sends a command.
Nav responses and post-entry states are fixtures. No wheel/rail dynamics."""
from pathlib import Path
import argparse
import csv
import sys
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'/p) for p in ('wr_person_following','wr_rail_controller')]
from wr_rail_controller.greenhouse import Mission, Inputs
from wr_rail_controller.runtime_transition import CLAMP_RELEASE, CLAMP_IDLE

CASES=('normal','guide_loss','guide_change','stationary','obstacle','stale_scan',
       'low_on_rail','return_on_rail','low_on_road','return_during_reverse',
       'lost_localization','manual_takeover','exit_contact','nav_failure')


def require(condition, why):
    if not condition:
        raise AssertionError(why)


def run(plan,case):
    m=Mission(plan)
    distance=0.
    dt=.05
    goals=[]
    exits=[]
    entries=[]
    nav='idle'
    fb=(0,CLAMP_IDLE,0,[False]*4,[0.]*4)
    event=None
    holds=0
    for i in range(20000):
        t=i*dt
        phase=m.phase
        depth=distance-m.anchor if m.anchor is not None else -.95
        rail=(max(.75,-depth),0.,0.,.93,False,(i//2)*.1)
        d=Inputs(t,distance=distance,feedback=fb,ready=True,surfaces=0,rail=rail,
                 road=phase not in ('follow','reverse') or depth<-.75,
                 at_goal=nav=='arrived' or phase=='wait',nav=nav)
        if phase=='wait':
            d.person=(1.85,0.,True)
            d.person_key=(m.index+1,42)
        elif phase=='follow':
            d.person=(.65,0.,True)
            d.person_key=(m.index+1,42)
        trigger=(phase=='follow' and depth>=1.1)
        if case in ('low_on_road','nav_failure','lost_localization'):
            trigger=phase=='navigate' and nav=='running'
        if case=='return_during_reverse':
            trigger=phase=='reverse' and depth<2.
        if case=='exit_contact':
            trigger=phase=='reverse' and depth<=-.90
        if event is None and case!='normal' and trigger:
            event=i
        inject=event is not None and i-event<10
        if inject:
            if case=='guide_loss': d.person=None
            if case=='guide_change': d.person_key=(1,99)
            if case=='stationary': d.person=(.65,0.,False)
            if case=='obstacle': d.rail=(*rail[:4],True,rail[5])
            if case=='stale_scan': d.rail=(*rail[:5],t-.6)
            if case in ('low_on_rail','low_on_road'): d.low=True
            if case in ('return_on_rail','return_during_reverse'): d.return_home=True
            if case=='manual_takeover': d.manual=True
            if case=='exit_contact': d.surfaces=8
            if case=='lost_localization': d.road=False
            if case=='nav_failure': d.nav='failed'
        if nav=='running': d.nav_cmd=(.1,0.,0.)
        out=m.step(d)
        if inject and case in ('guide_loss','guide_change','stationary','obstacle','stale_scan','lost_localization'):
            require(out.velocity==(0.,0.,0.) and not out.goal,'hold failed')
            holds+=1
        if phase in ('reverse','follow','clear') or m.phase=='reverse':
            require(out.velocity[1:]==(0.,0.) and not out.goal,'non-longitudinal or premature Nav2 command')
        if m.phase=='reverse':
            require(-.05<=out.velocity[0]<=0.,'bad reverse speed')
        if phase=='follow' and m.phase=='reverse' and case not in ('low_on_rail','return_on_rail'):
            require(depth>=plan['tracks'][m.track]['stop_m'],'left row too early')
        if m.phase=='fault':
            require(out.velocity==(0.,0.,0.) and out.cancel_nav,'fault failed to stop')
            expected={'exit_contact':'exit surface','manual_takeover':'manual takeover','nav_failure':'Nav2 failed'}
            require(case in expected and expected[case] in m.fault,m.fault)
            return 'stopped',goals,exits,holds,t,m.fault
        if out.cancel_nav:
            nav='idle'
        elif out.goal:
            require(m.anchor is None and d.road,'goal before exit')
            label='home' if phase=='home' else m.track
            expected=plan['home'] if label=='home' else plan['tracks'][label]['approach']
            require(out.goal==tuple(expected),'wrong goal')
            goals.append(label)
            nav='running'
        elif nav=='running' and d.road: nav='arrived'
        elif nav=='arrived': nav='idle'
        if m.phase=='enter':
            # Only this offline harness supplies the assumed post-entry starting state.
            require(phase=='wait' and m.anchor is not None,'entry without reference')
            entries.append(m.track)
            distance=m.anchor+.55
            m.follow.start()
            m.change('follow',t)
            continue
        if out.clamp:
            action,mask,seq=out.clamp
            require(action==CLAMP_RELEASE and mask==15 and depth<=-.90,'bad exit release')
            fb=(seq,CLAMP_IDLE,mask,[False]*4,[0.]*4)
        if phase=='clear' and m.phase in ('home','navigate'):
            exits.append(entries[-1])
        if phase in ('follow','reverse'):
            distance+=out.velocity[0]*dt
        if m.phase=='done':
            expected=plan['order']
            if case in ('low_on_rail','return_on_rail','return_during_reverse','low_on_road'):
                expected=expected[:1]
            require(goals==expected+['home'],'goal order')
            require(entries==exits==([] if case=='low_on_road' else expected),'entry/exit count')
            require(case=='normal' or event is not None,'missing event')
            require(case not in ('exit_contact','manual_takeover','nav_failure'),'fault not latched')
            return 'home',goals,exits,holds,t,''
    raise AssertionError('timeout')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,default=ROOT/'src/wr_gazebo/config/greenhouse.yaml')
    args=parser.parse_args()
    plan=yaml.safe_load(args.plan.read_text())
    writer=csv.writer(sys.stdout)
    writer.writerow(['scenario','result','goals','exits','hold_ticks','synthetic_seconds','reason'])
    for case in CASES:
        result,goals,exits,holds,t,reason=run(plan,case)
        writer.writerow([case,result,' '.join(goals),' '.join(exits),holds,round(t,2),reason])
