"""离线状态机测试。夹轨、导航、点云由测试输入提供，不作为物理验收。"""
import math
import pytest
from wr_rail_controller.greenhouse import Mission, Inputs
from wr_rail_controller.runtime_transition import CLAMP_START_PROBE, CLAMP_RELEASE


PLAN=dict(order=['R1','L2'],home=[0,0,0],tracks={
    'R1':dict(approach=[.25,2.2,0],stop_m=3.35),
    'L2':dict(approach=[-.25,3.8,math.pi],stop_m=3.35)})


def data(t=0.,distance=0.,**inputs):
    d=Inputs(t,distance,ready=True,surfaces=0,road=True,at_goal=True,
             rail=(.95,0.,0.,.95,False,t),person=(1.7,0.,True),person_key=(3,41),
             feedback=(0,0,0,[False]*4,[0.]*4))
    for k,v in inputs.items():
        setattr(d,k,v)
    return d


def test_no_early_start_or_stale_cloud():
    m=Mission(PLAN)
    assert m.step(data()).goal==(.25,2.2,0)
    m.step(data(nav='arrived'))
    for t in range(8):
        m.step(data(t,person=None))
        m.step(data(t,person=(.5,.85,True)))
        m.step(data(t,rail=(.95,0.,0.,.90,True,t)))
    for i in range(8):
        m.step(data())
    assert m.phase=='wait'


@pytest.mark.parametrize('interrupt',['low','return_home',None])
def test_three_modes_and_handoff(interrupt):
    m=Mission(PLAN)
    t=s=0.
    visited=[]
    actions=[]
    d=data()
    for i in range(8000):
        d.now=t
        d.distance=s
        d.surfaces=15 if m.transition and m.phase=='enter' and m.transition.phase in ('rear_advance','final_probe') else 0
        d.rail=(.95,0.,0.,.95,False,t)
        if m.phase in ('navigate','home'):
            d.nav='arrived' if m.sent else 'idle'
        else:
            d.nav='idle'
        if m.phase=='follow' and interrupt:
            setattr(d,interrupt,True)
        if m.phase=='reverse':
            d.person=None
        else:
            d.person=(1.4,0.,True)
        out=m.step(d)
        if out.goal:
            visited.append(out.goal)
        if out.clamp:
            a,mask,seq=out.clamp
            actions.append((a,mask))
            d.feedback=(seq,3 if a==1 else 0,mask,[a==1]*4,[.14 if a==1 else 0.]*4)
        vx,vy,wz=out.velocity
        if m.phase=='reverse':
            assert vx<=0 and vy==wz==0
        s+=vx*.05
        t+=.05
        assert m.phase!='fault',m.fault
        if m.phase=='done':
            break
    assert m.phase=='done'
    assert visited[-1]==(0,0,0)
    assert len(visited)==(2 if interrupt else 3)
    assert actions==[(1,3),(3,3),(1,15),(3,15),(3,15)]*(len(visited)-1)


def test_feedback_sequence_and_nonzero_release_block_advance():
    m=Mission(PLAN)
    m.step(data())
    m.step(data(nav='arrived'))
    for t in range(5):
        m.step(data(t*.1))
    for i in range(16):
        o=m.step(data(6+i*.1,.75))
        if o.clamp:
            break
    assert o.clamp==(CLAMP_START_PROBE,3,1)
    old=(0,3,3,[True]*4,[0.]*4)
    assert not m.step(data(8,.75,feedback=old)).clamp
    assert m.transition.phase=='front_probe'
    m.step(data(9,.75,feedback=(1,*old[1:])))
    assert m.step(data(9.1,.75)).clamp==(CLAMP_RELEASE,3,2)
    for i in range(4):
        assert m.step(data(10+i,.75,feedback=(2,0,3,[False]*4,[.1]*4))).velocity[0]==0
    assert m.transition.phase=='front_release'


def test_manual_takeover_does_not_resume_old_nav():
    m=Mission(PLAN)
    m.step(data())
    assert m.step(data(manual=True)).cancel_nav
    assert m.step(data(nav='running',nav_cmd=(.2,0.,0.))).velocity==(0.,0.,0.)
    assert m.phase=='fault'


def test_no_return_to_navigation_from_short_exit():
    m=Mission(PLAN)
    m.phase='reverse'
    m.anchor=1.
    assert m.step(data(distance=.85)).velocity[0]<0
    assert m.step(data(distance=.08,road=False)).velocity==(0.,0.,0.)
    assert m.phase=='fault'


def test_abort_during_probe_requires_zero():
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=1.
    assert m.step(data(return_home=True)).clamp==(CLAMP_RELEASE,15,1)
    assert m.phase=='abort_zero'
    m.step(data(feedback=(1,0,15,[False]*4,[0.]*4)))
    assert m.phase=='reverse'


def test_stationary_target_cannot_trigger_entry():
    m=Mission(PLAN)
    m.phase='wait'
    for i in range(10):
        m.step(data(t=i,person=(1.7,0.,False)))
    assert m.phase=='wait'


def test_clamp_timeout_requires_reverse_before_new_alignment():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=1.
    m.transition=rt.RuntimeRailTransition('enter')
    m.transition.phase=rt.FRONT_PROBE
    m.step(data(distance=.80))
    timeout=(1,4,3,[False]*4,[.2]*4)
    assert m.step(data(distance=.80,feedback=timeout)).clamp==(CLAMP_RELEASE,15,2)
    assert m.step(data(distance=.80,feedback=timeout)).velocity==(0.,0.,0.)
    zero=(2,0,15,[False]*4,[0.]*4)
    assert m.step(data(distance=.80,feedback=zero)).velocity==(-.04,0.,0.)
    assert m.transition.phase==rt.RETRY_RELEASE
    m.step(data(t=1.,distance=.34,feedback=zero,rail=(.67,0.,0.,.9,False,1.)))
    assert m.transition.phase==rt.ALIGN


def test_stop_on_rail_drift_or_invalid_person():
    m=Mission(PLAN)
    m.phase='follow'
    m.anchor=0.
    assert m.step(data(distance=1.,rail=(.8,.09,0.,.9,False,1.))).velocity==(0.,0.,0.)
    assert m.step(data(distance=1.,person=(1.,float('nan'),True))).velocity==(0.,0.,0.)


@pytest.mark.parametrize('mask',[-1,0,3,7,11,0x80,0x8f])
def test_rear_advance_requires_physical_support(mask):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=0.
    m.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig())
    m.transition.phase=rt.REAR_ADVANCE
    m.transition._phase_travel_origin=0.
    o=m.step(data(1.,.73,surfaces=mask))
    assert m.phase=='fault' and o.velocity==(0.,0.,0.)
    assert o.clamp[0]==rt.CLAMP_CANCEL


def test_lost_support_during_settle_blocks_probe():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=0.
    m.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig())
    m.transition.phase=rt.REAR_ADVANCE
    m.transition._phase_travel_origin=0.
    assert not m.step(data(1.,.73,surfaces=15)).clamp
    assert not m.step(data(1.1,.73,surfaces=15)).clamp
    assert m.step(data(1.21,.73,surfaces=7)).clamp[0]==rt.CLAMP_CANCEL


def test_roller_and_tire_have_same_linear_speed():
    from wr_rail_controller.swerve_math import mixed_axle_speeds
    for vx in [.05,.8,-.05]:
        speeds=mixed_axle_speeds(vx,.04,.0935,8.)
        assert max(map(abs,speeds))<=8.
        for omega,r in zip(speeds,[.04,.04,.0935,.0935]):
            assert omega*r==pytest.approx(max(-.32,min(.32,vx)))


def test_front_over_center_with_skewed_body_cannot_enter():
    from wr_rail_controller import runtime_transition as rt
    from wr_rail_controller.greenhouse import rail_offsets,aligned_for_entry
    angle=.02
    lateral=-.355*math.sin(angle)
    front,rear,ahead=rail_offsets(lateral,angle)
    assert abs(front)<1.e-8 and abs(rear)>.014
    assert not aligned_for_entry(lateral,angle)
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=0.
    m.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig(
        front_probe_entry_x=-.15,rear_advance_speed=.05))
    m.transition.phase=rt.APPROACH
    for i in range(10):
        o=m.step(data(i*.1,-.55,rail=(.75,lateral,angle,.9,False,i*.1)))
        assert o.velocity[0]==0. and not o.clamp
    assert o.velocity==(0.,0.,0.)  # 车轮接近入口后禁止横移和转向
    for i in range(12):
        assert m.step(data(1.+i*.01,-.55,rail=(.75,0.,0.,.9,False,1.))).velocity[0]==0.
    for i in range(1,6):
        o=m.step(data(1.+i*.1,-.55))
    assert o.velocity[0]>0 and o.velocity[1:]==(0.,0.)


def test_alignment_lost_after_release_stops_rear():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=0.
    m.transition=rt.RuntimeRailTransition('enter',rt.RuntimeTransitionConfig(
        front_probe_entry_x=-.15,rear_advance_speed=.05))
    m.transition.phase=rt.REAR_ADVANCE
    m.rear_check=0.
    for i in range(5):
        assert m.step(data(.1*i,-.20)).velocity==(0.,0.,0.)
    assert m.step(data(.5,-.2)).velocity==(.05,0.,0.)
    o=m.step(data(.6,-.19,rail=(.78,.015,-.052,.89,False,.6)))
    assert o.velocity==(0.,0.,0.) and m.phase=='fault'


def test_rear_wait_restarts_after_invalid_cloud():
    from wr_rail_controller.greenhouse import AlignmentWindow
    w=AlignmentWindow()
    for i in range(5):
        assert not w.observe(data(i*.1).rail)
    assert not w.observe(None)
    assert not w.observe(data(.6).rail)
    assert not w.observe(data(1.2).rail)
    assert w.count==1


def test_first_forward_command_requires_new_aligned_scans_after_recentering():
    m=Mission(PLAN)
    m.step(data())
    m.step(data(nav='arrived'))
    for i in range(5):
        m.step(data(t=i*.1))
    for i in range(10):
        # 前两帧确认偏差，0.7 秒才开始滚动。
        frac=min(1.,max(0.,(i-2)/5.))
        o=m.step(data(.5+i*.1,rail=(.95,.004,.020,.90,False,.5+i*.1),
                      wheel_motion=(.00384*frac,.0192*frac)))
        assert o.velocity[0]==0 and m.transition.phase=='align'
    for i in range(20):
        o=m.step(data(1.8+i*.01,rail=(.95,0.,0.,.90,False,1.8)))
        assert o.velocity[0]==0 and m.transition.phase=='align'
    for i in range(1,6):
        assert m.step(data(1.9+i*.1)).velocity[0]==0
    assert m.transition.phase=='approach'
    for i in range(1,6):
        assert m.step(data(2.4+i*.1)).velocity[0]==0
    assert m.step(data(3.)).velocity[0]>0


@pytest.mark.parametrize('scan',[None,1.31,.89])
def test_rear_advance_rejects_lost_or_discontinuous_rail(scan):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=0.
    m.transition=rt.RuntimeRailTransition('enter')
    m.transition.phase=rt.REAR_ADVANCE
    m.alignment.last=1.
    rail=(.75,0.,0.,.9,False,scan) if scan is not None else None
    o=m.step(data(1.31,-.1,rail=rail))
    assert m.phase=='fault' and o.velocity==(0.,0.,0.)
    assert m.step(data(1.41,-.1)).velocity==(0.,0.,0.)


def test_lidar_distance_catches_uncommanded_creep_on_concrete():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.93
    m.transition=rt.RuntimeRailTransition('enter')
    for t in (.8,.9):
        assert m.step(data(t,rail=(.93,.117,-.056,.88,False,t))).velocity==(0.,0.,0.)
    a=m.step(data(1.,rail=(.93,.117,-.056,.88,False,1.)))
    b=m.step(data(1.1,rail=(.91,.11,-.04,.90,False,1.1)))
    assert a.velocity==b.velocity and a.velocity[0]==0. and a.velocity[1]>0.
    c=m.step(data(1.2,rail=(.837,-.001,.003,.87,False,1.2)))
    assert m.phase=='fault' and c.velocity==(0.,0.,0.)
    assert 'getting closer' in c.reason


def test_lateral_correction_requires_settle_and_has_retry_limit():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    motion=(0.,0.)
    for i in range(300):
        t=.05*i
        o=m.step(data(t,rail=(.95,.008,.002,.9,False,t),wheel_motion=motion))
        motion=tuple(x+.05*v for x,v in zip(motion,o.velocity[1:]))
        assert o.velocity[0]==0
        if .45<=t<.95:
            assert o.velocity==(0.,0.,0.)
        if m.phase=='fault':
            break
    assert m.corrections==5 and m.phase=='fault' and t<10


def test_encoder_correction_waits_for_rolling_and_rejects_stall():
    from wr_rail_controller import runtime_transition as rt
    for stalled in [False,True]:
        m=Mission(PLAN)
        m.phase='enter'
        m.anchor=.95
        m.transition=rt.RuntimeRailTransition('enter')
        motion=(0.,0.)
        for i in range(31):
            t=i*.1
            o=m.step(data(t,rail=(.95,.01,0.,.9,False,t),wheel_motion=motion))
            assert o.velocity[0]==0.
            if 2<=i<14:
                assert o.velocity[1]>0.
            if not stalled and i>=10:
                motion=(motion[0]+o.velocity[1]*.1,0.)
            if not stalled and i==14:
                assert o.velocity==(0.,0.,0.) and m.phase=='enter'
                break
        if stalled:
            assert m.phase=='fault' and 'missing or reversed' in m.fault


def test_missing_surface_feedback_blocks_alignment():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    assert m.step(data(surfaces=-1)).velocity==(0.,0.,0.)
    assert m.phase=='fault'


@pytest.mark.parametrize('age',[.23,-.03])
def test_aged_or_future_scan_cannot_keep_approach_moving(age):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    m.transition.phase=rt.APPROACH
    for i in range(6):
        o=m.step(data(i*.1))
    assert o.velocity[0]>0.
    t=.5+age
    o=m.step(data(t,rail=(.95,0.,0.,.9,False,.5)))
    assert o.velocity==(0.,0.,0.) and m.alignment.count==0


def test_crossing_near_zone_during_correction_stops():
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    m.transition.phase=rt.APPROACH
    for i in range(3):
        o=m.step(data(.1*i,.38,rail=(.77,.01,.01,.9,False,.1*i)))
    assert o.velocity[:2]==(0.,0.) and o.velocity[2]>0.
    o=m.step(data(.25,.40))
    assert o.velocity==(0.,0.,0.) and m.phase=='fault'


@pytest.mark.parametrize('dy,yaw',[(-.003,.009),(.006,-.010),(-.008,.026)])
def test_fine_correction_prioritizes_yaw_then_remeasures(dy,yaw):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    for i in range(3):
        o=m.step(data(.1*i,rail=(.95,dy,yaw,.9,False,.1*i)))
    assert o.velocity[:2]==(0.,0.) and o.velocity[2]*yaw>0.
    o=m.step(data(.7,wheel_motion=(0.,yaw)))
    assert o.velocity==(0.,0.,0.)
    for i in range(3):
        t=1.25+i*.1
        o=m.step(data(t,rail=(.95,-.005,.0005,.9,False,t),wheel_motion=(0.,yaw)))
    assert o.velocity[0]==0. and o.velocity[1]<0. and o.velocity[2]==0.


def test_road_margin_rejects_borderline_forward_projection():
    from wr_rail_controller.greenhouse import aligned_for_entry,aligned_on_road
    assert aligned_for_entry(.0013,.0036)
    assert not aligned_on_road(.0013,.0036)
    assert not aligned_on_road(.0026,0.)
    assert aligned_on_road(.001,.002)


@pytest.mark.parametrize('sign',[1.,-1.])
def test_turn_loss_is_bounded_and_never_permits_forward(sign):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    def sample(t,yaw,travel):
        return m.step(data(t,rail=(.95,-.005,sign*yaw,.9,False,t),
                           wheel_motion=(0.,sign*travel)))
    for i in range(3):
        first=sample(i*.1,.00936,0.)
    assert first.velocity[2]*sign>0.
    assert sample(1.10,-.035,.00922).velocity==(0.,0.,0.)
    for i in range(3):
        second=sample(1.75+i*.1,.00717,.00922)
    assert second.velocity[:2]==(0.,0.)
    assert second.velocity[2]==pytest.approx(sign*.96*(.00717+.00703)/.30)
    assert m.alignment.count==0
    assert m.corrections==2


@pytest.mark.parametrize('previous',[(.009,.009,0.),(-.009,-.009,1.2),(.009,.030,1.2)])
def test_turn_loss_rejects_stale_reversed_and_inconsistent_cycles(previous):
    from wr_rail_controller import runtime_transition as rt
    m=Mission(PLAN)
    m.phase='enter'
    m.anchor=.95
    m.transition=rt.RuntimeRailTransition('enter')
    m.last_turn=previous
    for i in range(3):
        t=2.+i*.1
        o=m.step(data(t,rail=(.95,0.,.007,.9,False,t)))
    assert o.velocity[2]==pytest.approx(.96*.007/.30)
    assert m.last_turn is None


def test_identity_change_restarts_observation_window():
    m=Mission(PLAN)
    m.change('wait',0.)
    for i in range(4):
        m.step(data(i*.1))
    for i in range(4,8):
        m.step(data(i*.1,person_key=(3,42)))
        assert m.phase=='wait'
    m.step(data(.8,person_key=(3,42)))
    assert m.phase=='enter' and m.guide==(3,42)


def test_guide_lost_changed_or_restarted_session():
    m=Mission(PLAN)
    m.phase='follow'
    m.anchor=0.
    m.guide=(3,41)
    m.follow.start()
    assert m.step(data(0.,1.)).velocity[0]>0.
    for lost in [dict(person=None),dict(person_key=(3,42)),dict(person_key=(4,41)),
                 dict(rail=(.9,0.,0.,.9,False,.2))]:
        assert m.step(data(.5,1.,**lost)).velocity==(0.,0.,0.)
    assert m.step(data(.6,1.)).velocity[0]>0.


@pytest.mark.parametrize('mask',[-1,1,8,16,128])
def test_no_exit_clearance_while_wheels_touch_rail(mask):
    m=Mission(PLAN)
    m.phase='reverse'
    m.anchor=1.
    out=m.step(data(.1,.08,surfaces=mask))
    assert m.phase=='fault' and out.velocity==(0.,0.,0.) and not out.goal
