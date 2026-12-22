import math
import pytest
from wr_rail_controller.clamp_logic import SimulatedProbeFilter, ClampDetector


@pytest.mark.parametrize('motion', ['steady','scan','reverse','oscillating','lost','weak','gap'])
def test_probe_confirmation_with_physics_feedback(motion):
    filt=SimulatedProbeFilter()
    det=ClampDetector(latch_contacts=False,confirmation_duration=3.)
    confirmed=[]
    for i in range(221):
        t=i*.02
        angle=.2+(.0001 if i%2 else 0.)
        if motion=='scan':
            angle+=t*.06
        elif motion=='reverse':
            angle-=t*.06
        elif motion=='oscillating':
            angle+=.025*math.sin(t*25)
        contact=not (motion=='lost' and i==105)
        if motion=='gap' and 103<=i<=110:
            continue
        speed,torque,dt=filt.update(t,[angle]*4,[.8 if motion=='weak' else 2.]*4,[contact]*4)
        result=det.update([angle]*4,speed,torque,dt)
        if all(result):
            confirmed.append(t)
    if motion=='steady':
        assert confirmed and confirmed[0]>=3.28
    else:
        assert not confirmed


def test_repeated_stamp_cannot_extend_hold_and_bad_input_clears_history():
    f=SimulatedProbeFilter()
    for i in range(50):
        speed,effort,dt=f.update(i/50,[.1]*4,[2.]*4,[1.]*4)
    assert speed[0]==0 and effort[0]>1
    assert f.update(49/50,[.1]*4,[2.]*4,[1.]*4)[2]==0
    speed,effort,dt=f.update(1.,[math.nan]*4,[2.]*4,[1.]*4)
    assert math.isinf(speed[0]) and effort[0]==0 and dt==0
