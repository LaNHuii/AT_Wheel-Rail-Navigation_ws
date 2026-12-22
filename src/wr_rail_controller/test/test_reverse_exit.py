from types import SimpleNamespace
import pytest
from wr_rail_controller.reverse_exit import ReverseExit,REVERSE
from wr_rail_controller.runtime_transition import RuntimeTransitionInput as Input,CLAMP_RELEASE


def snapshot(distance=1.,**kwargs):
    fields=dict(rear_observed=True,rear_clear=True,reference_valid=True,
                surface_feedback_valid=True,rail_contact_mask=15,road_confirmed=False,
                lateral_error=0.,heading_error=0.,distance_remaining=distance)
    fields.update(kwargs)
    return SimpleNamespace(**fields)


def moving():
    machine=ReverseExit()
    assert machine.update(Input(),snapshot(),1,0.,False).clamp_action==CLAMP_RELEASE
    assert machine.update(Input(feedback_valid=False),snapshot(),2,0.,False).vx==0
    assert machine.update(Input(),snapshot(),3,0.,True).phase==REVERSE
    return machine


@pytest.mark.parametrize('bad',[dict(rear_observed=False),dict(rear_clear=False),
    dict(reference_valid=False),dict(surface_feedback_valid=False),dict(heading_error=.2),
    dict(lateral_error=.1),dict(lateral_error=float('nan')),dict(rail_contact_mask=16)])
def test_latched_fault(bad):
    m=moving()
    a=m.update(Input(),snapshot(**bad),4,0.,True)
    assert a.failed and a.vx==0 and not a.done
    assert m.update(Input(),snapshot(),5,0.,True).failed


def test_reverse_exit_full_cycle():
    m=moving()
    x=0.
    for i in range(600):
        stop=1+x<=.03
        e=snapshot(1+x,rail_contact_mask=0 if stop else 15,road_confirmed=stop)
        a=m.update(Input(travelled=x),e,i+4,-.05 if not stop else 0.,True)
        assert not a.failed and -.05<=a.vx<=0 and a.vy==a.wz==0
        if a.done:
            break
        x+=a.vx*.05
    assert a.done and a.vx==0 and -.99<x<-.96


def test_three_different_stopped_observations():
    m=moving()
    e=snapshot(0.,rail_contact_mask=0,road_confirmed=True)
    for stamp in (4,4,4,5):
        assert not m.update(Input(travelled=-1),e,stamp,0.,True).done
    assert m.update(Input(travelled=-1),e,6,0.,True).done


@pytest.mark.parametrize('data,e,stamp,speed,straight',[
    (Input(),None,4,0.,True),(Input(),snapshot(),2,0.,True),
    (Input(),snapshot(.3),4,0.,True),(Input(),snapshot(),4,.05,True),
    (Input(),snapshot(),4,-.10,True),(Input(),snapshot(),4,0.,False),
    (Input(feedback_valid=False),snapshot(),4,0.,True),
    (Input(safety_blocked=True),snapshot(),4,0.,True),
    (Input(travelled=-1),snapshot(0.,road_confirmed=True),4,0.,True),
    (Input(travelled=-1),snapshot(0.,rail_contact_mask=0),4,0.,True)])
def test_bad_reverse_observation_stops(data,e,stamp,speed,straight):
    a=moving().update(data,e,stamp,speed,straight)
    assert a.failed and not a.done and a.vx==0.


def test_partial_engagement_no_release():
    a=ReverseExit().update(Input(),snapshot(rail_contact_mask=3),1,0.,False)
    assert a.failed and not a.clamp_action
