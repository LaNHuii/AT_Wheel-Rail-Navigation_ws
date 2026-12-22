import pytest
from wr_global_navigation.return_events import ReturnEvents


@pytest.mark.parametrize('source',['mission_complete','battery_low'])
def test_rising_edge_only(source):
    events=ReturnEvents()
    assert [events.update(source,x) for x in [False,True,True,False,False,True]] == [
        False,True,False,False,False,True]


def test_independent_events_and_no_false_cancel():
    events=ReturnEvents()
    assert events.update('battery_low',True)
    assert events.update('mission_complete',True)
    assert not events.update('mission_complete',False)
    assert not events.update('battery_low',True)
    with pytest.raises(ValueError):
        events.update('invalid',True)
