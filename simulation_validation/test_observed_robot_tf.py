"""Constructed transport inputs; recorded physical replay is separate."""
from types import SimpleNamespace
import pytest
from simulation_validation.observed_robot_tf import ARM,accepted_arm_sample


def sample():
    return SimpleNamespace(header=SimpleNamespace(frame_id='sdk_measured',
        stamp=SimpleNamespace(to_nsec=lambda:20)),name=list(reversed(ARM)),position=[.6,.5,.4,.3,.2,.1])


def test_named_positions_and_original_stamp_are_preserved():
    msg=sample();before=msg.position.copy()
    assert accepted_arm_sample(msg,10,30)==(20,[.1,.2,.3,.4,.5,.6])
    assert msg.position==before


@pytest.mark.parametrize('last,now',[(20,30),(21,30),(10,19)])
def test_old_duplicate_or_future_measurements_do_not_refresh_tf(last,now):
    with pytest.raises(ValueError,match='time'):accepted_arm_sample(sample(),last,now)


@pytest.mark.parametrize('case',['requested','duplicate','missing','nan','boolean'])
def test_invalid_or_commanded_positions_cannot_become_observed_tf(case):
    msg=sample()
    if case=='requested':msg.header.frame_id='sdk_transmitted'
    if case=='duplicate':msg.name[0]=msg.name[1]
    if case=='missing':msg.name.pop()
    if case=='nan':msg.position[0]=float('nan')
    if case=='boolean':msg.position[0]=True
    with pytest.raises(ValueError):accepted_arm_sample(msg,0,30)
