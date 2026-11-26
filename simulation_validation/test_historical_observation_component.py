"""Constructed provenance and phase contracts; zero physical grasp trials."""
from copy import deepcopy
from types import SimpleNamespace

import numpy as np
import pytest

from simulation_validation.historical_observation_component import (
    HistoricalObservationComponent, matched_goal)
from simulation_validation.trajectory_component import ARM


def transcript():
    return dict(goals=[dict(goal_id='recorded', goal_stamp_ns=123, source_event=dict(bag_receive_ns=125))],
                results=[dict(goal_id='recorded', goal_stamp_ns=123, bag_receive_ns=145, status=3, error_code=0)])


def test_goal_selection_preserves_real_identity_and_rejects_unmatched_result():
    source=transcript(); before=deepcopy(source)
    assert matched_goal(source, 'recorded')[1]['status']==3
    assert source==before
    source['results'][0]['goal_stamp_ns']=124
    with pytest.raises(ValueError): matched_goal(source,'recorded')


@pytest.mark.parametrize('change', ['failed','duplicate','inverted','missing','wrong_id'])
def test_failure_or_ambiguous_historical_evidence_cannot_authorize_component(change):
    source=transcript()
    if change=='failed': source['results'][0]['error_code']=-1
    if change=='duplicate': source['goals']*=2
    if change=='inverted': source['results'][0]['bag_receive_ns']=124
    if change=='missing': source['results']=[]
    if change=='wrong_id': source['goals'][0]['goal_id']='other'
    with pytest.raises(ValueError): matched_goal(source,'recorded')


def test_display_phases_follow_original_sampler_without_task_claim():
    component=HistoricalObservationComponent.__new__(HistoricalObservationComponent)
    component.config=dict(settle_before_sec=4.,joint_velocity_limits_rad_s=dict.fromkeys(ARM,.02))
    component.spline=SimpleNamespace(initial=np.zeros(6),duration=10.,
        sample=lambda t:(np.full(6,t),np.zeros(6)))
    for seconds,phase in [(1.,'settle_before_observation'),(5.,'historical_observation_motion'),(15.,'historical_observation_hold')]:
        component.command(seconds)
        assert component.phase==phase
        status=component.status()
        assert status['autonomous_grasp_started'] is False
        assert status['stages'][-1]['status']=='blocked'
