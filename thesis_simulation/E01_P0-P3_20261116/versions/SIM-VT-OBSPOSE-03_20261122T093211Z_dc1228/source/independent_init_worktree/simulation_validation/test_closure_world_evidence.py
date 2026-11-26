"""Constructed owner-only contact checks; actual closure is separate."""
from copy import deepcopy
import pytest
from simulation_validation.closure_world_evidence import ClosureWorldChecks


def sample():
    return dict(target_position_m=[0.,0.,0.],aperture_m=.02,contact_pairs=[
        dict(body1='diagnostic_target',body2=name,distance_m=-.0001,
            position_m=[x,0.,0.],normal_contact_frame=[sign,0.,0.],normal_force_n=.2)
        for name,x,sign in [('Link7',-.01,-1.),('Link8',.01,1.)]])


@pytest.fixture
def checks():
    from simulation_validation.a_twin_evaluator import load_engine
    mj,np,engine=load_engine()
    return ClosureWorldChecks(engine,np)


def test_loaded_endpoint_is_only_component_evidence(checks):
    r=sample();assert checks.observe(r,checks.np.array([1.,0.,0.]),'COMPLIANT_CLOSE') is None
    result=checks.result({'constructed':'endpoint'},'SIMULATION_CLOSURE_ENDPOINT_REQUESTED')
    assert result['closure_component_verified'],result['failure']
    assert result['simulation_phase_success'] is None and result['full_task_success'] is None
    assert result['real_tactile_claim'] is False and result['lift_tested'] is False
    assert not checks.result(None,'FINGER_TRACKING_ERROR')['closure_component_verified']


@pytest.mark.parametrize('failure',['early_contact','collision','lift','single_finger_motion'])
def test_original_contact_and_phase_checks_reject(checks,failure):
    r=sample();axis=checks.np.array([1.,0.,0.]);phase='COMPLIANT_CLOSE'
    if failure=='early_contact':phase='APPROACH_TARGET'
    elif failure=='collision':r['contact_pairs'][0]['body2']='Link6'
    elif failure=='lift':phase='LIFT_OBJECT'
    elif failure=='single_finger_motion':
        r['contact_pairs'].pop()
        assert checks.observe(r,axis,phase) is None
        r['target_position_m'][1]=.00201
    assert checks.observe(r,axis,phase) is not None
