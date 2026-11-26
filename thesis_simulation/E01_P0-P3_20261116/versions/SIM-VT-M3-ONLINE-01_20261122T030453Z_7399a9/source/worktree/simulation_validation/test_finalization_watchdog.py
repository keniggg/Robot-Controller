from copy import deepcopy
import pytest
from simulation_validation.finalization_watchdog import validate_completion


def marker():
    return dict(kind='mujoco_physical_stepping_finished',run_id='current',real_steps=100,
        finished_monotonic_ns=100_000_000_000)


def test_record_sealing_has_separate_finite_grace_without_faking_physics():
    assert validate_completion(marker(),'current',100,106_000_000_000,10.)
    with pytest.raises(TimeoutError,match='finalization_timeout'):
        validate_completion(marker(),'current',100,110_000_000_001,10.)


@pytest.mark.parametrize('key,value',[('run_id','old'),('real_steps',99),
    ('real_steps',True),('finished_monotonic_ns',107_000_000_000),('kind','viewer_finished')])
def test_stale_wrong_owner_extra_physics_or_future_marker_rejected(key,value):
    m=marker();m[key]=value
    with pytest.raises(ValueError):validate_completion(m,'current',100,106_000_000_000,10.)
