"""Constructed checkpoint admission tests, not physical or task acceptance."""
from copy import deepcopy
import pytest

from .physical_checkpoint import validate_completed_round


def inputs():
    result=dict(termination='completed',numeric_and_limits_completed=True,stability_qualified=True,
        qpos_written_after_reset=False,run_id='run',metrics=dict(physical_steps=10,simulated_sec=.02))
    manifest=dict(run_id='run',model_sha256='sha')
    snapshot=dict(run_id='run',model_sha256='sha',real_mj_step_calls=10,round_step=10,simulation_time_sec=.02)
    return result,manifest,snapshot


def test_completed_checkpoint_admission_does_not_rewrite_record():
    data=inputs();before=deepcopy(data);validate_completed_round(*data);assert data==before


@pytest.mark.parametrize('group,field,value',[(0,'termination','FINGER_MIMIC_RESIDUAL'),
    (0,'numeric_and_limits_completed',False),(0,'stability_qualified',False),
    (0,'qpos_written_after_reset',True),(2,'run_id','other'),(2,'model_sha256','other'),
    (2,'real_mj_step_calls',9),(2,'round_step',9),(2,'simulation_time_sec',.018)])
def test_incomplete_mixed_or_changed_checkpoint_is_rejected(group,field,value):
    data=inputs();data[group][field]=value
    with pytest.raises(ValueError):validate_completed_round(*data)
