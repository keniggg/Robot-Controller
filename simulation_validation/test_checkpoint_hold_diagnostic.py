"""Constructed contract tests; physical hold experiments are separate."""
import pytest
from simulation_validation.checkpoint_hold_diagnostic import KIND,validate_config


def config():
    return dict(kind=KIND,prepared=True,execution_authorized=False,required_sim_sec=10.,
                model_sha256='model',state_spec=8191,state_size=140)


@pytest.mark.parametrize('field,value',[
    ('execution_authorized',True),('kind','source_gripper_open_component'),
    ('required_sim_sec',float('nan')),('required_sim_sec',11.),
    ('state_size',139),('state_spec',1),('model_sha256','different')])
def test_hold_contract_rejects_task_authority_extended_budget_and_mixed_state(field,value):
    cfg=config();manifest=config();cfg[field]=value
    with pytest.raises(ValueError):validate_config(cfg,manifest,10.)


def test_frozen_horizon_cannot_be_silently_shortened_or_extended():
    validate_config(config(),config(),10.)
    for duration in (9.,11.,float('nan')):
        with pytest.raises(ValueError):validate_config(config(),config(),duration)
