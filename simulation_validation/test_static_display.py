"""Mock display contracts; not physics or grasp acceptance."""
import copy
import pytest
from simulation_validation.publication import validate_state
from simulation_validation.windows_viewer import display_mode


def fixture():
    manifest=dict(schema=1,run_id='mujoco-static-test',model_sha256='a'*64,
                  state_size=2,capture_kind='static_model_inspection')
    state=dict(schema=1,run_id=manifest['run_id'],model_sha256=manifest['model_sha256'],
               state=[0.,0.],sequence=0,cycle=0,simulation_time_sec=0.,
               real_mj_step_calls=0,mode='static_model_inspection')
    return manifest,state


@pytest.mark.parametrize('streaming,received,age,error',[(False,False,0.,''),(True,True,0.,''),(True,True,500.,'disconnected')])
def test_static_capture_never_labelled_live_or_mj_step_replay(streaming,received,age,error):
    manifest,state=fixture()
    assert validate_state(state,manifest)==state
    assert display_mode(state,streaming,received,age,error)=='STATIC A model inspection / no physics or grasp'


@pytest.mark.parametrize('key,value',[('sequence',1),('cycle',1),('simulation_time_sec',.002),
                                      ('real_mj_step_calls',1),('mode','live_mj_step')])
def test_static_publication_cannot_claim_progress(key,value):
    manifest,state=fixture();state[key]=value
    with pytest.raises(ValueError):validate_state(state,manifest)


def test_static_state_requires_matching_manifest_kind():
    manifest,state=fixture();manifest.pop('capture_kind')
    with pytest.raises(ValueError):validate_state(state,manifest)


def test_historical_finished_and_real_live_labels_preserved():
    assert display_mode({'mode':'finished_mj_step'},True,True,100.,'').startswith('Ubuntu physics finished')
    assert display_mode({'mode':'live_mj_step'},True,True,0.,'')=='LIVE Ubuntu mj_step'
