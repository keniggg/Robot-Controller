"""Pure contracts and optional model compile; never advances dynamics."""
import ast,json,tempfile
from pathlib import Path
import numpy as np
import pytest
from run_dynamic_pilot import StageTracker,visibility,pause_reason,derive,OBJECTS

def c(l=False,r=False):return {'any_finger':l or r,'bilateral':l and r}

def test_no_state_prescription_after_initialization():
 p=Path(__file__).parent/'run_dynamic_pilot.py';tree=ast.parse(p.read_text());calls=[x for x in ast.walk(tree) if isinstance(x,ast.Call) and isinstance(x.func,ast.Attribute) and x.func.attr=='mj_setState'];assert len(calls)==1
 for x in ast.walk(tree):
  if isinstance(x,(ast.Assign,ast.AugAssign)):
   targets=x.targets if isinstance(x,ast.Assign) else [x.target]
   for target in targets:
    assert not (isinstance(target,ast.Subscript) and isinstance(target.value,ast.Attribute) and target.value.attr in ['qpos','qvel','time'])

def test_contact_stages_from_observed_forces_not_source_labels():
 t=StageTracker(230.,.002,.01);t.update(230.002,'COMPLIANT_CLOSE',c(),.05,.05);assert t.phase=='S1' and t.first_contact is None
 t.update(230.004,'COMPLIANT_CLOSE',c(True),.034,.032);assert t.phase=='S2'
 t.update(230.006,'COMPLIANT_CLOSE',c(True),.033,.031);assert t.phase=='S3'
 for i in range(5):t.update(230.008+i*.002,'HOLDING',c(True,True),.03,.029)
 assert t.phase=='S4' and t.summary()['S4_pass'] and t.events['S4_confirmed']

def test_no_contact_is_incomplete_not_manufactured_success():
 t=StageTracker(230.,.002,.5)
 for i in range(20):t.update(230.+(i+1)*.002,'HOLDING',c(),.02,.02)
 assert t.phase=='S1';s=t.summary();assert not s['S4_pass'] and s['observed_stages']['S2'] is None and s['observed_stages']['S4'] is None

def test_bilateral_history_does_not_substitute_final_hold():
 t=StageTracker(0.,.002,.004);t.update(.002,'COMPLIANT_CLOSE',c(True),.03,.03);t.update(.004,'HOLDING',c(True,True),.02,.02);t.update(.006,'HOLDING',c(True,True),.02,.02);assert t.summary()['S4_pass'];t.update(.008,'HOLDING',c(True),.02,.02);assert not t.summary()['S4_pass'] and t.summary()['max_bilateral_hold_streak_s']>=.004

def test_visibility_denominator_does_not_equate_fov_absence_and_occlusion():
 d=np.full((4,6),.2);p=np.zeros((4,6),bool);v=np.zeros_like(p)
 s=visibility(np,p,v,d);assert s['object_visibility_gt'] is None and s['visibility_state']=='out_of_fov_or_no_projection'
 p[:]=True;s=visibility(np,p,v,d);assert s['visibility_state']=='fully_occluded' and s['object_visibility_gt']==0
 assert s['target_touches_image_border'] and not s['whole_object_visibility_evaluated']

def test_invalid_depth_and_projection_subset_contract():
 p=np.ones((2,3),bool);d=np.array([[0,.2,np.nan],[np.inf,-1,3.]])
 assert visibility(np,p,p,d)['valid_depth_ratio']==1/6
 with pytest.raises(ValueError):visibility(np,np.zeros_like(p),p,d)

def test_deadline_and_explicit_pause_without_waiting():
 with tempfile.TemporaryDirectory(prefix='p3r_pause_contract_') as x:
  r=Path(x);(r/'logs').mkdir();(r/'deadline_policy.json').write_text(json.dumps({'deadline_epoch':123.}))
  assert pause_reason(r,122.9) is None;assert pause_reason(r,123.)=='user_deadline_reached'
  (r/'logs/USER_PAUSE_REQUESTED.json').write_text('{}');assert pause_reason(r,100.)=='explicit_user_pause_flag'

def test_objects_explicitly_synthetic_and_vertical_extent_preserved():
 assert len(OBJECTS)==3 and len({x['object_id'] for x in OBJECTS})==3
 assert all(x['dimensions_m'][2]==.0125 for x in OBJECTS)
 assert sum(x['reference'] for x in OBJECTS)==1


def test_canonical_pause_latch_and_signal_safe_checkpoint_boundary(monkeypatch):
 import run_dynamic_pilot as module
 monkeypatch.setattr(module,'_SIGNAL_PAUSE_REASON',None)
 with tempfile.TemporaryDirectory(prefix='p3r_latch_contract_') as x:
  r=Path(x);(r/'logs').mkdir();(r/'pause_latch.json').write_text(json.dumps({'paused':False}));assert pause_reason(r,1.) is None
  (r/'pause_latch.json').write_text(json.dumps({'paused':True}));assert pause_reason(r,1.)=='canonical_pause_latch'
  (r/'pause_latch.json').unlink();module.signal_pause_handler(2,None)
  with pytest.raises(module.CooperativePause):module.require_active(r)
  monkeypatch.setattr(module,'_SIGNAL_PAUSE_REASON',None)


def test_inactive_deadline_does_not_auto_authorize_or_block_new_work():
 with tempfile.TemporaryDirectory(prefix='p3r_inactive_contract_') as x:
  r=Path(x);(r/'logs').mkdir();(r/'deadline_policy.json').write_text(json.dumps({'deadline_epoch':1.,'active':False}));assert pause_reason(r,5.) is None
