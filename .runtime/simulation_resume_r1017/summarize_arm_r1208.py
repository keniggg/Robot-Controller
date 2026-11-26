import collections,json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'arm_write_barrier_fixture_r1208'
old_ref=reference(C/'arm_write_barrier_checks_r1207/results.json');new_ref=reference(C/'arm_write_barrier_checks_r1207c/results.json')
old=json.loads(checked_path(old_ref).read_bytes());new=json.loads(checked_path(new_ref).read_bytes());assert old['all_passed'] and new['all_passed']
assert old['total_cases']==297 and new['retained_cases']==297 and new['new_cases']==8 and new['total_cases']==305
assert new['retained_results']==old_ref and new['source_manifest']==reference(C/'source_manifest_r1207c.json')
roots=[C/'arm_write_barrier_checks_r1207/group_0/testdata',C/'arm_write_barrier_checks_r1207b/tests/testdata',C/'arm_write_barrier_checks_r1207c/tests/testdata'];cases=[]
for root in roots:
 for path in sorted(list(root.glob('**/typed_native/results.json'))+list(root.glob('**/additional_typed_native/results.json'))):
  record=json.loads(path.read_bytes())
  assert record['mj_steps']==0 and record['historical_raw_arm_replay'] is False and record['physics_passed'] is False
  raw=[]
  for i,call in enumerate(record['calls']):
   for kind in ('request','response'):
    ref=reference(path.parent/'typed_records'/('%03d_%s.bin'%(i,kind)));assert ref['sha256']==call[kind+'_sha256'];raw.append(ref)
  config=record['source_configuration'];assert config['hardware_connected'] is False and config['ros_master_connected'] is False
  for item in config['source']+config['adapter']+[config['binary']]:checked_path(item)
  cases.append(dict(result=reference(path),outcome=record['outcome'],negative_control=record.get('negative_control'),typed_records=raw,native_configuration=reference(path.parent/'execution/physical_reference/configuration.json'),calls=record['calls']))
expected={'expected_original_native_rejection':1,'candidate_original_native_armed':1,'candidate_after_original_typed_callback_delivery':1,'expected_missing_callback_drain_deadline':1,'expected_candidate_rejection':6,'expected_changed_pending_rejection':1,'expected_body_exception_cleanup':1,'outer_original_native_arm_passed_inner_reentry_rejected':1,'expected_after_capture_identity_rejection':4,'expected_changed_gripper_word_rejection':1,'expected_failed_terminal_next_goal_rejection':1,'original_next_goal_native_arm_passed_with_different_prepare_baseline':1}
assert len(cases)==20 and dict(collections.Counter(x['outcome'] for x in cases))==expected
s,b=_storage(out,'ssd');out.mkdir()
result=dict(schema=1,kind='constructed_native_arm_handoff_fixture_summary',all_passed=True,source_manifest=new['source_manifest'],checks=new_ref,original_checks=old_ref,baseline_rejection_reproduced=True,candidate_original_native_armed=True,committed_callback_drain_passed=True,next_goal_different_baseline_passed=True,physical_steps=0,historical_raw_arm_replay=False,cases=cases,full_task_success=False,hardware_connected=False,lift_tested=False,scope='constructed typed inputs through original native state machines; no actual physical feedback acceptance',storage_binding=b)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(dict(all_passed=True,native_case_count=len(cases),physical_steps=0,output=str(out))))
