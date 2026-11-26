"""Apply the reviewed default-off observer to isolated simulation only."""
import copy,json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';draft=B/'staging_resume_r1449/arrival_wiring'
out=C/'arrival_capture_plan_r1470';previous=C/'source_manifest_r1444.json';new=C/'source_manifest_r1471.json'
assert not out.exists() and not new.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume']==reference(C/'resume_r1449/authorization.json')
m=json.loads(previous.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
assert reference(draft/'PREPARATION.json')['sha256']=='07c23d4cfefbd0de8f273469a3619bba6c71b29cb00b57f85a272c163f58321b'
prep=json.loads((draft/'PREPARATION.json').read_bytes());entries=prep['files']
assert len(entries)==6 and reference(prep['patch']['path'])==prep['patch']
component=C/'arrival_freeze_checks_r1469/results.json';cr=json.loads(component.read_bytes())
assert reference(component)['sha256']=='44ee8976ef7ee64982451213122c31030bace3932afdfee4ce8fd3b2a10f7c66'
assert cr['all_passed'] and cr['executed']==26 and cr['exact_collected_test_coverage']
for e in entries:
    assert Path(e['target']).parent==W/'simulation_validation'
    assert reference(e['proposal'])['sha256']==e['sha256']
    target=Path(e['target']);assert (reference(target)['sha256'] if target.exists() else None)==e['previous_sha256']
for name in ('arrival_input_capture.py','test_arrival_input_capture.py','test_arrival_freeze_observer.py'):
    tested=B/'arrival_freeze_component_r1468'/('tests/'+name if name.startswith('test_') else name)
    assert reference(draft/'proposal'/name)['sha256']==reference(tested)['sha256']
storage,binding=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
proposed=[]
for e in entries:
    target=Path(e['target']);p=out/'proposal'/target.name;p.write_bytes(Path(e['proposal']).read_bytes())
    if target.exists():(out/'before'/target.name).write_bytes(target.read_bytes())
    proposed.append(dict(target=str(target),previous_sha256=e['previous_sha256'],proposal=reference(p)))
write_new(out/'preparation_receipt.json',dict(schema=1,previous_manifest=reference(previous),selected_preparation=reference(draft/'PREPARATION.json'),
    selected_patch=prep['patch'],proposed_files=proposed,retained_component_checks=reference(component),
    only_new_factor='bounded exact arrival and reference-freeze evidence observation; original algorithm/physics/clocks/thresholds retained',
    default_enabled=False,maximum_complete_task_entries=1,automatic_retry=False,physical_steps_started=False))
for e in proposed:
    t=Path(e['target']);raw=Path(e['proposal']['path']).read_bytes()
    if e['previous_sha256'] is None:
        with t.open('xb') as f:f.write(raw)
    else:
        assert reference(t)['sha256']==e['previous_sha256'];t.write_bytes(raw)
from simulation_validation.arrival_capture_selection import record_for_current_runtime
record=out/'arrival_input_capture_record.json'
original=reference(W/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py')
write_new(record,record_for_current_runtime(binding,original))
source=copy.deepcopy(m)
for e in entries:source['canonical_source_sha256'][e['target']]=e['sha256']
extra=[record,B/'run_arrival_wiring_tests_r1472.py']
refs={str(p):reference(p)['sha256'] for p in extra}
source['canonical_source_sha256'].update(refs);source['retained_runtime_source_bindings'].update(refs)
source['arrival_input_capture_record']=reference(record);write_new(new,source)
changed=sorted(p for p,h in m['canonical_source_sha256'].items() if source['canonical_source_sha256'][p]!=h)
added=sorted(set(source['canonical_source_sha256'])-set(m['canonical_source_sha256']))
assert changed==[str(W/'simulation_validation/perception_process.py')]
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),user_resume=control['resume'],
    previous_manifest=reference(previous),source_manifest=reference(new),changed_sources=changed,added_sources=added,
    proposed_files=proposed,additional_declared_sources=refs,arrival_input_capture_record=reference(record),
    preparation=reference(out/'preparation_receipt.json'),dependency_audit=prep['dependency_audit'],
    only_new_factor='default-off read-only observation; selected only by bound manifest record',
    expected_fresh_integration_cases=31,retained_exact_byte_component_cases=26,retained_component_checks=reference(component),
    observer_max_durable_bytes=512*1024**2,observer_queue_put_join_wait_budget_sec=2.,whole_close_wall_bound_claimed=False,
    default_enabled=False,maximum_complete_task_entries=1,automatic_retry=False,automatic_tuning=False,
    hardware_connected=False,lift_tested=False,storage_binding=binding))
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items() if '/src/' in p)
write_new(out/'application_receipt.json',dict(complete=True,criteria=reference(out/'criteria.json'),source_manifest=reference(new),
    applied=[reference(e['target']) for e in entries],original_production_modified=False,physical_steps=0,integration_checks_executed=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(plan=str(out/'criteria.json'),source_manifest=str(new),changed=len(changed),added=len(added)),ensure_ascii=False))
