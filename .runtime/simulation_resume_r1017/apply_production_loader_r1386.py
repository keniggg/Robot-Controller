"""Apply only the reviewed simulation loader wiring, never production src."""
import copy
import json
from pathlib import Path
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W/'.runtime/simulation_resume_r1017'
proposal = B/'staging_prod_chain_r1384/loader_proposal'
out = C/'production_loader_plan_r1386'
previous_path = C/'source_manifest_r1341.json'
next_path = C/'source_manifest_r1387.json'
assert not out.exists() and not next_path.exists()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
previous = json.loads(previous_path.read_bytes())
for p,h in previous['canonical_source_sha256'].items():
    assert reference(p)['sha256']==h,p
preparation = json.loads((proposal/'RUNTIME_PREPARATION.json').read_bytes())
assert reference(proposal/'runtime_loader.patch')['sha256']==preparation['patch_sha256']
assert reference(proposal/'record_template.json')['sha256']==preparation['record_template_sha256']
entries = preparation['runtime_files']+[preparation['test_file']]
assert {Path(e['target']).name for e in entries} == {
    'production_sensor_graph.py','a_twin_evaluator.py','production_candidate_loader.py','test_production_candidate_loader.py'}
for e in entries:
    assert reference(e['proposal'])['sha256']==e['sha256']
    target=Path(e['target'])
    assert target.parent == W/'simulation_validation'
    assert (reference(target)['sha256'] if target.exists() else None)==e['previous_sha256']
storage,binding=_storage(out,'ssd')
out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
(out/'record_template.json').write_bytes((proposal/'record_template.json').read_bytes())
record_path=out/'production_candidate_record.json'
record_path.write_bytes((proposal/'record_template.json').read_bytes())
record_ref=reference(record_path)
record=json.loads(record_path.read_bytes())
for ref in record['modules'].values(): checked_path(ref)
checked_path(record['patch']);checked_path(record['targeted_checks'])
proposed=[]
for e in entries:
    target=Path(e['target'])
    if target.exists():
        old=out/'before'/target.name
        old.write_bytes(target.read_bytes())
        assert reference(old)['sha256']==e['previous_sha256']
    p=out/'proposal'/target.name
    p.write_bytes(Path(e['proposal']).read_bytes())
    assert reference(p)['sha256']==e['sha256']
    proposed.append(dict(target=str(target),previous_sha256=e['previous_sha256'],proposal=reference(p)))
manifest=copy.deepcopy(previous)
for e in entries:manifest['canonical_source_sha256'][e['target']]=e['sha256']
candidate_root=Path(record['candidate_root'])
extra=[*sorted(candidate_root.rglob('*.py')),record_path,
       B/'production_loader_real_probe_r1388.py',B/'run_production_loader_tests_r1388.py']
extra_refs={str(p):reference(p)['sha256'] for p in extra}
manifest['canonical_source_sha256'].update(extra_refs)
manifest['retained_runtime_source_bindings'].update(extra_refs)
manifest['production_candidate_record']=record_ref
write_new(next_path,manifest)
changed=sorted(p for p,h in previous['canonical_source_sha256'].items()
               if manifest['canonical_source_sha256'][p]!=h)
added=sorted(set(manifest['canonical_source_sha256'])-set(previous['canonical_source_sha256']))
assert set(changed)=={str(W/'simulation_validation'/n) for n in ('production_sensor_graph.py','a_twin_evaluator.py')}
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
    user_resume=reference(C/'resume_r1384/authorization.json'),
    previous_manifest=reference(previous_path),source_manifest=reference(next_path),
    changed_sources=changed,added_sources=added,proposed_files=proposed,
    additional_declared_sources=extra_refs,production_candidate_record=record_ref,
    production_candidate_preparation=reference(candidate_root/'PREPARATION.json'),
    production_candidate_checks=reference(C/'production_candidate_checks_r1383/results.json'),
    mapped_handler_checks=[reference(C/n/'results.json') for n in ('mapped_handler_checks_r1385','mapped_handler_checks_r1385b')],
    staged_runtime_preparation=reference(proposal/'RUNTIME_PREPARATION.json'),
    staged_runtime_patch=reference(proposal/'runtime_loader.patch'),
    default_enabled=False,only_new_factor='ordinary production-candidate modules instead of isolated contact-baseline AST derivative',
    old_contact_geometry_baseline_candidate_must_be_disabled=True,
    maximum_complete_task_entries=1,automatic_retry=False,automatic_tuning=False,
    fresh_qualification_physical_cases=4,fresh_qualification_protocol_cases=3,
    original_production_files_read_only=True,physical_model_unchanged=True,
    speed_parameters_unchanged=True,all_original_thresholds_unchanged=True,
    world_truth_to_algorithm=False,hardware_connected=False,lift_tested=False,storage_binding=binding))
applied=[]
for e in proposed:
    target=Path(e['target']);raw=checked_path(e['proposal']).read_bytes()
    if e['previous_sha256'] is None:
        with target.open('xb') as stream:stream.write(raw)
    else:
        assert reference(target)['sha256']==e['previous_sha256']
        target.write_bytes(raw)
    assert reference(target)['sha256']==e['proposal']['sha256']
    applied.append(reference(target))
assert all(reference(p)['sha256']==h for p,h in manifest['canonical_source_sha256'].items())
assert all(reference(p)['sha256']==h for p,h in previous['canonical_source_sha256'].items()
           if '/src/' in p and not '/simulation_validation/' in p)
write_new(out/'application_receipt.json',dict(schema=1,complete=True,
    source_manifest=reference(next_path),criteria=reference(out/'criteria.json'),
    applied_simulation_sources=applied,formal_production_modified=False,tests_executed=False,
    physical_steps=0,hardware_connected=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(output=str(out),source_manifest=str(next_path),changed=len(changed),added=len(added),
    production_source_modified=False),ensure_ascii=False))
