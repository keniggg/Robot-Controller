"""Apply only the finite, reviewed simulation evidence-storage candidate."""
import copy,json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';draft=B/'staging_resume_r1422/performance_codec'
out=C/'sensor_codec_plan_r1443';previous=C/'source_manifest_r1424.json';new=C/'source_manifest_r1444.json'
assert not out.exists() and not new.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume']==reference(C/'resume_r1422/authorization.json')
m=json.loads(previous.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
prep=json.loads((draft/'PREPARATION.json').read_bytes());all_entries=prep['files'];entries=[e for e in all_entries if e.get('changed',True)]
assert len(entries)==3 and reference(draft/'codec_level1.patch')['sha256']==prep['patch_sha256']
for e in entries:
    assert Path(e['target']).parent==W/'simulation_validation'
    assert reference(e['proposal'])['sha256']==e['sha256']
    target=Path(e['target']);assert (reference(target)['sha256'] if target.exists() else None)==e['previous_sha256']
storage,binding=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
proposed=[]
for e in entries:
    target=Path(e['target']);p=out/'proposal'/target.name;p.write_bytes(Path(e['proposal']).read_bytes())
    if target.exists():(out/'before'/target.name).write_bytes(target.read_bytes())
    proposed.append(dict(target=str(target),previous_sha256=e['previous_sha256'],proposal=reference(p)))
write_new(out/'preparation_receipt.json',dict(schema=1,previous_manifest=reference(previous),selected_preparation=reference(draft/'PREPARATION.json'),
    selected_patch=reference(draft/'codec_level1.patch'),previous_failed_benchmark=reference(C/'sensor_storage_benchmark_r1426/results.json'),proposed_files=proposed,
    only_new_factor='NPZ compression level1 vs original default; array bytes, source metadata, original readbacks and physical checks unchanged',
    default_enabled=False,maximum_complete_task_entries=1,automatic_retry=False,physical_steps_started=False))
for e in proposed:
    t=Path(e['target']);raw=Path(e['proposal']['path']).read_bytes()
    if e['previous_sha256'] is None:
        with t.open('xb') as f:f.write(raw)
    else:
        assert reference(t)['sha256']==e['previous_sha256'];t.write_bytes(raw)
from simulation_validation.sensor_stream_codec_policy import record_for_current_runtime
record=out/'stream_codec_record.json';write_new(record,record_for_current_runtime(binding))
source=copy.deepcopy(m);source.pop('sensor_stream_storage_record')
for e in entries:source['canonical_source_sha256'][e['target']]=e['sha256']
extra=[record,B/'run_sensor_codec_tests_r1445.py',B/'run_sensor_codec_bench_r1446.py']
refs={str(p):reference(p)['sha256'] for p in extra}
source['canonical_source_sha256'].update(refs);source['retained_runtime_source_bindings'].update(refs)
source['sensor_stream_codec_record']=reference(record)
write_new(new,source)
changed=sorted(p for p,h in m['canonical_source_sha256'].items() if source['canonical_source_sha256'][p]!=h)
added=sorted(set(source['canonical_source_sha256'])-set(m['canonical_source_sha256']))
assert set(changed)=={str(W/'simulation_validation'/n) for n in ['sensor_stream.py']}
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),user_resume=control['resume'],
    previous_manifest=reference(previous),source_manifest=reference(new),changed_sources=changed,added_sources=added,
    proposed_files=proposed,additional_declared_sources=refs,stream_codec_record=reference(record),
    preparation=reference(out/'preparation_receipt.json'),only_new_factor='lossless NPZ level1; original reader/allowlists/physics/control/time unchanged',
    expected_new_policy_cases=42,default_enabled=False,maximum_complete_task_entries=1,automatic_retry=False,automatic_tuning=False,
    frozen_benchmark_frames=[0,449,450,451,1000,1500,2500,3077],total_wall_median_ratio_max=.90,npz_bytes_median_ratio_max=1.50,
    full_task_requires_checks_and_benchmark_passed=True,hardware_connected=False,lift_tested=False,storage_binding=binding))
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items() if '/src/' in p)
write_new(out/'application_receipt.json',dict(complete=True,criteria=reference(out/'criteria.json'),source_manifest=reference(new),
    applied=[reference(e['target']) for e in entries],original_production_modified=False,physical_steps=0,tests_executed=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(plan=str(out/'criteria.json'),source_manifest=str(new),changed=len(changed),added=len(added)),ensure_ascii=False))
