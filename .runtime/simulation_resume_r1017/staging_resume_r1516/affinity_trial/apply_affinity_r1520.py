"""Apply one reviewed simulation scheduling policy after the caller trial closes."""
import copy
import json
from pathlib import Path
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W / '.runtime/simulation_resume_r1017'
STAGE = B / 'staging_resume_r1516/affinity_trial'
PROPOSAL = B / 'staging_resume_r1449/affinity_proposal'
FOLLOWUP = B / 'staging_resume_r1499/affinity_followup'
OUT = C / 'affinity_plan_r1520'
BEFORE = C / 'source_manifest_r1506.json'
AFTER = C / 'source_manifest_r1521.json'
AFFINITY = W / 'simulation_validation/process_affinity.py'
BUDGET = list(range(4, 12))
assert not OUT.exists() and not AFTER.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
selected = json.loads((STAGE / 'ROOT_SELECTION.json').read_bytes())
assert selected['preparation'] == reference(STAGE / 'PREPARATION.json')
checked_path(selected['review'])
baseline = json.loads(checked_path(selected['baseline_full_review']).read_bytes())
assert baseline['source_manifest'] == reference(BEFORE)
assert baseline['simulation_phase_success'] and baseline['original30_checks_passed'] and baseline['cleanup_complete']
assert baseline['closure_completed'] and baseline['physical_steps'] > 0 and baseline['lift_tested'] is False
units = {name: unit_info(name) for name in (BROKER, DISPATCH,
    'simulation-rgb-valid-caller-full-r1510.service', 'simulation-render-data-r1509.service',
    'simulation-rgb-valid-caller-load-r1512.service')}
assert all(v.get('ActiveState') not in ('active', 'activating', 'deactivating') for v in units.values())
source = json.loads(BEFORE.read_bytes())
assert all(reference(p)['sha256'] == h for p, h in source['canonical_source_sha256'].items())
prepared = json.loads((STAGE / 'PREPARATION.json').read_bytes())
entries = prepared['proposal_files']
assert entries == json.loads((PROPOSAL / 'PREPARATION.json').read_bytes())['source_files']
assert len(entries) == 2 and {Path(e['target']).name for e in entries} == {
    'process_affinity.py', 'test_process_affinity_policy.py'}
for e in entries:
    assert Path(e['target']).parent == W / 'simulation_validation'
    assert reference(e['proposal'])['sha256'] == e['sha256']
    assert (reference(e['target'])['sha256'] if Path(e['target']).exists() else None) == e['previous_sha256']
runner = checked_path(prepared['runner'])
assert runner == FOLLOWUP / 'run_affinity_contracts.py'
assert reference(AFFINITY)['sha256'] == '674354f7291b55220446165e852e152509d8f31a4b065c8fbf02d646825ebfe5'
# Verify actual historical imports, not every file merely listed in a broad manifest.
retained = {}
for name, count in [('production_loader_checks_r1404', 246), ('sensor_codec_checks_r1445', 200),
                    ('perception_candidate_wiring_checks_r1503', 61)]:
    root = C / name
    report = json.loads((root / 'results.json').read_bytes())
    assert report['all_passed'] and report['exact_collected_test_coverage']
    assert report.get('total_cases', report.get('executed')) == count
    audits = sorted(root.rglob('imports.*.json'))
    assert audits
    imported = {}
    for audit in audits:
        value = json.loads(audit.read_bytes())
        assert value.get('complete') is True and not value.get('violations')
        for row in value['sources']:
            assert row['sha256'] == row['expected_sha256'] == reference(row['path'])['sha256']
            imported[row['path']] = row['sha256']
    assert str(AFFINITY) not in imported
    retained[name] = dict(results=reference(root / 'results.json'), cases=count,
        execution_source=report['source_manifest'], imported_source_count=len(imported),
        import_audits=[reference(p) for p in audits], actual_sources=imported,
        affinity_imported=False, reexecuted=False)
old_q = C / 'production_candidate_requalification_r1400/qualification/qualification.json'
qualification = json.loads(old_q.read_bytes())
assert len(qualification['binding']['sources']) == 47
assert qualification['binding']['sources'][str(AFFINITY)] == reference(AFFINITY)['sha256']
assert all(reference(p)['sha256'] == h for p, h in qualification['binding']['sources'].items())
storage, binding = _storage(OUT, 'ssd')
OUT.mkdir()
(OUT / 'before').mkdir()
(OUT / 'proposal').mkdir()
proposals = []
for e in entries:
    target = Path(e['target'])
    saved = OUT / 'proposal' / target.name
    saved.write_bytes(Path(e['proposal']).read_bytes())
    if target.exists():
        (OUT / 'before' / target.name).write_bytes(target.read_bytes())
    proposals.append(dict(target=str(target), previous_sha256=e['previous_sha256'], proposal=reference(saved)))
write_new(OUT / 'preparation_receipt.json', dict(schema=1, preparation=selected['preparation'],
    review=selected['review'], baseline_full_review=selected['baseline_full_review'],
    previous_manifest=reference(BEFORE), proposal_files=proposals, owned_units=units,
    physics_started=False, tests_executed=False, helper=reference(__file__)))
write_new(OUT / 'retained_dependency_audit.json', dict(schema=1, retained=retained,
    previous_qualification=reference(old_q), previous_qualification_source_count=47,
    changed_qualified_source=str(AFFINITY), new_seven_case_qualification_required=True))
for e in proposals:
    target = Path(e['target'])
    raw = checked_path(e['proposal']).read_bytes()
    if e['previous_sha256'] is None:
        with target.open('xb') as stream:
            stream.write(raw)
    else:
        assert reference(target)['sha256'] == e['previous_sha256']
        target.write_bytes(raw)
from simulation_validation.process_affinity import record_for_current_runtime
record = OUT / 'process_affinity_record.json'
write_new(record, record_for_current_runtime(BUDGET))
active = copy.deepcopy(source)
for e in entries:
    active['canonical_source_sha256'][e['target']] = e['sha256']
    if e['target'] in active['retained_runtime_source_bindings']:
        active['retained_runtime_source_bindings'][e['target']] = e['sha256']
extra = {str(p): reference(p)['sha256'] for p in (record, runner)}
active['canonical_source_sha256'].update(extra)
active['retained_runtime_source_bindings'].update(extra)
active['process_affinity_record'] = reference(record)
write_new(AFTER, active)
changed = sorted(p for p, h in source['canonical_source_sha256'].items() if active['canonical_source_sha256'][p] != h)
added = sorted(set(active['canonical_source_sha256']) - set(source['canonical_source_sha256']))
assert changed == [str(AFFINITY)]
for key in ('production_candidate_record', 'perception_candidate_record', 'arrival_input_capture_record', 'sensor_stream_codec_record'):
    assert active[key] == source[key]
expected_binding = copy.deepcopy(qualification['binding'])
expected_binding['sources'][str(AFFINITY)] = reference(AFFINITY)['sha256']
write_new(OUT / 'criteria.json', dict(schema=1, created_utc_ns=time.time_ns(), user_resume=control['resume'],
    previous_manifest=reference(BEFORE), source_manifest=reference(AFTER), baseline_full_review=selected['baseline_full_review'],
    preparation=reference(OUT / 'preparation_receipt.json'), proposed_files=proposals,
    changed_sources=changed, added_sources=added, additional_declared_sources=extra,
    process_affinity_record=reference(record), cpu_budget=BUDGET, runner=reference(runner),
    retained_dependency_audit=reference(OUT / 'retained_dependency_audit.json'),
    expected_new_qualification_binding=expected_binding, fresh_affinity_cases_expected=50,
    fresh_qualification_cases_expected=7, old_qualification_retained_as_history_only=True,
    only_new_factor='bounded role scheduling policy: 2/4/2 with all-current-thread binding',
    physics_sensor_cpus=[4,5], graph_perception_cpus=[6,7,8,9], prediction_cpus=[10,11],
    unchanged_parallel_direction_cpus=[[6],[7],[8],[9],[10],[11]],
    default_enabled=False, maximum_full_task_entries=1, automatic_retry=False,
    physical_model_speed_clock_thresholds_unchanged=True, hardware_connected=False, lift_tested=False,
    qualification_role_policy_execution_claimed=False, real_time_performance_accepted=False,
    storage_binding=binding))
assert all(reference(p)['sha256'] == h for p,h in active['canonical_source_sha256'].items())
write_new(OUT / 'application_receipt.json', dict(complete=True, criteria=reference(OUT / 'criteria.json'),
    source_manifest=reference(AFTER), applied=[reference(e['target']) for e in entries],
    production_modified=False, tests_executed=False, physical_task_started=False))
storage.validate(OUT, expected=binding)
print(json.dumps(dict(plan=reference(OUT / 'criteria.json'), source=reference(AFTER), changed=changed), ensure_ascii=False))
