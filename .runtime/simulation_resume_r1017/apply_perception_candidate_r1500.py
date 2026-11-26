"""Apply a reviewed, default-off caller selector only to isolated simulation."""
import copy
import json
from pathlib import Path
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W / '.runtime/simulation_resume_r1017'
draft = B / 'staging_resume_r1499/perception_candidate_wiring'
out = C / 'perception_candidate_plan_r1500'
previous = C / 'source_manifest_r1471.json'
new = C / 'source_manifest_r1506.json'
assert not out.exists() and not new.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
source = json.loads(previous.read_bytes())
assert all(reference(p)['sha256'] == h for p, h in source['canonical_source_sha256'].items())
selected = json.loads((draft / 'ROOT_SELECTED_FILES.json').read_bytes())
checked_path(selected['preparation'])
checked_path(selected['review'])
entries = selected['files']
assert len(entries) == 3
assert {Path(e['target']).name for e in entries} == {
    'perception_process.py', 'perception_candidate_selection.py', 'test_perception_candidate_selection.py'}
for e in entries:
    target = Path(e['target'])
    assert target.parent == W / 'simulation_validation'
    checked_path(e['proposal'])
    assert (reference(target)['sha256'] if target.exists() else None) == e['previous_sha256']
runner = checked_path(selected['runner'])
candidate = B / 'staging_resume_r1449/rgb_valid_caller_candidate/scripts/unknown_tabletop_perception.py'
assert reference(candidate)['sha256'] == 'e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858'
tests_ref = reference(C / 'rgb_valid_caller_checks_r1497/results.json')
assert tests_ref == json.loads((C / 'checkpoint_r1498/PROGRESS.json').read_bytes())['references']['caller_candidate_checks']
tests = json.loads(checked_path(tests_ref).read_bytes())
assert tests['all_passed'] and tests['exact_collected_test_coverage'] and tests['collected'] == tests['executed'] == 118
storage, binding = _storage(out, 'ssd')
out.mkdir()
(out / 'before').mkdir()
(out / 'proposal').mkdir()
proposed = []
for e in entries:
    target = Path(e['target'])
    saved = out / 'proposal' / target.name
    saved.write_bytes(checked_path(e['proposal']).read_bytes())
    if target.exists():
        (out / 'before' / target.name).write_bytes(target.read_bytes())
    proposed.append(dict(target=str(target), previous_sha256=e['previous_sha256'], proposal=reference(saved)))
write_new(out / 'preparation_receipt.json', dict(
    schema=1, previous_manifest=reference(previous), selected_preparation=selected['preparation'],
    independent_review=selected['review'], proposed_files=proposed, retained_caller_checks=tests_ref,
    candidate_source=reference(candidate), default_enabled=False, physical_steps_started=False))
for e in proposed:
    target = Path(e['target'])
    raw = checked_path(e['proposal']).read_bytes()
    if e['previous_sha256'] is None:
        with target.open('xb') as f:
            f.write(raw)
    else:
        assert reference(target)['sha256'] == e['previous_sha256']
        target.write_bytes(raw)
from simulation_validation.perception_candidate_selection import record_for_current_runtime
from simulation_validation.arrival_capture_selection import record_for_current_runtime as arrival_record
candidate_record = out / 'perception_candidate_record.json'
record = record_for_current_runtime(binding)
assert record['candidate_source'] == reference(candidate)
write_new(candidate_record, record)
observer_record = out / 'arrival_input_capture_record.json'
write_new(observer_record, arrival_record(binding, record['candidate_source']))
old_codec_ref = source['sensor_stream_codec_record']
old_codec = json.loads(checked_path(old_codec_ref).read_bytes())
binding_delta = {k: [old_codec['storage_binding'].get(k), binding.get(k)]
    for k in set(old_codec['storage_binding']) | set(binding)
    if old_codec['storage_binding'].get(k) != binding.get(k)}
assert old_codec['storage_binding']['filesystem_uuid'] == binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert set(binding_delta) <= {'mount_id', 'device'}, binding_delta
codec = copy.deepcopy(old_codec)
codec['storage_binding'] = dict(binding)
codec_record = out / 'stream_codec_record.json'
write_new(codec_record, codec)
rebind_record = out / 'codec_storage_rebind.json'
write_new(rebind_record, dict(schema=1, previous_record=old_codec_ref, current_record=reference(codec_record),
    storage_binding_changes=binding_delta, same_physical_storage_uuid=True,
    codec_source_parameters_and_numerical_stack_unchanged=True,
    historical_codec_checks_reexecuted=False, reason='same SSD remounted after explicit pause; bind current mount identity'))
current = copy.deepcopy(source)
for e in proposed:
    p = e['target']
    h = reference(p)['sha256']
    current['canonical_source_sha256'][p] = h
    if p in current['retained_runtime_source_bindings']:
        current['retained_runtime_source_bindings'][p] = h
extra = {str(p): reference(p)['sha256'] for p in (candidate, runner, candidate_record, observer_record, codec_record, rebind_record)}
def bind_refs(value):
    if isinstance(value, dict):
        if set(value) == {'path', 'sha256'}:
            checked_path(value)
            extra[value['path']] = value['sha256']
        else:
            for v in value.values():
                bind_refs(v)
    elif isinstance(value, list):
        for v in value:
            bind_refs(v)
bind_refs(record)
for p, h in record.get('source_files', {}).items():
    assert reference(p)['sha256'] == h
    extra[p] = h
for p, h in extra.items():
    assert p not in current['canonical_source_sha256'] or current['canonical_source_sha256'][p] == h
    was_known = p in current['canonical_source_sha256']
    current['canonical_source_sha256'][p] = h
    if not was_known or p in current['retained_runtime_source_bindings']:
        current['retained_runtime_source_bindings'][p] = h
current['perception_candidate_record'] = reference(candidate_record)
current['arrival_input_capture_record'] = reference(observer_record)
current['sensor_stream_codec_record'] = reference(codec_record)
write_new(new, current)
changed = sorted(p for p, h in source['canonical_source_sha256'].items() if current['canonical_source_sha256'][p] != h)
added = sorted(set(current['canonical_source_sha256']) - set(source['canonical_source_sha256']))
assert changed == [str(W / 'simulation_validation/perception_process.py')]
for name in ('arrival_input_capture.py', 'arrival_capture_selection.py'):
    p = str(W / 'simulation_validation' / name)
    assert current['canonical_source_sha256'][p] == source['canonical_source_sha256'][p]
# Proposal files have their own custody records; extras list only non-proposal sources.
proposal_targets = {e['target'] for e in proposed}
additional = {p: current['canonical_source_sha256'][p] for p in added if p not in proposal_targets}
write_new(out / 'criteria.json', dict(
    schema=1, created_utc_ns=time.time_ns(), user_resume=control['resume'], previous_manifest=reference(previous),
    source_manifest=reference(new), changed_sources=changed, added_sources=added,
    proposed_files=proposed, additional_declared_sources=additional,
    preparation=reference(out / 'preparation_receipt.json'), perception_candidate_record=reference(candidate_record),
    arrival_input_capture_record=reference(observer_record), retained_caller_checks=tests_ref,
    sensor_stream_codec_record=reference(codec_record), codec_storage_rebind=reference(rebind_record),
    retained_caller_checks_reexecuted=False, original_caller=reference(W / 'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'),
    candidate_source=reference(candidate), runner=reference(runner),
    only_new_factor='fixed two-line None RGB validity normalization in the actual isolated perception caller',
    observer_implementation_and_limits_unchanged=True, observer_binding_tracks_actual_selected_source=True,
    original_geometry_ownership_clock_and_deadline_checks_retained=True,
    default_enabled=False, maximum_complete_task_entries=1, automatic_retry=False, automatic_tuning=False,
    hardware_connected=False, lift_tested=False, production_unchanged=True, storage_binding=binding))
assert all(reference(p)['sha256'] == h for p, h in current['canonical_source_sha256'].items())
assert all(reference(p)['sha256'] == h for p, h in source['canonical_source_sha256'].items() if '/src/' in p)
write_new(out / 'application_receipt.json', dict(
    complete=True, criteria=reference(out / 'criteria.json'), source_manifest=reference(new),
    applied=[reference(e['target']) for e in entries], original_production_modified=False,
    physical_steps=0, integration_checks_executed=False))
storage.validate(out, expected=binding)
print(json.dumps(dict(plan=reference(out / 'criteria.json'), source_manifest=reference(new),
    changed=changed, added_count=len(added)), ensure_ascii=False))
