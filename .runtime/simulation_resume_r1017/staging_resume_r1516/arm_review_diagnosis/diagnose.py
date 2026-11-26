"""Read-only extraction for review1511's ARM nullable-field parser failure.

Reads sealed evidence only; writes stdout only. Does not import the runtime,
execute an algorithm replay, start services, perform physics, or alter evidence.
"""
import hashlib
import json
from pathlib import Path

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W / '.runtime/simulation_resume_r1017'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C / 'link_r1508/experiments/rgb_valid_caller_full_r1510/physics'
G = P / 'production_graph'


def ref(path):
    raw = path.read_bytes()
    return dict(path=str(path), sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw))


def read(path):
    return json.loads(path.read_bytes())


def line_ref(path, number, raw):
    return dict(path=str(path), line=number, line_sha256=hashlib.sha256(raw).hexdigest())


review_path = C / 'runtime_review_r1511/results.json'
review = read(review_path)
manifest_path = C / 'source_manifest_r1506.json'
manifest = read(manifest_path)
configuration_path = P / 'configuration_criteria.json'
configuration = read(configuration_path)
arm_paths = sorted((G / 'arm_write_barrier_candidate').glob('[0-9]*.json'))
arm = [(path, read(path)) for path in arm_paths]
suppressed = [(path, report, entry) for path, report in arm for entry in report['suppressed']]
required_steps = {entry['next_real_step'] + delta for _, _, entry in suppressed for delta in (-1, 0, 1)}

trajectory_path = P / 'round_00/trajectory.jsonl'
samples = {}
with trajectory_path.open('rb') as stream:
    for number, raw in enumerate(stream, 1):
        sample = json.loads(raw)
        step = sample['real_mj_step_calls']
        if step in required_steps:
            measurement = sample['measurement']
            samples[step] = dict(
                reference=line_ref(trajectory_path, number, raw),
                real_mj_step_calls=step,
                simulation_time_sec=sample.get('simulation_time_sec'),
                ctrl=measurement['ctrl'],
                commanded_velocity_key_present='commanded_velocity_rad_s' in measurement,
                commanded_velocity_rad_s=measurement['commanded_velocity_rad_s'],
                joint_qvel=measurement.get('joint_qvel'),
            )
        if required_steps and step > max(required_steps):
            break
assert set(samples) == required_steps

feedback_path = G / 'virtual_feedback.jsonl'
commits = []
with feedback_path.open('rb') as stream:
    for number, raw in enumerate(stream, 1):
        item = json.loads(raw)
        if item.get('event') == 'actual_actuator_write_committed':
            commits.append(dict(reference=line_ref(feedback_path, number, raw), record=item))

source_names = [
    'simulation_validation/a_physics_worker.py',
    'simulation_validation/production_sensor_graph.py',
    'simulation_validation/virtual_execution.py',
    'simulation_validation/arm_write_barrier_candidate.py',
    'simulation_validation/virtual_feedback.py',
    'simulation_validation/virtual_feedback_contract.cpp',
    'src/real-arm/alicia_d_driver/include/alicia_d_driver/sdk_position_codec.hpp',
]
source_bindings = []
for name in source_names:
    source_ref = ref(W / name)
    expected = manifest['canonical_source_sha256'][source_ref['path']]
    assert source_ref['sha256'] == expected, name
    source_bindings.append(dict(reference=source_ref, manifest_sha256=expected, matched=True))

suppressed_evidence = []
for path, report, entry in suppressed:
    step = entry['next_real_step']
    previous, current, following = (samples[step + delta] for delta in (-1, 0, 1))
    try:
        any(current['commanded_velocity_rad_s'])
    except TypeError as exc:
        reproduced = type(exc).__name__ + ': ' + str(exc)
    else:
        raise AssertionError('original exception not reproduced')
    retained = [item for item in commits if item['record'].get('stamp_ns') == entry['retained_write_stamp_ns']]
    assert len(retained) == 1, retained
    receipt = retained[0]['record']
    between = [item for item in commits if receipt['next_real_step'] < item['record']['next_real_step'] <= step]
    successors = [item for item in commits if item['record']['next_real_step'] > step]
    assert previous['ctrl'] == current['ctrl'] == following['ctrl'] == receipt['positions']
    assert receipt['sdk_position_words'] == report['retained_sdk_words']
    assert receipt['motion_intent'] is False and not between
    suppressed_evidence.append(dict(
        lifecycle_record=ref(path), suppressed_entry=entry,
        original_expression="any(measurement['commanded_velocity_rad_s'])",
        exception_reproduced=reproduced,
        previous=previous, current=current, following=following,
        exact_same_ctrl_across_adjacent_steps=True,
        retained_commit=retained[0], retained_commit_unique=True,
        retained_words_equal_lifecycle_words=True,
        retained_positions_equal_actual_ctrl=True,
        intervening_commits=between,
        next_actual_commit=successors[0] if successors else None,
        null_means_zero_command=False,
        zero_velocity_evidence='source-bound suppress_commit calls _stationary under execution.lock; it requires finite shape(8) exact zero velocity and identical target/decoded SDK words before appending this suppressed entry',
    ))

reviewer_path = B / 'review_rgb_valid_caller_full_r1511.py'
reviewer_lines = reviewer_path.read_text().splitlines()
output = dict(
    schema=1,
    kind='read_only_actual_arm_review_parser_diagnosis',
    original_review=ref(review_path),
    original_reviewer=ref(reviewer_path),
    original_reviewer_failure_line=next(i for i, line in enumerate(reviewer_lines, 1)
        if "any(measurement['commanded_velocity_rad_s'])" in line),
    original_arm_result=review['arm_write_barrier'],
    original_failed_checks=[name for name, passed in review['checks'].items() if not passed],
    source_manifest=ref(manifest_path),
    source_bindings=source_bindings,
    actual_configuration=ref(configuration_path),
    mode={name: configuration[name] for name in ('trajectory_component', 'main_motion_speed_component',
        'motion_stage', 'production_graph_config', 'virtual_execution', 'frozen_source_manifest', 'source')},
    trajectory_reference_from_sealed_review=review['trajectory'],
    trajectory_full_hash_recomputed_here=False,
    feedback_trace=ref(feedback_path),
    lifecycle_records=[dict(reference=ref(path), passed=item['passed'], lifecycle_cleared=item['lifecycle_cleared'],
        suppressed_count=len(item['suppressed'])) for path, item in arm],
    suppressed_evidence=suppressed_evidence,
    conclusion='ARM parser assumes a component-only telemetry vector is iterable in production graph mode; actual suppressed commit is present and source-bound stationary checks executed. A separate read-only review correction is required; the original result remains failed.',
    proposed_minimal_correction='Explicitly branch by source-bound execution mode. Preserve all existing lifecycle/action/step/count/deadline/native checks. For the graph-only nullable telemetry case, require contiguous finite 8-axis exact ctrl, unique retained SDK receipt matching stamp/positions/7words with motion_intent false and no intermediate commit, and the unchanged source-bound suppress_commit/_stationary zero-velocity checks. Missing key, malformed vectors, null component mode, source mismatch and nonzero velocities remain rejecting. Never coerce null to [].',
    original_records_modified=False,
    physical_steps_executed=0,
    runtime_or_algorithm_replayed=False,
    diagnostic_dataset_reclassified=False,
    corrected_acceptance_claimed=False,
)
print(json.dumps(output, ensure_ascii=False, indent=2, sort_keys=True))
