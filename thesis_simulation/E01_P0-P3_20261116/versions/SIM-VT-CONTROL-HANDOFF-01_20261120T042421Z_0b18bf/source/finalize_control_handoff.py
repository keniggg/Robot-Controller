"""Summarize and link completed experiment files without launching any run."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def load(path):
    return json.loads(path.read_bytes())


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def save_json(path, value):
    with path.open('x', encoding='utf-8') as stream:
        stream.write(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def publish(root):
    def ref(relative):
        path = root / relative
        return {'path': str(relative), 'sha256': sha(path), 'bytes': path.stat().st_size}

    def verify(record):
        assert ref(record['path'])['sha256'] == record['sha256'], record['path']

    outcome = load(root / 'raw/hold/hold_result.json')
    preflight = load(root / 'raw/preflight/hold_preflight.json')
    motion = load(root / 'results/saved_hold_trace_independent_audit.json')
    native = load(root / 'results/native_fcl_independent_audit.json')
    policy = load(root / 'configs/control_handoff_policy.json')
    figures = load(root / 'audit/hold_figure_manifest.json')
    shots = load(root / 'screenshots/manifest.json')
    rows = [json.loads(line) for line in (root / 'raw/hold/trajectory.jsonl').read_text().splitlines()]
    first, end = rows[0], rows[-1]
    steps = outcome['new_mj_steps']
    assert preflight['status'] == 'CONTROL_HANDOFF_PREFLIGHT_PASS'
    assert motion['status'] == 'SEALED_TRACE_READBACK_PASS' and native['audit_status'] == 'PASS'
    assert shots['status'] == 'ACTUAL_SNAPSHOT_RENDER_PASS'
    assert outcome['one_research_hold_attempt'] and not outcome['execution_authority']
    assert outcome['next_planning_start_qualified'] and steps + 1 == len(rows)
    assert outcome['fcl_query_count'] == native['native_static_triangle_fcl_query_count']
    assert outcome['ctrl_values_changed'] == 0 and outcome['ctrl_write_calls'] == steps
    assert all(r['active_support'] and not r['guard_failure'] for r in rows)
    assert outcome['final_whole_robot_stationary']
    for label in ('preflight', 'hold'):
        assert load(root / f'raw/{label}/isolation_result.json')['passed']
    assert load(root / 'screenshots/isolation_result.json')['passed']

    statuses = {
        'CONTROL_STATE_INTERFACE': {'status': 'PASS', 'full_state_elements': 146,
            'reference_legal_channels': 8, 'source_clock_s': first['simulation_time_s'],
            'first_command_matches_source': True, 'ctrl_write_calls_in_hold': steps, 'ctrl_value_changes': 0,
            'evidence': 'raw/preflight/hold_preflight.json'},
        'BOUNDED_PHYSICS_RUN': {'status': 'PASS', 'trial_count': 1, 'new_steps': steps,
            'start_source_step': first['source_step'], 'end_source_step': end['source_step'],
            'end_simulation_time_s': end['simulation_time_s'], 'elapsed_simulation_s': outcome['elapsed_simulation_s'],
            'termination': outcome['termination_reason'], 'midpoint_500_reached': steps >= 500,
            'evidence': 'raw/hold/hold_result.json'},
        'WHOLE_ROBOT_STATIONARITY': {'status': 'PASS', 'samples': end['stationary_streak'],
            'window_s': end['stationary_window_s'], 'engineering_diagnostic': policy['stationarity'],
            'max_arm_speed_rad_s': max(r['arm_speed_rad_s'] for r in rows),
            'max_finger_speed_m_s': max(r['finger_speed_m_s'] for r in rows),
            'arm_window_drift_rad': end['arm_window_drift_rad'], 'finger_window_drift_m': end['finger_window_drift_m'],
            'max_arm_tracking_error_rad': max(r['arm_tracking_error_rad'] for r in rows),
            'max_finger_tracking_error_m': max(r['finger_tracking_error_m'] for r in rows),
            'evidence': 'results/saved_hold_trace_independent_audit.json'},
        'TARGET_SUPPORT': {'status': 'PASS', 'sample_boundaries_with_support': sum(r['active_support'] for r in rows),
            'support_force_up_n_range': [min(r['support_force_up_n'] for r in rows), max(r['support_force_up_n'] for r in rows)],
            'support_solver_penetration_m_max': max(r['support_penetration_m'] for r in rows),
            'center_displacement_m_max': max(r['position_displacement_m'] for r in rows),
            'evidence': 'raw/hold/trajectory.jsonl'},
        'COLLISION_AND_RUNTIME_GUARDS': {'status': 'PASS', 'fcl_discrete_queries': outcome['fcl_query_count'],
            'checked_mujoco_state_boundaries': len(rows), 'runtime_rejected_boundaries': 0,
            'continuous_collision_proof': False, 'evidence': 'results/native_fcl_independent_audit.json'},
        'NEXT_PLANNING_START': {'status': 'PASS', 'scope': 'readable input snapshot; no planning or execution authority',
            'snapshot': ref('raw/hold/end_snapshot.json'), 'first_new_independent_source_groups': 0},
    }
    save_json(root / 'results/acceptance.json', {'task_id': 'SIM-VT-CONTROL-HANDOFF-01',
        'status': 'FIXED_REFERENCE_HOLD_PASS', 'acceptance': statuses, 'formal_m0_m6': 'HOLD',
        't1_t6_started': False, 'c0_c4_started': False, 'hardware_connected': False, 'q1_frozen': True})

    fcl = []
    for check in outcome['native_checks']:
        check = check['record']
        fcl.append({'checkpoint': check['label'], 'source_step': check['source_step'],
            't_sim_s': check['simulation_time_s'], 'status': check['status'],
            'contacts': check['contact_count'], 'self_min_m': check['distance_robot_self_m'],
            'robot_world_min_m': check['distance_robot_world_m'],
            'self_nearest_pair': json.dumps(check['distance_robot_self_nearest_pair']),
            'robot_world_nearest_pair': json.dumps(check['distance_robot_world_nearest_pair']),
            'raw_result': str(Path(check['native_result']['path']).relative_to(root))})
    with (root / 'results/native_checkpoint_summary.csv').open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(fcl[0]))
        writer.writeheader()
        writer.writerows(fcl)

    for record in figures:
        for item in [*record['source'], *record['numeric_sources'], *record['outputs'],
                     *record['snapshots'], record['config'], record['generator']]:
            verify(item)
    for image in shots['images']:
        for field in ('output', 'snapshot', 'generator'):
            verify(image[field])
    save_json(root / 'figure_manifest.json', {'schema': 1, 'figures': figures, 'screenshots': shots['images'],
        'shooting_manifest': ref('screenshots/manifest.json')})

    fields = ('artifact_id','artifact','sha256','source','source_sha256','generator','generator_sha256','config',
              'config_sha256','run_id','source_group_id','hold_step_begin','hold_step_end','sim_time_begin_s',
              'sim_time_end_s','model_sha256')
    def line(uid, artifact, source, generator, config, begin, finish):
        return [uid, artifact['path'], artifact['sha256'], source['path'], source['sha256'], generator['path'],
                generator['sha256'], config['path'], config['sha256'], outcome['run_id'], outcome['source_group_id'],
                begin['step'], finish['step'], begin['time'], finish['time'], outcome['model_sha256']]

    cfg = ref('configs/control_handoff_policy.json')
    def point(row):
        return {'step': row['step'], 'time': row['simulation_time_s']}

    begin, finish = point(first), point(end)
    with (root / 'data_lineage.csv').open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerow(line('hold_trace', ref('raw/hold/trajectory.jsonl'), ref('evidence/settled_snapshot.json'),
            ref('source/worktree/simulation_validation/research_control_handoff.py'), cfg, begin, finish))
        for record in figures:
            for artifact in record['outputs'] + record['numeric_sources']:
                for source in record['source'] + record['snapshots']:
                    writer.writerow(line(record['figure_id'], artifact, source, record['generator'], cfg, begin, finish))
        for image in shots['images']:
            t = {'step': image['step'], 'time': image['simulation_time']}
            writer.writerow(line(image['figure_id'], image['output'], image['snapshot'], image['generator'], cfg, t, t))
        for record in fcl:
            t = {'step': record['source_step'] - first['source_step'], 'time': record['t_sim_s']}
            snap = ref('raw/hold/start_snapshot.json' if record['checkpoint'] == 'start' else 'raw/hold/end_snapshot.json')
            writer.writerow(line('discrete_fcl_' + record['checkpoint'], ref(record['raw_result']), snap,
                ref('source/native_control_handoff.cpp'), ref('configs/fcl_handoff.json'), t, t))

    save_json(root / 'manifest.json', {'schema': 1, 'task_id': 'SIM-VT-CONTROL-HANDOFF-01', 'version_id': root.name,
        'run_id': outcome['run_id'], 'continuation_of': outcome['continuation_of'], 'source_group_id': outcome['source_group_id'],
        'model': ref('models/frozen_scene/model.xml'), 'policy': cfg, 'run_count': 1, 'new_mj_steps': steps,
        'runtime_reference_writes': steps, 'changed_ctrl_values': 0, 'fcl_queries': outcome['fcl_query_count'],
        'dispatched_actions': 0, 'planner_invocations': 0, 'hardware_connected': False,
        'new_t1_t6_source_groups': 0, 'formal_m0_m6': 'HOLD', 'q1_frozen': True,
        'evidence': [ref(x) for x in ('audit/locked_inputs.json','audit/protected_history_verification.json',
            'raw/preflight/hold_preflight.json','raw/hold/start_snapshot.json','raw/hold/end_snapshot.json',
            'raw/hold/trajectory.jsonl','raw/hold/hold_result.json','results/acceptance.json',
            'results/saved_hold_trace_independent_audit.json','results/native_fcl_independent_audit.json',
            'figure_manifest.json','screenshots/manifest.json','data_lineage.csv',
            'reports/SIM-VT-CONTROL-HANDOFF-01_总报告.md','复现说明.md')],
        'windows_handoff': 'handoff/Windows_手动交接_' + root.name + '.zip'})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    publish(parser.parse_args().root.resolve())
