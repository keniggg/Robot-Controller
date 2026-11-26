"""Independently verify sealed trajectory and quality evidence with Python standard library."""
import argparse
import ast
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from functools import lru_cache
from pathlib import Path
from statistics import median


SCENARIOS = ('N1', 'N2', 'N3')
BRANCHES = ('native', 'assumed_detector_delivery_gap')
METHODS = ('V1', 'V2')
GATES = {'Q0': 'q0_state', 'Q-age': 'q_age_state', 'Q1': 'q1_state'}
WALL_STAMPS = ('capture_started_ns', 'capture_complete_ns', 'enqueue_ns',
               'inference_started_ns', 'inference_complete_ns', 'published_ns',
               'received_ns', 'used_ns', 'processing_completed_ns')


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def table(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


@lru_cache(maxsize=2048)
def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def ref(root, path, expected):
    item = Path(path)
    require(not item.is_absolute(), f'Expected a relocatable artifact reference: {path}')
    resolved = (root / item).resolve(strict=True)
    require(root in resolved.parents and sha(resolved) == expected, f'Artifact hash mismatch: {path}')
    return resolved


def object_ref(root, entry):
    return ref(root, entry['path'], entry['sha256'])


def claim(entry, actual):
    return entry is not None and entry.get('sha256') == sha(actual)


def yes(value):
    return value is True or value in ('True', 'true', '1')


@lru_cache(maxsize=128)
def mask(path):
    data = path.read_bytes()
    require(data[:6] == b'\x93NUMPY' and data[6] in (1, 2, 3), f'Mask is not NPY: {path}')
    count = 2 if data[6] == 1 else 4
    start = 8 + count + int.from_bytes(data[8:8 + count], 'little')
    header = ast.literal_eval(data[8 + count:start].decode('utf-8' if data[6] == 3 else 'latin-1'))
    require(header['descr'] in ('|b1', '|u1') and not header['fortran_order'], f'Unexpected mask type: {path}')
    pixels = data[start:]
    require(len(header['shape']) == 2 and len(pixels) == math.prod(header['shape']), f'Mask layout mismatch: {path}')
    # Bitwise integer operations provide an independent, portable calculation of overlap.
    if header['descr'] == '|u1':
        pixels = pixels.translate(bytes([0] + [1] * 255))
    return header['shape'], int.from_bytes(pixels, 'little')


def overlap(prediction, truth):
    pred_shape, pred = mask(prediction)
    truth_shape, visible = mask(truth)
    require(pred_shape == truth_shape, 'Prediction and truth raster shapes differ')
    union = pred | visible
    if not union:
        return None
    count = int.bit_count if hasattr(int, 'bit_count') else lambda x: bin(x).count('1')
    return count(pred & visible) / count(union)


def audits_for_run(root, scenario, preregistered):
    plan_dir, run_dir = root/'plans'/scenario, root/'runs'/scenario
    plan_path, admission_path = plan_dir/'reference_trajectory.json', plan_dir/'native_admission.json'
    config_path = root/'configs'/f'{scenario}.json'
    config = read(config_path) if config_path.is_file() else None
    admitted = False
    plan = None
    ref_steps = None
    if plan_path.is_file():
        plan = read(plan_path)
        ref_steps = len(plan['samples']) - 1
        require(plan['steps'] == ref_steps and plan['dt_s'] == 0.002, f'{scenario}: reference contract')
    if admission_path.is_file():
        admission = read(admission_path)
        admitted = admission['status'] == 'PASS'
        if admitted:
            require(plan is not None and admission['reference_sha256'] == sha(plan_path)
                    and admission['checked_reference_count'] == ref_steps + 1,
                    f'{scenario}: reference is not bound to admission')
    base = {'native_admission': admitted, 'planned_steps': ref_steps, 'actual_steps': 0,
            'control_writes': 0, 'formal_exposures': 0, 'completed_exposures': 0,
            'robot_carton_contact_boundaries': 0, 'assumed_gap_steps': None,
            'new_initialization_source': False}
    if config and config.get('delivery_gap'):
        gap = config['delivery_gap']
        begin, end = gap['start_source_step'], gap['end_source_step_exclusive']
        require(isinstance(begin, int) and isinstance(end, int) and end - begin == 500,
                f'{scenario}: expected one frozen second at 2 ms')
        if plan:
            require(plan['source_step'] < begin <= end <= plan['source_step'] + ref_steps,
                    f'{scenario}: delivery gap lies outside initialized trajectory')
        base['assumed_gap_steps'] = [begin, end]
    result_path = run_dir/'observation_result.json'
    if not result_path.is_file():
        base['status'] = 'BLOCKED_NATIVE' if preregistered.get('status') == 'BLOCKED_NATIVE' else 'NO_WORKER_RESULT'
        if 'reason' in preregistered:
            base['reason'] = preregistered['reason']
        require(not (run_dir/'trajectory.jsonl').is_file(),
                f'{scenario}: orphan integrated trace requires explicit run reconciliation')
        return base, {}
    result = read(result_path)
    if preregistered:
        require(preregistered['status'] == 'ADMITTED' and preregistered['run_id'] == result['run_id'],
                f'{scenario}: worker is outside frozen protocol')
        require(preregistered['expected_steps'] == ref_steps and claim(preregistered['policy'],config_path),
                f'{scenario}: trial binding differs from frozen protocol')
        require(preregistered['physical_source_group_id'] == result['source_group_id'],
                f'{scenario}: physical parent provenance differs')
        require(preregistered['source_snapshot_sha256'] == result['source_snapshot']['sha256'],
                f'{scenario}: worker restored a different parent snapshot')
    steps, writes = result['real_mj_step_calls'], result['ctrl_write_calls']
    require(admitted and ref_steps is not None, f'{scenario}: worker has no admitted reference')
    require(0 <= steps <= writes <= ref_steps and result['new_mj_steps'] == steps,
            f'{scenario}: invalid engine counts')
    require(result['hardware_connected'] is False and result['independent_source_group'] is False,
            f'{scenario}: worker scope mismatch')
    require(result['formal_m0_m6'] == 'HOLD' and result['vision_lockstep'], f'{scenario}: protocol scope mismatch')
    require(claim(result.get('reference_trajectory'), plan_path) and claim(result.get('native_admission'), admission_path),
            f'{scenario}: worker plan/admission binding mismatch')
    trajectory = run_dir/'trajectory.jsonl'
    trace = rows(trajectory) if trajectory.is_file() else []
    if steps or trace:
        require(claim(result['trajectory'], trajectory) and len(trace) == steps + 1,
                f'{scenario}: raw trace count or digest mismatch')
        require([t['step'] for t in trace] == list(range(steps + 1)), f'{scenario}: missing engine steps')
        for t in trace:
            require(t['source_step'] == plan['source_step'] + t['step']
                    and t['model_sha256'] == result['model_sha256']
                    and t['run_id'] == result['run_id'], f'{scenario}: trace provenance mismatch')
    if result['complete_admitted_sequence']:
        require(steps == writes == ref_steps, f'{scenario}: completion flag exceeds executed reference')
    frame_path = run_dir/'vision/frames.jsonl'
    frames = rows(frame_path) if frame_path.is_file() else []
    require([f['frame_id'] for f in frames] == list(range(len(frames))), f'{scenario}: exposure ID sequence')
    require(len({f['frame_uid'] for f in frames}) == len(frames), f'{scenario}: duplicate exposure')
    first_gate = run_dir/'formal_first_anchor_gate.json'
    gate_status = read(first_gate) if first_gate.is_file() else {}
    if steps:
        require(gate_status and gate_status['status'] == 'PASS' and gate_status['before_any_reference_or_step']
                and gate_status['real_mj_step_calls'] == gate_status['ctrl_write_calls'] == 0,
                f'{scenario}: fresh first anchor gate is missing')
        require(frames and frames[0]['frame_uid'] == gate_status['frame_uid']
                and frames[0]['accepted_detector_anchor'] is True,
                f'{scenario}: formal frame 0 is not the starting anchor')
    clock = defaultdict(list)
    index = {}
    for frame in frames:
        require(frame['sequence_phase'] == 'RUN' and frame['formal_run_exposure']
                and frame['run_id'] == result['run_id'], f'{scenario}: non-run exposure')
        complete = frame['consumer_completed']
        for kind in ('rgb', 'depth', 'support', 'capture_state'):
            if frame.get(kind + '_path'):
                ref(run_dir/'vision', frame[kind + '_path'], frame[kind + '_sha256'])
            elif complete:
                raise ValueError(f'{scenario}: completed exposure missing {kind}')
        if complete:
            require(frame['source_step'] <= frame['delivery_step']
                    and frame['source_time_s'] <= frame['delivery_time_s'],
                    f'{scenario}: causality violation')
            stamps = [frame[k] for k in WALL_STAMPS if frame.get(k) is not None]
            require(stamps == sorted(stamps) and len(stamps) >= len(WALL_STAMPS) - 2,
                    f'{scenario}: monotonic event order violation')
            require(frame['appearance']['scene_worktop_rgba'] == [0, 0, 0, 1],
                    f'{scenario}: frozen visual appearance mismatch')
            wall_ms = (frame['processing_completed_ns'] - frame['capture_started_ns']) / 1e6
            clock['scheduled_yolo' if frame['detection_scheduled'] else 'tracking_only'].append(wall_ms)
        index[frame['frame_uid']] = frame
    base.update(status=result['status'], rollout_id=result['run_id'], actual_steps=steps, control_writes=writes,
                formal_exposures=len(frames), completed_exposures=sum(f['consumer_completed'] for f in frames),
                terminal_simulation_time_s=result['terminal_simulation_time_s'],
                full_trajectory_completed=result['complete_admitted_sequence'],
                physical_source_group_id=result['source_group_id'],
                formal_first_anchor=gate_status.get('status'),
                native_yolo_scheduled=sum(f['detection_scheduled'] for f in frames),
                native_anchors=sum(f['accepted_detector_anchor'] is True for f in frames),
                robot_carton_contact_boundaries=sum(t['actual_robot_target_contact'] is True for t in trace),
                exposure_to_consume_ms={key: {'n': len(v), 'median': median(v)} for key, v in sorted(clock.items())})
    require(base['completed_exposures'] == result['complete_visual_capture_calls'],
            f'{scenario}: completion count differs')
    return base, index


def independent_quality(root, physics, index):
    outputs = root/'results/quality_assessment'
    quality = outputs/'quality_per_exposure.csv'
    if not quality.is_file():
        return {'status': 'NOT_PRESENT', 'exposure_method_rows': 0}
    evaluators, quality_counts = {}, defaultdict(Counter)
    quality_seconds = defaultdict(Counter)
    hold_horizons = {}
    for scenario in SCENARIOS:
        truth_root = root/'supervision'/scenario
        truth_file = truth_root/'supervision/frames.jsonl'
        evaluators[scenario] = (
            truth_root,
            {r['frame_id']: r for r in rows(truth_file)} if truth_file.is_file() else {},
        )
    summary = read(outputs/'quality_summary.json')
    require(summary['formal_m0_m6'] == 'HOLD' and summary['new_mj_steps'] == 0
            and summary['new_independent_initialization_sources'] == 0, 'Offline scope changed')
    for artifact in summary['machine_readable'].values():
        object_ref(root, artifact)
    for case, frames in index.items():
        ordered = list(frames.values())
        terminal = physics[case].get('terminal_simulation_time_s')
        for i, frame in enumerate(ordered):
            direct_end = ordered[i + 1]['source_time_s'] if i + 1 < len(ordered) else terminal
            hold_horizons[frame['frame_uid']] = direct_end
    identities = set()
    gap_ids = defaultdict(set)
    for item in table(quality):
        scenario, branch, method = item['scenario'], item['observation_branch_id'], item['method']
        frame_uid = item['frame_uid']
        key = scenario, branch, method, frame_uid
        require(key not in identities and scenario in SCENARIOS and branch in BRANCHES and method in METHODS,
                f'Duplicate or unknown comparison key: {key}')
        identities.add(key)
        frame = index[scenario][frame_uid]
        frame_id, step = int(item['frame_id']), int(item['source_step'])
        require(frame_id == frame['frame_id'] and step == frame['source_step']
                and float(item['source_time_s']) == frame['source_time_s'],
                f'Quality row changed source exposure: {key}')
        actual_gap = yes(item['delivery_gap_active'])
        gap = physics[scenario]['assumed_gap_steps']
        expected_gap = bool(branch == BRANCHES[1] and gap and gap[0] <= step < gap[1])
        require(actual_gap == expected_gap, f'Quality row moved the frozen gap: {key}')
        if actual_gap:
            gap_ids[scenario].add(frame_uid)
            require(not yes(item['branch_anchor_accepted']) and not yes(item['branch_detector_scheduled']),
                    f'Suppressed detector payload affected replay: {key}')
            status = 'assumed_delivery_gap_suppressed' if frame['detection_scheduled'] else 'not_scheduled'
            require(item['detector_message_state'] == status, f'Wrong delivery-gap provenance: {key}')
        else:
            require(yes(item['branch_detector_scheduled']) == frame['detection_scheduled'],
                    f'Nominal detector scheduling changed: {key}')
            require(yes(item['branch_anchor_accepted']) == frame['accepted_detector_anchor'],
                    f'A wrong or stale detector anchor was consumed: {key}')

        score = float(item['iou']) if item['iou'] else None
        truth_root, offline = evaluators[scenario]
        truth = offline.get(frame_id)
        prediction = ref(root, item['candidate_path'], item['candidate_sha256']) if item['candidate_path'] else None
        if prediction is None:
            require(score is None, f'Missing prediction scored as IoU: {key}')
        elif yes(item['truth_evaluable']):
            require(truth is not None and truth['snapshot_sha256'] == frame['capture_state_sha256'],
                    f'No matching archived truth for a scored candidate: {key}')
            visible = object_ref(truth_root, truth['visible_mask'])
            require(visible == ref(root, item['truth_path'], item['truth_sha256']),
                    f'Joined table uses different truth than supervision: {key}')
            _, raster = mask(prediction)
            calc = overlap(prediction, visible) if raster else None
            require((calc is None and score is None) or
                    (score is not None and calc is not None and math.isclose(calc, score, abs_tol=1e-12)),
                    f'Mask IoU differs: {key}')
        if item.get('held_span_s'):
            duration = float(item['held_span_s'])
            end = hold_horizons[frame_uid]
            require(float(item['held_end_s']) == end and
                    math.isclose(duration,end-frame['source_time_s'],abs_tol=1e-12) and duration >= 0,
                    f'Invalid measured exposure-hold boundary: {key}')
        else:
            duration = None
        for gate, field in GATES.items():
            counts = quality_counts[(scenario, branch, method, gate)]
            spans = quality_seconds[(scenario, branch, method, gate)]
            state = item[field]
            require(state in ('VALID', 'UNCERTAIN', 'REJECTED'), f'Unknown quality state {state}: {key}')
            counts['rows'] += 1
            counts['valid'] += state == 'VALID'
            counts['uncertain'] += state == 'UNCERTAIN'
            counts['rejected'] += state == 'REJECTED'
            if score is None:
                counts['unscored'] += 1
            elif score >= 0.50:
                counts['good'] += 1
                counts['good_retained'] += state == 'VALID'
                counts['good_withheld'] += state != 'VALID'
                counts['good_explicitly_rejected'] += state == 'REJECTED'
                if duration is not None:
                    spans['good'] += duration
                    spans['good_retained'] += duration if state == 'VALID' else 0
                    spans['good_explicitly_rejected'] += duration if state == 'REJECTED' else 0
            else:
                counts['bad'] += 1
                counts['false_accept'] += state == 'VALID'
                counts['bad_withheld'] += state != 'VALID'
                if duration is not None:
                    spans['bad'] += duration
                    spans['false_accept'] += duration if state == 'VALID' else 0
    direct = [('rows','exposure_count'),('good','good_frames'),('bad','bad_frames'),
              ('good_retained','qualified_accepted_frames'),('false_accept','bad_accepted_frames'),
              ('good_explicitly_rejected','qualified_rejected_frames')]
    recorded = table(outputs/'quality_policy_metrics.csv')
    require(len(recorded)==len(quality_counts), 'Policy table and independent group dimensions differ')
    for row in recorded:
        key = row['scenario'], row['observation_branch_id'], row['method'], row['policy']
        require(key in quality_counts and all(quality_counts[key][probe] == int(row[actual]) for probe, actual in direct),
                f'Policy counts differ from independent recomputation: {key}')
        for probe, field in direct[1:]:
            name = field.removesuffix('_frames') + '_s' if hasattr(str,'removesuffix') else field[:-7] + '_s'
            if name in row:
                require(math.isclose(quality_seconds[key][probe],float(row[name]),abs_tol=1e-8),
                        f'Policy hold durations differ from independent recomputation: {key}')
    for case in SCENARIOS:
        if case not in summary['scenario_summary']:
            continue
        for branch in BRANCHES:
            assessment=summary['scenario_summary'][case].get('branches',{}).get(branch)
            if assessment and branch==BRANCHES[1]:
                require(assessment['actual_gap_affected_frame_count'] == len(gap_ids[case]),
                        f'{case}: distinct-window exposure count differs')
    return {
        'status': 'PRESENT',
        'exposure_method_rows': len(identities),
        'rows_per_quality_gate': [
            {'scenario': s, 'branch': b, 'method': m, 'gate': g, **dict(c)}
            for (s, b, m, g), c in sorted(quality_counts.items())
        ],
        'distinct_rgbd_exposures_inside_assumed_gap': {s: len(ids) for s, ids in sorted(gap_ids.items())},
    }


def audit(root):
    protocol_path = root/'configs/experiment_protocol.json'
    protocol = read(protocol_path) if protocol_path.is_file() else {}
    if protocol:
        require(protocol['scenario_order'] == list(SCENARIOS)
                and protocol['physical_attempts_per_scenario'] == 1
                and protocol['geometry_source_no_inference_for_path_selection']
                and protocol['formal_m0_m6'] == 'HOLD', 'Frozen experiment scope differs')
        for binding in protocol['scenarios'].values():
            for field in ('scenario_plan','native_receipt'):
                if field in binding:
                    object_ref(root,binding[field])
    setup_path = root/'audit/native_setup_correction.json'
    setup = None
    if setup_path.is_file():
        dry = read(setup_path)
        require(dry['native_queries_during_failed_describe'] == dry['physical_steps'] == 0,
                'Dry root-binding rejection includes native execution')
        setup = {'status': dry['status'], 'native_queries_during_rejected_dry_describe': 0,
                 'physical_steps': 0, 'audit_sha256': sha(setup_path)}
    physics, index = {}, {}
    for scenario in SCENARIOS:
        physics[scenario], index[scenario] = audits_for_run(root, scenario, protocol.get('scenarios',{}).get(scenario,{}))
    quality = independent_quality(root, physics, index)
    figures_path = root/'figures/figure_manifest.json'
    figures = None
    if figures_path.is_file():
        manifest = read(figures_path)
        for figure in manifest['figures']:
            object_ref(root, figure['script'])
            for evidence in figure['artifacts'] + figure['source_files']:
                object_ref(root, evidence)
        figures = {'figures': len(manifest['figures']), 'screenshot_examples': len(manifest['screenshots'])}
        for capture in manifest['screenshots']:
            for evidence in capture['artifacts'] + capture['source_files']:
                object_ref(root, evidence)
    frozen_copy = root/'source_snapshot/frozen_quality/provenance.json'
    sources_verified = None
    if frozen_copy.is_file():
        manifest = read(frozen_copy)
        policy = read(object_ref(root,manifest['bound_to']))
        dependencies = manifest['files']
        require(set(dependencies)=={'tracker','tracker_config','quality','quality_config'},
                'Unexpected algorithm archive membership')
        for name, asset in dependencies.items():
            copy_path = object_ref(root, asset)
            original = policy['dependencies'][name]
            require(asset['sha256'] == original['sha256'] and asset['source_archived_path'] == original['path']
                    and copy_path.stat().st_size == asset['bytes'], f'Wrong algorithm snapshot: {name}')
        sources_verified = dict(status=manifest['status'], copies=len(dependencies), manifest_sha256=sha(frozen_copy))
    return {
        'status': 'QUALITY_TRAJECTORY_ARCHIVE_READBACK_PASS', 'scenarios': physics, 'quality': quality,
        'frozen_protocol_sha256': sha(protocol_path) if protocol else None,
        'rejected_dry_root_binding_recovery':setup,
        'frozen_algorithm_dependency_snapshots':sources_verified,
        'figures_and_screenshots': figures,
        'actual_new_trajectories': sum(case['actual_steps'] > 0 for case in physics.values()),
        'completed_new_trajectories': sum(case.get('full_trajectory_completed',False) for case in physics.values()),
        'used_physical_source_groups': len({case['physical_source_group_id'] for case in physics.values()
                                             if case['actual_steps'] > 0}),
        'new_independent_initializations': 0, 'new_independent_physical_sources': 0,
        'formal_m0_m6': 'HOLD', 'new_simulation_in_readback': False,
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    print(json.dumps(audit(parser.parse_args().root.resolve(strict=True)), ensure_ascii=False, indent=2))
