"""Recompute the archived appearance and execution verdicts without loading a model."""
import argparse
import ast
import csv
import hashlib
import json
import math
from statistics import median
from collections import Counter
from pathlib import Path

TASK = 'SIM-VT-APPEARANCE-01'


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def digest(path):
    with path.open('rb') as stream:
        result = hashlib.sha256()
        for block in iter(lambda: stream.read(1048576), b''):
            result.update(block)
        return result.hexdigest()


def mask(path):
    data = path.read_bytes()
    assert data[:6] == b'\x93NUMPY', path
    version, = data[6:7]
    count = 2 if version == 1 else 4
    size = int.from_bytes(data[8:8 + count], 'little')
    start = 8 + count + size
    header = ast.literal_eval(data[8 + count:start].decode('latin-1'))
    assert header['descr'] in ('|b1', '|u1') and not header['fortran_order'], path
    pixels = data[start:]
    assert len(pixels) == math.prod(header['shape']) and len(header['shape']) == 2, path
    return pixels


def ref(root, entry):
    path = (root / entry['path']).resolve(strict=True)
    assert root in path.parents and digest(path) == entry['sha256'], entry['path']
    return path


def static_audit(root):
    protocol_path = root / 'configs/protocol.json'
    protocol = read(protocol_path)
    prediction = read(root / 'diagnostics/prediction/prediction_receipt.json')
    score = read(root / 'supervision/matrix/score_receipt.json')
    computed = rows(ref(root, score['scored_index']))
    raw = rows(ref(root, prediction['prediction_index']))
    assert protocol['task'] == TASK and score['protocol_sha256'] == prediction['protocol_sha256'] == digest(protocol_path)
    assert score['prediction_receipt_sha256'] == digest(root / 'diagnostics/prediction/prediction_receipt.json')
    assert prediction['frozen_detector_calls'] == len(raw) == len(computed) == 12
    assert prediction['supervision_accessed'] is False and score['frozen_detector_calls'] == 0
    assert all(stage[key] == 0 for stage in (prediction, score) for key in
               ('new_mj_steps', 'ctrl_writes', 'formal_exposures'))
    assert [item['cell_id'] for item in computed] == [item['cell_id'] for item in protocol['cells']]
    assert len({item['source_group_id'] for item in computed}) == 1
    by_id = {}
    qualifications = Counter({letter: 0 for letter in 'ABCD'})
    for actual, evaluated in zip(raw, computed):
        for key, value in actual.items():
            assert evaluated[key] == value, (actual['cell_id'], key)
        for key in ('rgb','depth','support','captured_state','source_state','appearance_config',
                    'offline_visible_mask','offline_projected_mask'):
            ref(root, evaluated[key])
        visible = mask(ref(root, evaluated['offline_visible_mask']))
        evaluated_pixels = sum(x != 0 for x in visible)
        assert evaluated_pixels == evaluated['visible_pixels_in_frame']
        if evaluated['predicted_mask'] is None:
            assert evaluated['prediction_depth'] is None and evaluated['mask_iou'] is None
            assert not evaluated['qualified_static_anchor']
        else:
            pred = mask(ref(root, evaluated['predicted_mask']))
            assert len(pred) == len(visible)
            intersection = sum(bool(a and b) for a, b in zip(pred, visible))
            union = sum(bool(a or b) for a, b in zip(pred, visible))
            assert intersection == evaluated['intersection_px'] and union == evaluated['union_px']
            assert intersection / union == evaluated['mask_iou']
            expected = evaluated['accepted_detector_anchor'] and intersection / union >= protocol['static_iou_min']
            assert evaluated['qualified_static_anchor'] == expected
        if evaluated['condition_id'] == 'A':
            baseline = prediction['baselines'][evaluated['state_id']]
            for key, prior in (('rgb', 'prior_rgb'), ('depth', 'prior_depth')):
                assert evaluated[key]['sha256'] == digest(ref(root, baseline[prior]))
        qualifications[evaluated['condition_id']] += int(evaluated['qualified_static_anchor'])
        by_id[evaluated['cell_id']] = evaluated
    pairs = read(root / 'diagnostics/paired_comparisons.json')
    assert len(pairs) == len({(p['cell_a'],p['cell_b']) for p in pairs}) == 18
    for p in pairs:
        first, second = (by_id[p[key]] for key in ('cell_a','cell_b'))
        assert first['state_id'] == second['state_id']
        for key, field in (('depth','depth_exact'),('offline_visible_mask','visibility_mask_exact'),
                           ('offline_projected_mask','projection_mask_exact')):
            assert p[field] == (first[key]['sha256'] == second[key]['sha256'])
        assert p['same_fov_truncation'] == (first['fov_truncated'] == second['fov_truncated'])
    gate = read(root / 'configs/continuation_gate.json')
    selected = by_id[protocol['reference_cell']]
    assert selected['cell_id'] == 'D0__D' and selected['rgba'] == [0,0,0,1]
    assert gate['qualified_anchor'] == selected['qualified_static_anchor'] == score['qualified_reference_cell']
    assert gate['mask_iou'] == selected['mask_iou'] and gate['cell_id'] == selected['cell_id']
    return dict(cells=len(computed), qualified=dict(qualifications), no_prediction=sum(
                actual['predicted_mask'] is None for actual in raw), comparisons=len(pairs),
                exact_depth=sum(p['depth_exact'] for p in pairs),
                exact_projected_geometry=sum(p['projection_mask_exact'] for p in pairs),
                exact_visible_geometry=sum(p['visibility_mask_exact'] for p in pairs),
                d0_mask_iou=selected['mask_iou'], d0_anchor=gate['qualified_anchor'],
                d0_source_step=selected['source_step'], historical_controls=2, static_new_mj_steps=0)


def physical_audit(root):
    raw = root / 'raw/physical'
    path = raw / 'observation_result.json'
    if not path.is_file():
        state = read(root / 'runs/not_run.json')
        assert state['new_mj_steps'] == state['ctrl_write_calls'] == state['formal_exposures'] == 0
        return state
    result = read(path)
    step_count = result['real_mj_step_calls']
    ctrl_count = result['ctrl_write_calls']
    assert result['hardware_connected'] is False and result['independent_source_group'] is False
    assert result['formal_m0_m6'] == 'HOLD' and result['new_mj_steps'] == step_count
    assert 0 <= step_count <= ctrl_count <= 859
    formal_index = raw / 'vision/frames.jsonl'
    exposures = rows(formal_index) if formal_index.is_file() else []
    assert [frame['frame_id'] for frame in exposures] == list(range(len(exposures)))
    gate_path = raw / 'formal_first_anchor_gate.json'
    gate_status = None
    if gate_path.is_file():
        first = read(gate_path)
        gate_status = first['status']
        assert first['real_mj_step_calls'] == first['ctrl_write_calls'] == 0
        assert first['frame_uid'] == exposures[0]['frame_uid'] and first['source_step'] == 228
    if step_count:
        assert gate_status == 'PASS'
        assert exposures[0]['detection_status'] == 'qualified_anchor'
        assert exposures[0]['accepted_detector_anchor'] is True
    trajectory_path = raw / 'trajectory.jsonl'
    trajectory = rows(trajectory_path) if trajectory_path.is_file() else []
    reference = read(root / 'plans/reference_trajectory.json')
    if result['complete_admitted_sequence']:
        assert step_count == ctrl_count == reference['steps'] == 859
        assert len(trajectory) == step_count + 1 == len(reference['samples'])
    order = ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
             'inference_complete_ns','published_ns','received_ns','used_ns','processing_completed_ns')
    for frame in exposures:
        assert frame['source_step'] <= frame['delivery_step'] and frame['source_time_s'] <= frame['delivery_time_s']
        stamps = [frame.get(key) for key in order if frame.get(key) is not None]
        assert stamps == sorted(stamps)
        assert frame['appearance']['scene_worktop_rgba'] == [0,0,0,1]
    return dict(status=result['status'], actual_physical_trials=int(step_count > 0),
                steps=step_count, control_writes=ctrl_count, formal_exposures=len(exposures),
                completed=bool(result['complete_admitted_sequence']), first_anchor_gate=gate_status,
                accepted_anchors=sum(frame['accepted_detector_anchor'] is True for frame in exposures),
                detector_dispatches=sum(frame['detection_scheduled'] is True for frame in exposures),
                support_end=result['target_active_support_end'],
                robot_carton_contact_boundaries=sum(t['actual_robot_target_contact'] is True for t in trajectory),
                reference_count=len(reference['samples']))



def tracking_audit(root, physical, metrics_path):
    vision = root / 'raw/physical/vision'
    supervisor = root / 'supervision/p4_evaluate'
    raw_frames = rows(vision / 'frames.jsonl')
    truth_frames = {row['frame_id']: row for row in rows(supervisor/'supervision/frames.jsonl')}
    tracker_rows = rows(vision/'tracking_q1.jsonl')
    det_rows = rows(vision/'detections.jsonl')
    metrics = read(metrics_path)
    per_exposure = root / 'results/p4_tracking/appearance_tracking_per_exposure.csv'
    with per_exposure.open(newline='',encoding='utf-8') as stream:
        table = list(csv.DictReader(stream))
    assert len(tracker_rows) == len(table) == physical['formal_exposures'] * 2
    assert len(det_rows) == len(raw_frames) == len(truth_frames) == physical['formal_exposures']
    actual = {(r['frame_id'],r['method']):r for r in tracker_rows}
    truth = {}
    for frame in raw_frames:
        frame_id = frame['frame_id']
        evaluated = truth_frames[frame_id]
        assert evaluated['snapshot_sha256']==frame['capture_state_sha256']
        for kind in ('rgb','depth','support','capture_state'):
            ref(vision,dict(path=frame[kind+'_path'],sha256=frame[kind+'_sha256']))
        assert evaluated['rgb_matches_online'] and evaluated['depth_matches_online']
        truth[frame_id] = mask(ref(supervisor,evaluated['visible_mask']))
    assert len({row['frame_uid'] for row in raw_frames})==len(raw_frames)

    def iou(values, target):
        assert len(values)==len(target)
        numerator = sum(bool(a and b) for a,b in zip(values,target))
        denominator = sum(bool(a or b) for a,b in zip(values,target))
        return numerator/denominator if denominator else None

    for det in det_rows:
        if det['accepted_detector_anchor']:
            overlap = iou(mask(ref(vision,det['mask'])),truth[det['frame_id']])
            assert overlap == truth_frames[det['frame_id']]['mask_iou']['YOLO'] and overlap >= metrics['iou_threshold']

    results = {}
    for method in ('V1','V2'):
        written = metrics['tracker_and_quality'][method]
        states = Counter()
        counts = Counter()
        for row in [r for r in table if r['method']==method]:
            key = int(row['frame_id']), method
            record = actual[key]
            assert row['frame_uid'] == record['frame_uid']
            overlap=iou(mask(ref(vision,record['mask'])),truth[key[0]]) if record['mask'] else None
            assert overlap==truth_frames[key[0]]['mask_iou'][method]
            assert overlap==(float(row['tracker_iou']) if row['tracker_iou'] else None)
            assert row['q1_state']==record['q1_state']
            states[row['q1_state']] += 1
            if row['tracker_update']=='True':
                counts['updates']+=1
                if overlap is not None and overlap >= metrics['iou_threshold']:
                    counts['qualified_updates']+=1
            if overlap is not None:
                counts['good' if overlap>=metrics['iou_threshold'] else 'bad']+=1
            if row['moving_update_after_runtime_gate_anchor']=='True':
                counts['moving']+=1
        assert dict(states)==written['q1_decision']
        assert counts['updates']==written['status']['tracker_update']
        assert counts['qualified_updates']==written['status']['tracker_updates_with_iou_pass']
        assert counts['moving']==written['status']['moving_valid_update_with_iou_pass']
        assert counts['good']==written['q1_good_denominator'] and counts['bad']==written['q1_bad_denominator']
        results[method]=dict(updates=counts['updates'], qualified=counts['qualified_updates'],
                             moving=counts['moving'], states=dict(states),
                             good_denominator=counts['good'], bad_denominator=counts['bad'])
    finish_ms = {}
    for scheduled,key in ((True,'scheduled_yolo'),(False,'unscheduled_yolo')):
        data=[(r['processing_completed_ns']-r['capture_started_ns'])/1e6
              for r in raw_frames if r['detection_scheduled']==scheduled]
        received=metrics['latency_by_detector_scheduling'][key]['sample_to_consumer_finish_ms']
        assert len(data)==received['n'] and median(data)==received['median']
        finish_ms[key]=dict(n=len(data),median=median(data))
    return {'methods':results, 'latency_capture_start_to_consumer_finish_ms':finish_ms,
            'archived_per_exposure_rows':len(table),
            'metrics_sha256':digest(metrics_path),'per_exposure_sha256':digest(per_exposure)}


def audit(root):
    static = static_audit(root)
    physical = physical_audit(root)
    comparison_path = root / 'results/gray_black_comparison.json'
    comparison = None
    if comparison_path.is_file():
        comparison = read(comparison_path)
        for kind, count in (('physical','physical_common_steps'), ('exposure','exposure_common_source_steps')):
            with (root / f'results/gray_black_{kind}_comparison.csv').open(newline='',encoding='utf-8') as f:
                records = list(csv.DictReader(f))
            assert len(records) == comparison[count]
            if kind == 'exposure':
                assert sum(item['same_state_appearance_pair']=='True' for item in records) == comparison['same_state_exposure_pairs']
    metrics_path = root / 'results/p4_tracking/appearance_tracking_metrics.json'
    tracking = None
    if metrics_path.is_file():
        tracking=tracking_audit(root,physical,metrics_path)
    fig_path = root / 'figures/figure_manifest.json'
    figures = 0
    if fig_path.is_file():
        for f in read(fig_path)['manifests']:
            data = read(ref(root, f))
            if 'output_paths_relative_to' in data:
                ref(root,data['script'])
                for item in data['frozen_inputs']:
                    ref(root,item)
                fig_root=(root/data['output_paths_relative_to']).resolve()
                for figure in data['figures']:
                    for item in (figure['png'],figure['pdf'],*figure['numerical_sources']):
                        ref(fig_root,item)
            else:
                for figure in data['figures']:
                    ref(root,figure['script'])
                    for item in (*figure['source_files'],*figure['artifacts']):
                        ref(root,item)
            figures += len(data['figures'])
    return dict(status='APPEARANCE_ARCHIVE_READBACK_PASS', static=static, physical=physical,
                comparison=comparison, tracking=tracking, figure_count=figures, new_independent_source_groups=0,
                formal_m0_m6='HOLD', inference_or_simulation_executed=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    print(json.dumps(audit(p.parse_args().root.resolve(strict=True)), ensure_ascii=False, indent=2))
