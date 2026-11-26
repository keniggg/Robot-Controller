"""Rebuild APPEARANCE-01 thesis figures from sealed measurements only."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shlex

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from PIL import Image

METHODS = ('V1', 'V2')
METHOD_COLORS = {'V1': '#267ab5', 'V2': '#ac4b38'}
Q1_COLORS = {'VALID': '#257d6c', 'UNCERTAIN': '#ddb15b', 'REJECTED': '#b64258'}
MOTION_COLOR = '#e7edf7'
INK = '#1d293b'
GRAY = '#6a7684'
SOURCE_CLOCK = 'CLOCK_MONOTONIC in the single isolated process'


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def read_csv(path):
    with path.open(encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def sha(path):
    with path.open('rb') as stream:
        digest = hashlib.sha256()
        for data in iter(lambda: stream.read(1048576), b''):
            digest.update(data)
    return digest.hexdigest()


def preserve(path, obj):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(obj, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write('\n')


def under(root, relative):
    path = (root / relative).resolve(strict=True)
    require(path != root and root in path.parents, f'FIGURE_INPUT_OUTSIDE_ROOT:{relative}')
    return path


def saved_item(root, ref):
    path = under(root, ref['path'])
    require(sha(path) == ref['sha256'], f'FIGURE_INPUT_HASH_MISMATCH:{path}')
    return path


def elapsed_ms(start, stop):
    require(stop >= start, 'NEGATIVE_MONOTONIC_INTERVAL')
    return (stop - start) / 1_000_000


def arm_style():
    plt.rcParams.update({
        'figure.dpi': 125, 'font.family': 'DejaVu Sans', 'font.size': 10,
        'text.color': INK, 'axes.labelcolor': INK, 'axes.edgecolor': '#9aa7b6',
        'xtick.color': GRAY, 'ytick.color': GRAY, 'axes.spines.top': False,
        'axes.spines.right': False, 'grid.color': '#dce4ed', 'grid.alpha': .7,
        'pdf.fonttype': 42, 'legend.frameon': False,
    })


def records(root, paths):
    return [{'path': path.relative_to(root).as_posix(), 'sha256': sha(path)}
            for path in dict.fromkeys(path.resolve() for path in paths)]


def write_figure(args, fig, stem, title, payload, inputs, ids, scope):
    outs = [args.output/'thesis_png'/f'{stem}.png', args.output/'thesis_pdf'/f'{stem}.pdf',
            args.output/'numerical_sources'/f'{stem}.json']
    for path in outs:
        path.parent.mkdir(parents=True, exist_ok=True)
        require(not path.exists(), f'FIGURE_OUTPUT_ALREADY_EXISTS:{path}')
    script = Path(__file__).resolve()
    source = args.release/'source'/script.name
    require(source.is_file() and sha(source) == sha(script), 'REPRODUCTION_SCRIPT_MISMATCH')
    preserve(outs[2], payload)
    with outs[0].open('xb') as stream:
        fig.savefig(stream, format='png', dpi=300)
    with outs[1].open('xb') as stream:
        fig.savefig(stream, format='pdf', metadata={'CreationDate': None, 'ModDate': None, 'Title': title})
    plt.close(fig)
    return {
        'figure_id': stem, 'title': title, 'simulation_derived': True, 'scope': scope,
        'experiment_version': args.release.name, 'identities': ids,
        'script': {'path': f'source/{script.name}', 'sha256': sha(script)},
        'rebuild_command': shlex.join(['python3', f'source/{script.name}', '--release', '.', *args.command_flags]),
        'artifacts': [{'path': (Path('figures') / p.relative_to(args.output)).as_posix(),
                       'sha256': sha(p)} for p in outs],
        'source_files': records(args.release, inputs),
    }


def dynamic_data(args):
    root = args.release
    run = root/'raw/physical'
    worker_path = run/'observation_result.json'
    if not worker_path.is_file():
        return None, 'NO_CLOSED_PHYSICAL_WORKER_RECEIPT'
    worker = read(worker_path)
    if worker['real_mj_step_calls'] == 0:
        return None, f'NO_ACTUAL_PHYSICAL_INTEGRATION:{worker["termination_reason"]}'
    require(worker['actual_physical_trials'] == 1 and worker['vision_lockstep'],
            'EXPECTED_SINGLE_LOCKSTEP_PHYSICAL_RUN')
    trace_path = run/'trajectory.jsonl'
    frame_path = run/'vision/frames.jsonl'
    require(sha(trace_path) == worker['trajectory']['sha256'], 'TRAJECTORY_DIGEST_MISMATCH')
    trace = read_jsonl(trace_path)
    require(len(trace) == worker['real_mj_step_calls'] + 1, 'TRAJECTORY_COUNT_MISMATCH')
    worker_run = worker['run_id']
    model = worker['model_sha256']
    group = worker['source_group_id']
    require(all(p['run_id'] == worker_run and p['model_sha256'] == model and p['source_group_id'] == group
                for p in trace), 'TRAJECTORY_IDENTITY_MISMATCH')
    physical = {row['source_step']: row for row in trace}
    boundary = worker['terminal_simulation_time_s']
    require(len(physical) == len(trace) and trace[-1]['simulation_time_s'] == boundary,
            'TRAJECTORY_BOUNDARY_MISMATCH')
    source_pos = np.asarray(trace[0]['camera_world_pos_m'])
    source_rot = np.asarray(trace[0]['camera_world_rotation_3x3'])
    trajectory = []
    for row in trace:
        pos = np.asarray(row['camera_world_pos_m'])
        rot = np.asarray(row['camera_world_rotation_3x3'])
        delta = source_rot.T @ rot
        rotation = np.degrees(np.arccos(np.clip((np.trace(delta) - 1.) / 2., -1., 1.)))
        trajectory.append({
            'source_step': row['source_step'], 'time_s': row['simulation_time_s'], 'phase': row['phase'],
            'position_world_m': pos.tolist(), 'rotation_world_from_camera': rot.tolist(),
            'translation_from_first_mm': float(np.linalg.norm(pos - source_pos) * 1000),
            'rotation_from_first_deg': float(rotation if row['step'] else 0.),
        })

    frames = read_jsonl(frame_path)
    require(frames and len([f for f in frames if f['consumer_completed']]) ==
            worker['complete_visual_capture_calls'], 'EXPOSURE_COUNT_MISMATCH')
    tracking = root/'results/p4_tracking'
    summary_path = tracking/'appearance_tracking_metrics.json'
    score_path = tracking/'appearance_tracking_per_exposure.csv'
    truth_path = root/'supervision/p4_evaluate/supervision/frames.jsonl'
    det_path, queue_path = run/'vision/detections.jsonl', run/'vision/tracking_q1.jsonl'
    sources = [worker_path, trace_path, frame_path, det_path, queue_path, run/'vision/events.jsonl']
    if summary_path.is_file() and score_path.is_file():
        score = read(summary_path)
        require(score['run_id'] == worker_run, 'OFFLINE_TRACKING_RUN_MISMATCH')
        source_ids = {'origin_worker': worker_path, 'frames': frame_path, 'predictions': det_path,
                      'tracker': queue_path, 'visible_evaluation': truth_path}
        for key, path in source_ids.items():
            require(sha(path) == score['source_sha256'][key], f'OFFLINE_TRACKING_SOURCE_MISMATCH:{key}')
        sources += [summary_path, score_path, truth_path]
        exposure_scores = {(r['frame_uid'], r['method']):r for r in read_csv(score_path)}
        require(len(exposure_scores) == worker['complete_visual_capture_calls'] * len(METHODS),
                'OFFLINE_TRACKING_COUNT_MISMATCH')
    else:
        exposure_scores = {}

    online_q1 = {(r['frame_uid'],r['method']):r for r in read_jsonl(queue_path)}
    d_appearance = root/'configs/appearances/D.json'
    sources.append(d_appearance)
    appearance_hash = sha(d_appearance)
    exposures = []
    for i, frame in enumerate(frames):
        key = frame['frame_uid']
        step = frame['source_step']
        stamp = frame['source_time_s']
        require(frame['run_id'] == worker_run and frame['sequence_phase'] == 'RUN'
                and frame['frame_id'] == i and frame['formal_run_exposure']
                and frame['capture_model_sha256'] == model and
                frame['appearance']['config_sha256'] == appearance_hash and
                stamp == physical[step]['simulation_time_s'], 'FORMAL_EXPOSURE_IDENTITY_MISMATCH')
        require(frame['camera_pose']['position_m'] == physical[step]['camera_world_pos_m'],
                'FORMAL_EXPOSURE_CAMERA_POSE_MISMATCH')
        if i > 0:
            require(stamp > frames[i-1]['source_time_s'], 'FORMAL_EXPOSURE_TIME_NOT_STRICTLY_INCREASING')
        data = {
            'exposure_uid': key, 'frame_id': i, 'source_step': step, 'time_s': stamp,
            'phase': frame['phase'], 'camera_position_world_m': frame['camera_pose']['position_m'],
            'YOLO_scheduled': frame['detection_scheduled'], 'detector_status': frame['detection_status'],
            'detector_anchor': frame['accepted_detector_anchor'], 'consumer_completed': frame['consumer_completed'],
            'terminal_reason': frame.get('terminal_reason'),
            'predictions': {}, 'timing_ms': None,
        }
        if frame['consumer_completed']:
            stop = frames[i+1]['source_time_s'] if i+1 < len(frames) else boundary
            begin = frame['capture_started_ns']
            ns = frame.get
            require(ns('clock_domain') == SOURCE_CLOCK and
                    ns('capture_started_ns') <= ns('capture_complete_ns') <= ns('enqueue_ns') <= ns('published_ns')
                    <= ns('received_ns') <= ns('used_ns') <= ns('processing_completed_ns'),
                    'FORMAL_FRAME_CLOCK_ORDER_OR_DOMAIN_FAULT')
            inference = None
            if data['YOLO_scheduled']:
                inference = elapsed_ms(ns('inference_started_ns'), ns('inference_complete_ns'))
            acquisition = elapsed_ms(begin, ns('capture_complete_ns'))
            through_receive = elapsed_ms(begin, ns('received_ns'))
            consume = elapsed_ms(ns('used_ns'), ns('processing_completed_ns'))
            total = elapsed_ms(begin, ns('processing_completed_ns'))
            require(ns('camera_step_wait_wall_ns') == ns('processing_completed_ns') - begin,
                    'LOCKSTEP_WAIT_NOT_EQUAL_TO_ACTUAL_FRAME_MEASUREMENT')
            data['timing_ms'] = {
                'acquisition': acquisition, 'YOLO_inference': inference,
                'other_capture_to_use': elapsed_ms(begin, ns('used_ns'))-acquisition-(inference or 0.),
                'estimator_tracker_Q1': consume, 'capture_to_receive': through_receive,
                'capture_to_use': elapsed_ms(begin, ns('used_ns')), 'lockstep_total': total,
                'simulation_age_at_use_s': ns('observation_age_at_use_sim_s'),
            }
            for method in METHODS:
                q = online_q1[(key, method)]
                s = exposure_scores.get((key, method), {})
                require(q['q1_state'] in Q1_COLORS and
                        (not s or (q['q1_state'] == s['q1_state'] and int(s['source_step']) == step)),
                        'TRACKING_QUALITY_JOIN_MISMATCH')
                tracker_iou = s.get('tracker_iou')
                detector_iou = s.get('detector_iou')
                data['predictions'][method] = {
                    'q1_state': q['q1_state'], 'q1_reason': q['q1_reason'],
                    'relevant_until_s': stop, 'visual_status': q['visual_quality_status'],
                    'tracker_update': s.get('tracker_update') == 'True' if s else (
                        q['visual_quality_status'] == 'tracker_update' and q['tracker_valid'] and
                        q['visual_valid'] and q['is_new_observation']),
                    'changed_raster_motion_update': s.get('moving_update_after_verified_anchor') == 'True' if s else None,
                    'mask_IoU': float(tracker_iou) if tracker_iou else None,
                    'detector_IoU': float(detector_iou) if detector_iou else None,
                }
        exposures.append(data)

    identities = {
        'run_id': worker_run, 'physical_source_group_id': group,
        'physical_model_sha256': model, 'appearance_config_sha256': appearance_hash,
        'exposure_ids': [f['exposure_uid'] for f in exposures],
    }
    return {
        'identities': identities, 'sources': sources, 'trajectory': trajectory, 'exposures': exposures,
        'worker': worker, 'supervision_available': bool(exposure_scores), 'trace_file': trace_path,
    }, None


def identify_motion(axis, trajectory):
    times = [p['time_s'] for p in trajectory if p['phase'] == 'motion']
    if times:
        axis.axvspan(times[0], times[-1], facecolor=MOTION_COLOR, linewidth=0, zorder=0)


def make_timeline(args, data):
    trace, exposures = data['trajectory'], data['exposures']
    result = data['worker']
    title = 'Wrist motion, visual tracking and Q1'
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(10.8,8.4),
                             gridspec_kw={'height_ratios': [1.03,.95,1.55,1]})
    fig.subplots_adjust(top=.87, bottom=.125, left=.14, right=.965, hspace=.23)
    fig.text(.14,.956,title,fontsize=19,weight='bold')
    fig.text(.14,.914,f'Opaque black worktop  |  {result["real_mj_step_calls"]} actual integration steps  •  '
             f'{len(exposures)} formal exposures  •  simulation-derived',fontsize=10,color=GRAY)
    for ii, ax in enumerate(axes):
        identify_motion(ax,trace)
        if ii < 3:
            ax.grid(axis='y')
    tx = [r['time_s'] for r in trace]
    axes[0].plot(tx,[row['translation_from_first_mm'] for row in trace],color='#286178',linewidth=1.8)
    axes[0].set_ylabel('Net translation\n(mm)')
    axes[1].plot(tx,[row['rotation_from_first_deg'] for row in trace],color='#765b9a',linewidth=1.8)
    axes[1].set_ylabel('Net rotation\n(°)')
    axes[2].axhline(.50,color=GRAY,linestyle='--',linewidth=1.,label='Diagnostic IoU 0.50')
    iou_by_method = {}
    for method, marker in zip(METHODS, ('o','s')):
        values = [r['predictions'].get(method,{}).get('mask_IoU') for r in exposures]
        times = [r['time_s'] for r in exposures]
        iou_by_method[method] = values
        ys = [np.nan if y is None else y for y in values]
        axes[2].plot(times, ys, marker=marker, markersize=6.2 if method=='V1' else 3.2,
                     markerfacecolor='none' if method=='V1' else METHOD_COLORS[method],
                     linewidth=1.25 if method=='V1' else .7, color=METHOD_COLORS[method],label=method)
    if data['supervision_available'] and iou_by_method['V1']==iou_by_method['V2']:
        axes[2].text(.015,.14,'The two IoU traces coincide',transform=axes[2].transAxes,fontsize=8.2,color=GRAY)
    anchors = [(r['time_s'],r['predictions'].get('V1',{}).get('detector_IoU')) for r in exposures
               if r['detector_anchor']]
    targets = [(t,y) for t,y in anchors if y is not None]
    if targets:
        x,y = zip(*targets)
        axes[2].scatter(x,y,s=66,marker='*',color='#edb14c',edgecolors=INK,linewidth=.7,zorder=5,label='YOLO anchor')
    if not data['supervision_available']:
        axes[2].text(.02,.1,'Independent IoU evaluation unavailable',transform=axes[2].transAxes,color=GRAY)
    for r in exposures:
        if not r['consumer_completed']:
            axes[2].axvline(r['time_s'],color='#b64258',linestyle=':',label='Incomplete exposure')
    axes[2].set(ylim=(0,1.045),ylabel='Visible-mask IoU')
    axes[2].legend(loc='lower right',ncol=4,fontsize=8)
    for lane,method in enumerate(reversed(METHODS)):
        for r in exposures:
            q = r['predictions'].get(method)
            if q is None:
                continue
            duration = q['relevant_until_s'] - r['time_s']
            require(duration >= 0., 'NEGATIVE_QUALITY_EVIDENCE_INTERVAL')
            axes[3].broken_barh([(r['time_s'],duration)], (lane-.29,.58),
                                 facecolor=Q1_COLORS[q['q1_state']],linewidth=0.)
            if q['changed_raster_motion_update']:
                axes[3].scatter([r['time_s']],[lane],s=13,color='white',zorder=3)
        if anchors:
            axes[3].scatter([t for t,_ in anchors],[lane]*len(anchors),marker='*',color='#edb14c',
                            edgecolors=INK,linewidth=.6,s=52,zorder=4)
    for ax in axes:
        ax.set_xlim(tx[0], tx[-1])
    axes[3].set(ylim=(-.55,1.55),yticks=[0,1],yticklabels=['V2','V1'],ylabel='Q1 state',
                xlabel='MuJoCo source time (s)')
    fig.legend(handles=[Patch(color=c,label=k.title()) for k,c in Q1_COLORS.items()]+[
        Line2D([],[],marker='o',markerfacecolor='white',markeredgecolor=GRAY,linestyle='none',
               label='Changed mask during motion'),
        Patch(color=MOTION_COLOR,label='Observation motion phase')],loc='lower center',
        bbox_to_anchor=(.55,.041),ncol=5,fontsize=8.5,borderaxespad=0)
    numbers = {
        'identities': data['identities'], 'trajectory': trace, 'exposures': [
            {k:v for k,v in row.items() if k != 'timing_ms'} for row in exposures
        ], 'IoU_diagnostic': .50, 'supervision_available': data['supervision_available'],
        'quality_span_basis': 'Last completed exposure through next exposure or terminal simulation time',
        'terminal_simulation_time_s': result['terminal_simulation_time_s'],
        'phase_shading_definition': 'first and last recorded physical boundaries in phase motion',
    }
    return write_figure(args,fig,'figure_03_motion_tracking_q1',title,numbers,data['sources'],
                        data['identities'],'Actual lockstep wrist observations and separate offline evaluation')


def make_latency(args, data):
    title = 'Wall time by detector scheduling'
    fig, axes = plt.subplots(2, 1, figsize=(10.8,7.65), sharey=True)
    fig.subplots_adjust(top=.82,bottom=.15,left=.12,right=.965,hspace=.58)
    completed = [r for r in data['exposures'] if r['timing_ms'] is not None]
    if not completed:
        plt.close(fig)
        return None
    scheduled = [r for r in completed if r['YOLO_scheduled']]
    unscheduled = [r for r in completed if not r['YOLO_scheduled']]
    fig.text(.12,.95,title,fontsize=19,weight='bold')
    fig.text(.12,.906,'Formal exposures  |  single-process CLOCK_MONOTONIC  |  '
             'physical stepping waits for the estimator',fontsize=10,color=GRAY)
    colors = {'acquisition': '#4f88a7','other_capture_to_use': '#aebdcf',
              'YOLO_inference': '#d09543','estimator_tracker_Q1': '#25856e'}
    labels = {'acquisition': 'RGB-D capture','other_capture_to_use': 'Persistence / delivery overhead',
              'YOLO_inference': 'YOLO CPU inference','estimator_tracker_Q1': 'Estimator / tracker / Q1'}
    stats = {}
    for subset, ax, label in [(scheduled, axes[0], 'Scheduled YOLO'),(unscheduled, axes[1], 'Tracking-only dispatch')]:
        ax.set_title(f'{label}   ·   n={len(subset)}',loc='left',fontsize=12,pad=8)
        ax.grid(axis='y',zorder=0)
        ax.set_ylabel('Wall time (ms)')
        ax.set_xlabel('Formal exposure ID')
        if not subset:
            ax.text(.02,.1,'No completed exposure in this dispatch class',transform=ax.transAxes,color=GRAY)
            continue
        x = np.arange(len(subset))
        bottom = np.zeros(len(subset))
        for dimension in colors:
            values = np.asarray([r['timing_ms'][dimension] or 0. for r in subset])
            ax.bar(x,values,bottom=bottom,color=colors[dimension],linewidth=0,width=.79,zorder=2)
            bottom += values
        ms = [r['timing_ms']['lockstep_total'] for r in subset]
        require(np.allclose(bottom,ms,rtol=0,atol=1e-8), 'STACK_DOES_NOT_REBUILD_MEASURED_INTERVAL')
        stats[label] = {'n':len(ms), 'median_ms':float(np.median(ms)), 'min_ms':min(ms), 'max_ms':max(ms)}
        ax.text(.99,.94,f'Median {stats[label]["median_ms"]:.1f} ms',ha='right',va='top',
                transform=ax.transAxes,fontsize=9,color=GRAY)
        ticks = range(0,len(subset),max(1,len(subset)//11))
        ax.set_xticks(list(ticks),[str(subset[j]['frame_id']) for j in ticks])
    fig.legend(handles=[Patch(color=c,label=labels[k]) for k,c in colors.items()],
               loc='lower center',bbox_to_anchor=(.54,.046),ncol=4,fontsize=8.5)
    fig.text(.12,.015,'Simulation age at use is recorded independently and excluded from these wall-clock bars.',
             fontsize=8.5,color=GRAY)
    numbers = {
        'identities': data['identities'], 'clock_domain':SOURCE_CLOCK,
        'unit': 'ms', 'completed_exposures': [
            {k:v for k,v in r.items() if k != 'predictions'} for r in completed
        ], 'incomplete_exposures_separate': [r['exposure_uid'] for r in data['exposures'] if not r['consumer_completed']],
        'summary': stats, 'YOLO_not_scheduled_duration_value': None,
        'scope': 'Formal worker exposures only; initialization, warmup and preflight excluded',
    }
    return write_figure(args,fig,'figure_04_lockstep_latency',title,numbers,data['sources'],
                        data['identities'],'Real monotonic formal-run stage timing; separate from simulation age and hardware latency')


def static_pair(args):
    root = args.release
    matrix = root/'diagnostics/matrix.csv'
    comparison = root/'diagnostics/paired_comparisons.json'
    prediction = root/'diagnostics/prediction/prediction_index.jsonl'
    if not all(p.is_file() for p in (matrix, comparison, prediction)):
        return None
    pair = [p for p in read(comparison) if p['cell_a']=='D0__A' and p['cell_b']=='D0__D']
    require(len(pair)==1 and all(pair[0][k] for k in ('depth_exact','projection_mask_exact','visibility_mask_exact')),
            'STATIC_D0_EXACT_PAIR_MISSING')
    indexes = {r['cell_id']:r for r in read_jsonl(prediction)}
    scores = {r['cell_id']:r for r in read_csv(matrix)}
    a, b = (indexes[k] for k in ('D0__A','D0__D'))
    require(a['captured_state']['sha256'] == b['captured_state']['sha256'] and
            a['camera_pose'] == b['camera_pose'] and a['source_step'] == b['source_step'] and
            a['rgb']['sha256'] != b['rgb']['sha256'], 'STATIC_PAIR_STATE_OR_RGB_IDENTITY')
    assets = [saved_item(root,r['rgb']) for r in (a,b)]
    mask = saved_item(root,b['predicted_mask']) if b['predicted_mask'] else None
    labels = ['A · current gray / alpha 0.35', 'D · historical black / alpha 1']
    ids = {
        'state_id': 'D0', 'source_step': a['source_step'],
        'physical_source_group_id': a['source_group_id'], 'physical_model_sha256': a['model_sha256'],
        'appearance_config_sha256': [r['appearance_config_sha256'] for r in (a,b)],
        'exposure_ids': [a['exposure_id'],b['exposure_id']],
    }
    summary = [
        {'detection_status': r['detection_status'],
         'confidence': float(r['confidence']) if r['confidence'] else None,
         'mask_iou':float(r['mask_iou']) if r['mask_iou'] else None} for r in (scores['D0__A'],scores['D0__D'])
    ]
    return {'inputs':[matrix,comparison,prediction,*assets]+([mask] if mask else []),
            'rgb_assets':assets, 'mask':mask, 'labels':labels, 'ids':ids, 'summary':summary,
            'pair_record':pair[0], 'subtitle':'D0 · source step 228 · 0.456 s · zero-step diagnostics',
            'scope':'Same restored physical state and wrist camera; both worktop RGB and alpha differ',
            'rgba':[a['rgba'],b['rgba']]}


def physical_pairs(args, dynamic):
    root = args.release
    lineage = root/'evidence/pilot02/matched_samples/lineage.json'
    comparison = root/'results/gray_black_exposure_comparison.csv'
    receipt = root/'results/gray_black_comparison.json'
    if dynamic is None or not all(p.is_file() for p in (lineage, comparison, receipt)):
        return None
    copy_records = read(lineage)
    compared = {int(row['source_step']):row for row in read_csv(comparison)}
    run = root/'raw/physical/vision'
    historical = root/'evidence/pilot02/frames.jsonl'
    current = run/'frames.jsonl'
    detector_path = run/'detections.jsonl'
    trackers = run/'tracking_q1.jsonl'
    gray = {r['frame_id']:r for r in read_jsonl(historical)}
    black = {r['frame_id']:r for r in read_jsonl(current)}
    scheduled = {r['frame_id']:r for r in read_jsonl(detector_path)}
    v1 = {r['frame_id']:r for r in read_jsonl(trackers) if r['method']=='V1'}
    selected = copy_records['selected_same_state_exposure_pairs']
    exact_keys = ('same_state_appearance_pair','capture_state_sha_equal','depth_npy_sha_equal',
                  'time_equal_bitwise','camera_pose_equal')
    inputs = [lineage,comparison,receipt,historical,current,detector_path,trackers,*dynamic['sources']]
    by_uid = {r['exposure_uid']:r for r in dynamic['exposures']}
    panel_data = []
    archived_graph = {r['path']:r for r in copy_records['files']}
    for row in selected:
        step = int(row['source_step'])
        require(row == compared[step] and all(row[k]=='True' for k in exact_keys),
                'PHYSICAL_PAIR_NOT_EXACTLY_MATCHED')
        g_id,b_id = int(row['gray_frame']),int(row['black_frame'])
        g,b = gray[g_id],black[b_id]
        require(g['source_step'] == b['source_step'] == step and g['camera_pose'] == b['camera_pose'] and
                g['capture_state_sha256'] == b['capture_state_sha256'], 'PAIRED_FRAME_IDENTITY_MISMATCH')
        p1 = f'evidence/pilot02/matched_samples/{g["rgb_path"]}'
        p2 = f'raw/physical/vision/{b["rgb_path"]}'
        d1 = f'evidence/pilot02/matched_samples/{g["depth_path"]}'
        d2 = f'raw/physical/vision/{b["depth_path"]}'
        require(g['rgb_sha256'] == archived_graph[p1]['sha256'] and
                g['depth_sha256'] == archived_graph[d1]['sha256'] == b['depth_sha256'],
                'PAIRED_GRAYSCALE_SOURCE_HASH_MISMATCH')
        paths = [
            saved_item(root,{'path': path,'sha256': record[digest_field]}) for path, record, digest_field in
            ((p1,g,'rgb_sha256'),(p2,b,'rgb_sha256'),(d1,g,'depth_sha256'),(d2,b,'depth_sha256'))
        ]
        exposure = by_uid[b['frame_uid']]
        if b['accepted_detector_anchor']:
            ref = scheduled[b_id]['mask']
            quality = exposure['predictions']['V1']['detector_IoU']
            text = f'Frozen YOLO anchor   ·   offline IoU {quality:.3f}' if quality is not None else 'Frozen YOLO anchor'
        else:
            ref = v1[b_id]['mask']
            quality = exposure['predictions']['V1']['mask_IoU']
            text = f'V1 tracker update   ·   offline IoU {quality:.3f}' if quality is not None else 'V1 tracker observation'
        mask = saved_item(run,ref) if ref else None
        panel_data.append({
            'source_step':step, 'time_s':b['source_time_s'], 'phase':b['phase'],
            'exposure_ids':[g['frame_uid'],b['frame_uid']], 'raw_rgb':paths[:2], 'depth':paths[2:],
            'mask':mask, 'status':[
                'YOLO scheduled, no detection' if g['detection_scheduled'] else 'YOLO not scheduled',text
            ],
            'track_source': 'YOLO detector' if b['accepted_detector_anchor'] else 'V1 tracker',
            'mask_IoU':quality, 'physical_pair_receipt':row,
        })
        inputs += paths + ([mask] if mask else [])
    require(len(panel_data)==2 and {panel['phase'] for panel in panel_data}=={'initial_observe','motion'},
            'EXPECTED_INITIAL_AND_MOVING_MATCHED_PAIR')
    d = dynamic['identities']
    return panel_data, inputs, {
        **d, 'exposure_ids':[key for r in panel_data for key in r['exposure_ids']],
        'appearance_config_sha256': {'black':d['appearance_config_sha256'],
                                     'gray_not_parameterized':None},
        'gray_effective_render_sha256':sha(root/'configs/effective_render_config.json'),
    }


def make_physical_pairs(args, matched):
    pair_data, inputs, ids = matched
    title = 'Matched wrist exposures at initialization and in motion'
    fig, axes = plt.subplots(2,2,figsize=(10.8,8.9))
    fig.subplots_adjust(top=.83,bottom=.09,left=.06,right=.94,wspace=.07,hspace=.23)
    fig.text(.06,.958,title,fontsize=18,weight='bold')
    fig.text(.06,.915,'Gray PILOT-02 and black APPEARANCE-01  |  actual lockstep runs  |  simulation-derived',
             fontsize=10,color=GRAY)
    for i, panel in enumerate(pair_data):
        for j, (ax, path) in enumerate(zip(axes[i],panel['raw_rgb'])):
            with Image.open(path) as im:
                rgb = np.array(im.convert('RGB'))
            ax.imshow(rgb,interpolation='none')
            labels = ('PILOT-02 · gray, alpha 0.35','APPEARANCE-01 · black, alpha 1')
            ax.set_title(labels[j] if i==0 else '',loc='left',fontsize=10.5,pad=8)
            if j==1 and panel['mask'] is not None:
                m = np.load(panel['mask'],allow_pickle=False)
                require(m.dtype==np.bool_ and m.shape==rgb.shape[:2],'PAIR_MASK_LAYOUT_MISMATCH')
                ax.contour(m,levels=[.5],linewidths=[.9],colors=['#89efd6'])
            ax.set_axis_off()
            ax.text(0,-.055,panel['status'][j],transform=ax.transAxes,fontsize=8.3,color=GRAY)
        ax=axes[i,0]
        label='Start' if i==0 else 'Motion'
        ax.text(.02,.96,f'{label}  ·  source step {panel["source_step"]}  ·  {panel["time_s"]:.3f} s',
                transform=ax.transAxes,fontsize=9,va='top',color='white',
                bbox={'facecolor':'#162139','alpha':.83,'edgecolor':'none','pad':3})
    fig.text(.06,.028,'Image pairs share the captured full state, camera pose and RGB-D exposure step. '
             'Green contours are operational predictions.',fontsize=8.4,color=GRAY)
    numbers = {'identities':ids,'pairs':[
        {**{k:v for k,v in r.items() if k not in ('raw_rgb','depth','mask')},
         'raw_rgb':records(args.release,r['raw_rgb']), 'depth':records(args.release,r['depth']),
         'mask':records(args.release,[r['mask']]) if r['mask'] else None} for r in pair_data
    ]}
    inputs.append(args.release/'configs/effective_render_config.json')
    return write_figure(args,fig,'figure_05_matched_wrist_appearance',title,numbers,inputs,ids,
                        'Two exact-state actual exposure pairs comparing PILOT-02 gray and APPEARANCE-01 opaque black')


def make_pair(args, pair):
    title = 'Same wrist state under two worktop appearances'
    fig, axes = plt.subplots(1,2,figsize=(10.8,5.7))
    fig.subplots_adjust(top=.81,bottom=.11,left=.06,right=.96,wspace=.065)
    fig.text(.06,.95,title,fontsize=19,weight='bold')
    fig.text(.06,.901,pair['subtitle'],fontsize=10,color=GRAY)
    for i, (ax, path, label, result) in enumerate(zip(axes,pair['rgb_assets'],pair['labels'],pair['summary'])):
        with Image.open(path) as im:
            rgb = np.array(im.convert('RGB'))
        ax.imshow(rgb,interpolation='none')
        ax.set_title(label,loc='left',fontsize=11,pad=8)
        ax.set_axis_off()
        if i==1 and pair['mask'] is not None:
            mask = np.load(pair['mask'],allow_pickle=False)
            require(mask.dtype==np.bool_ and mask.shape==rgb.shape[:2],'PAIR_MASK_LAYOUT_MISMATCH')
            ax.contour(mask,levels=[.5],linewidths=[.9],colors=['#89efd6'])
        if result['confidence'] is None:
            text = 'No accepted prediction'
        elif result['mask_iou'] is not None:
            text = f'YOLO confidence {result["confidence"]:.3f}   ·   offline IoU {result["mask_iou"]:.3f}'
        else:
            text = f'YOLO confidence {result["confidence"]:.3f}'
        ax.text(0,-.06,text,transform=ax.transAxes,fontsize=8.7,color=GRAY)
    fig.text(.06,.032,'Full wrist RGB  ·  green contour shows the frozen detector output  ·  simulation-derived',
             fontsize=8.7,color=GRAY)
    numbers = {'identities':pair['ids'], 'labels':pair['labels'], 'rgba':pair['rgba'],
               'detector_results':pair['summary'], 'same_state_pair_evidence':pair['pair_record'],
               'raw_frames': records(args.release,pair['rgb_assets']),
               'overlay': records(args.release,[pair['mask']]) if pair['mask'] else None}
    return write_figure(args,fig,'figure_05_matched_wrist_appearance',title,numbers,pair['inputs'],
                        pair['ids'],pair['scope'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release',type=Path,required=True)
    parser.add_argument('--output',type=Path,help='Separate reproduction destination for the figure files')
    parser.add_argument('--pair-only',action='store_true',help='Rebuild only the static matched-state panel')
    args = parser.parse_args()
    args.release = args.release.resolve(strict=True)
    args.output = args.output.resolve() if args.output else args.release/'figures'
    args.command_flags = ['--pair-only'] if args.pair_only else []
    args.output.mkdir(parents=True,exist_ok=True)
    arm_style()
    dynamic, absent = (None,'PAIR_ONLY_REQUESTED') if args.pair_only else dynamic_data(args)
    figures = []
    if dynamic:
        figures.append(make_timeline(args,dynamic))
        latency = make_latency(args,dynamic)
        if latency:
            figures.append(latency)
    physical_pair = physical_pairs(args,dynamic)
    static_wrist_pair = static_pair(args) if not physical_pair else None
    if physical_pair:
        figures.append(make_physical_pairs(args,physical_pair))
    elif static_wrist_pair:
        figures.append(make_pair(args,static_wrist_pair))
    matched_status = 'ACTUAL_GRAY_BLACK_PAIRS' if physical_pair else (
        'STATIC_D0_PAIR' if static_wrist_pair else 'STATIC_D0_PAIR_UNAVAILABLE')
    manifest = {
        'schema': 1, 'experiment_version':args.release.name, 'simulation_derived':True,
        'dynamic_figure_status': 'BUILT_FROM_CLOSED_PHYSICAL_RUN' if dynamic else absent,
        'matched_example_status': matched_status,
        'figures':figures,
    }
    preserve(args.output/'dynamic_figure_manifest.json',manifest)
    print(json.dumps({'figure_ids':[item['figure_id'] for item in figures],
                      'dynamic_figure_status':manifest['dynamic_figure_status']},ensure_ascii=False))


if __name__ == '__main__':
    main()
