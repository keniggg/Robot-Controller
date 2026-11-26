"""Causal RGB-D replay, independent supervision and paired quality-gate scoring."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
from statistics import median
import sys
import time


METHODS = ('V1', 'V2')
BRANCHES = ('native', 'assumed_detector_delivery_gap')
POLICIES = {'Q0': 'q0_state', 'Q-age': 'q_age_state', 'Q1': 'q1_state'}
IDENTITY_FIELDS = ('rollout_id', 'trajectory_family_id', 'initialization_group_id',
                   'parent_snapshot_id', 'physical_source_group_id', 'object_instance_id')


def require(cond, reason):
    if not cond:
        raise RuntimeError(reason)


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line.strip()]


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for data in iter(lambda: handle.read(1024 * 1024), b''):
            h.update(data)
    return h.hexdigest()


def write(path, value):
    with path.open('x', encoding='utf-8') as handle:
        json.dump(value, handle, ensure_ascii=False, allow_nan=False, indent=2)
        handle.write('\n')


def dump_rows(path, values):
    with path.open('x', encoding='utf-8') as handle:
        for value in values:
            handle.write(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n')


def write_csv(path, values, columns):
    with path.open('x', encoding='utf-8-sig', newline='') as handle:
        sink = csv.DictWriter(handle, columns)
        sink.writeheader()
        sink.writerows({field: row.get(field) for field in columns} for row in values)


def ref(root, path):
    return {'path': path.relative_to(root).as_posix(), 'sha256': digest(path)}


def lock(root, identity):
    path = (root / identity['path']).resolve(strict=True)
    require(root in path.parents and digest(path) == identity['sha256'], 'UNVERIFIED_ARCHIVE_INPUT ' + str(path))
    return path


def array(np, root, identity):
    return np.load(lock(root, identity), allow_pickle=False) if identity is not None else None


def store_array(np, root, path, values):
    if values is None or not values.any():
        return None
    require(values.dtype == np.bool_ and values.ndim == 2, 'MASK_LAYOUT')
    with path.open('xb') as f:
        np.save(f, values, allow_pickle=False)
    return ref(root, path)


def resolve_action(root, name):
    path = root/'configs'/f'{name}.json'
    protocol = read(path)
    gap = protocol['delivery_gap']
    start, stop = gap['start_source_step'], gap['end_source_step_exclusive']
    require(type(start) is int and type(stop) is int and 228 < start and stop - start == 500,
            'DELIVERY_GAP_NOT_FROZEN_500_SOURCE_STEPS')
    return path, protocol, start, stop


def identities(config, worker, scenario):
    fields = config.get('identities', config)
    defaults = dict(rollout_id=worker['run_id'], trajectory_family_id=scenario,
                    initialization_group_id=worker['source_group_id'],
                    parent_snapshot_id=worker['source_snapshot']['sha256'],
                    physical_source_group_id=worker['source_group_id'], object_instance_id='CARTON_REAL_001_PROXY')
    actual = {name: fields.get(name, defaults[name]) for name in IDENTITY_FIELDS}
    require(actual['rollout_id'] == worker['run_id'], 'ROLLOUT_IDENTITY_MISMATCH')
    return actual


def vision_adapter(root):
    source = root/'source/worktree/simulation_validation/observation_pilot_vision.py'
    spec = importlib.util.spec_from_file_location('quality_trajectory_vision_adapter', str(source))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    config_path = root/'configs/observation_vision.json'
    config = module.prepare_vision_runtime(config_path)
    return module, config


def read_run(root, scenario):
    run = root/'runs'/scenario
    worker = read(run/'observation_result.json')
    isolation = read(run/'isolation_result.json')
    contained = not any(isolation[k] for k in ('source_changed','import_violations','boundary_attempts'))
    if not isolation['passed']:
        # A sealed original worker stop with a scientific failure may still leave valid earlier exposures.
        sandbox, seccomp = isolation.get('sandbox'), isolation.get('seccomp')
        clean_child_stop = (isolation['returncode'] == 1 and worker.get('runtime_exception') is not None and
                            isolation['imported_source_audits'] and sandbox and sandbox['private_namespace_verified']
                            and seccomp and seccomp['installed'] and not seccomp['network_syscalls_permitted'])
        require(clean_child_stop,'PHYSICAL_ABORT_NOT_SEALED')
    require(contained,'PHYSICAL_RUN_ISOLATION_FAILED')
    vision = run/'vision'
    frames_path = vision/'frames.jsonl'
    if not frames_path.is_file():
        require(worker['complete_visual_capture_calls'] == 0, 'COMPLETED_FRAME_LEDGER_MISSING')
        return worker, vision, [], {}, []
    frames = rows(frames_path)
    detections = rows(vision/'detections.jsonl')
    require(len(frames) == len(detections), 'FRAME_DETECTION_COUNT_MISMATCH')
    usable, excluded = [], []
    prior_wall, prior_step = -1, -1
    by_id = {}
    for index, (frame, detection) in enumerate(zip(frames, detections)):
        fid = frame['frame_id']
        require(fid == index and detection['frame_id'] == index and
                detection['frame_uid'] == frame['frame_uid'] == f"{worker['run_id']}:RUN:{index}" and
                frame['run_id'] == worker['run_id'] and frame['formal_run_exposure'] is True,
                'INVALID_FORMAL_EXPOSURE_IDENTITY')
        if not frame['consumer_completed']:
            excluded.append(frame)
            continue
        require(not excluded and frame['regular_sample'] and not frame['frame_dropped'],
                'NONTERMINAL_OR_NONREGULAR_MISSING_EXPOSURE')
        require(prior_wall < frame['capture_started_ns'] < frame['capture_complete_ns'] <=
                frame['published_ns'] <= frame['received_ns'] <= frame['used_ns'] <= frame['processing_completed_ns'] and
                prior_step < frame['source_step'] <= frame['delivery_step'] and
                frame['source_time_s'] <= frame['delivery_time_s'], 'NONCAUSAL_SENSOR_TIMESTAMPS')
        if frame['detection_scheduled']:
            require(frame['capture_complete_ns'] <= frame['inference_started_ns'] <=
                    frame['inference_complete_ns'] <= frame['published_ns'], 'NONCAUSAL_INFERENCE_TIMESTAMPS')
        else:
            require(detection['status'] == 'not_scheduled', 'DETECTOR_WITHOUT_DISPATCH')
        require(frame['accepted_detector_anchor'] == detection['accepted_detector_anchor'] and
                frame['detection_status'] == detection['status'] and
                detection['input_sha256'] == frame['rgb_sha256'], 'DETECTION_FRAME_RECEIPT_MISMATCH')
        prior_wall, prior_step = frame['processing_completed_ns'], frame['source_step']
        usable.append(frame)
        by_id[fid] = detection
    require(len(usable) == worker['complete_visual_capture_calls'] and len(excluded) <= 1,
            'FORMAL_EXPOSURE_COUNT_MISMATCH')
    return worker, vision, usable, by_id, excluded


def meta_for(frame, delivers, scheduled):
    keys = ('run_id','frame_id','source_step','source_time_s','regular_sample','camera_id',
            'camera_numeric_id','camera_intrinsics','camera_pose','delivery_step','delivery_time_s')
    return {**{key: frame[key] for key in keys}, 'accepted_detector_anchor': delivers,
            'prediction_valid': delivers, 'detection_scheduled': scheduled}


def replay(root, scenario, out):
    path, protocol, start, stop = resolve_action(root, scenario)
    freeze = read(root/'configs/experiment_protocol.json')
    require(freeze['scenarios'][scenario]['status'] == 'ADMITTED' and
            lock(root, freeze['scenarios'][scenario]['policy']) == path and
            freeze['scenarios'][scenario]['gap'] == protocol['delivery_gap'],
            'ANALYSIS_NOT_LINKED_TO_FROZEN_PROTOCOL')
    worker, vision, frames, detections, excluded = read_run(root, scenario)
    provenance = identities(protocol, worker, scenario)
    adapter, config = vision_adapter(root)
    frozen = config['dependencies']
    tracker = adapter.load_frozen('quality_trajectory_frozen_tracker', frozen['tracker'])
    gate = adapter.load_frozen('quality_trajectory_frozen_gate', frozen['quality'])
    track_config, gate_config = (read(Path(frozen[key]['path'])) for key in ('tracker_config','quality_config'))
    require(all(digest(Path(frozen[key]['path'])) == frozen[key]['sha256']
                for key in ('tracker_config','quality_config','opencv_init','numpy_init')), 'FROZEN_POLICY_CONFIG_IDENTITY')
    import cv2
    import numpy as np
    require(cv2.__version__ == config['detector_provenance']['opencv_version'], 'FROZEN_OPENCV_VERSION_MISMATCH')
    if frames:
        require(frames[0]['source_step'] < start, 'GAP_OVERLAPS_INITIAL_EXPOSURE')
    source = {key: ref(root, vision/key) for key in ('frames.jsonl','detections.jsonl','tracking_q1.jsonl')
              if (vision/key).is_file()}
    old = {(row['frame_id'],row['method']):row for row in rows(vision/'tracking_q1.jsonl')} if frames else {}
    require(len(old) == len(frames)*len(METHODS), 'ON_PROCESS_TRACKER_LEDGER_COUNT')
    branch_results, differences = {}, []
    for branch in BRANCHES:
        begin = time.monotonic_ns()
        target = out/'branches'/branch
        target.mkdir(parents=True)
        masks = target/'masks'
        masks.mkdir()
        # New sequential tracker per branch keeps the archived OpenCV RNG reset contract.
        suite, quality = tracker.TrackerSuite(track_config), gate.Gate(gate_config)
        candidates, deliveries = [], []
        first_anchor = None
        for frame in frames:
            i = frame['frame_id']
            det = detections[i]
            in_gap = branch != 'native' and start <= frame['source_step'] < stop
            scheduled = bool(frame['detection_scheduled'] and not in_gap)
            accepted = bool(det['accepted_detector_anchor'] and not in_gap)
            if branch != 'native' and frame['source_step'] >= stop and accepted:
                require(frame['source_step'] >= stop and scheduled and det['frame_id'] == i,
                        'STALE_OR_UNSCHEDULED_POST_WINDOW_DETECTION')
            status = ('assumed_delivery_gap_suppressed' if in_gap and frame['detection_scheduled']
                      else 'not_scheduled' if in_gap else det['status'])
            observed = dict(frame_uid=frame['frame_uid'], frame_id=i, source_step=frame['source_step'],
                observation_branch_id=branch, scheduled_in_native=frame['detection_scheduled'],
                detector_message_state=status, branch_detector_scheduled=scheduled,
                branch_anchor_accepted=accepted, delivery_gap_active=in_gap,
                native_detection_used_as_input=not in_gap and scheduled,
                planned_gap_interval=start<=frame['source_step']<stop)
            rgb_path = lock(vision, {'path':frame['rgb_path'],'sha256':frame['rgb_sha256']})
            rgb = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
            depth, support = (array(np, vision, {'path':frame[name+'_path'],'sha256':frame[name+'_sha256']})
                              for name in ('depth','support'))
            # Do not load/copy a masked detector's class, score, box or raster into replay state.
            det_mask = array(np, vision, det['mask']) if accepted else None
            require(not accepted or det_mask is not None, 'ACCEPTED_DETECTOR_MASK_MISSING')
            if accepted and first_anchor is None:
                first_anchor = frame['source_step']
            meta = meta_for(frame, accepted, scheduled)
            observations = suite.step(meta, rgb, depth, support, det_mask)
            for method in METHODS:
                record, mask = observations[method]
                record.update(is_new_observation=record['visual_quality_status'] in ('tracker_update','detector_seed')
                              and record['visual_valid'], evidence_kind=('tracker' if record['tracker_valid'] else
                                                                        'detector' if record['detector_valid'] else None))
                decisions, outside = quality.step(method, record, meta, rgb, depth, support, mask)
                filtered = suite.rejected_proposals[method]
                record = {**record, **decisions}
                if branch == 'native':
                    archived = old[(i,method)]
                    delta = [key for key,value in record.items() if archived.get(key) != value]
                    for label, values in (('mask',mask),('rejected_proposal',filtered),
                                          ('outside_support',outside if outside.any() else None)):
                        old_array = array(np, vision, archived[label])
                        if (old_array is None) != (values is None) or (
                                values is not None and not np.array_equal(old_array, values)):
                            delta.append(label)
                    if delta:
                        differences.append({'frame_uid':frame['frame_uid'],'method':method,'fields':delta})
                label = f'{i:06d}_{method}'
                record.update(**provenance, **observed, scenario=scenario, phase=frame['phase'],
                              rgbd_age_at_use_sim_s=frame['observation_age_at_use_sim_s'], has_initialization=first_anchor is not None,
                              raw_rgb_sha256=frame['rgb_sha256'], raw_depth_sha256=frame['depth_sha256'],
                              candidate_mask=store_array(np, root, masks/f'{label}.npy', mask),
                              tracker_rejected_proposal=store_array(np, root, masks/f'{label}_tracker_rejected.npy', filtered),
                              outside_support_mask=store_array(np, root, masks/f'{label}_outside.npy', outside))
                candidates.append(record)
            deliveries.append(observed)
        cand_path, del_path = target/'candidate_rows.jsonl', target/'delivery_rows.jsonl'
        dump_rows(cand_path, candidates)
        dump_rows(del_path, deliveries)
        branch_results[branch] = dict(candidates=ref(root,cand_path), deliveries=ref(root,del_path),
            frame_count=len(deliveries), tracker_rows=len(candidates), first_anchor_source_step=first_anchor,
            raw_delivery_schedule_preserved=branch == 'native',
            admitted_anchors=sum(x['branch_anchor_accepted'] for x in deliveries),
            masked_scheduled_messages=sum(x['detector_message_state']=='assumed_delivery_gap_suppressed' for x in deliveries),
            replay_wall_s=(time.monotonic_ns()-begin)/1e9)
    seal = dict(status='PASS' if frames and not (differences or excluded) else 'PARTIAL',
                scenario=scenario, **provenance, visual_frames=len(frames), raw_run_frame_rows=len(frames)+len(excluded),
                terminal_exposures_excluded=[{key:f.get(key) for key in ('frame_uid','source_step','source_time_s',
                    'terminal_reason','detection_status','consumer_completed')} for f in excluded],
                ordered_online_sources=source, protocol=ref(root,path),
                preregistration=ref(root,root/'configs/experiment_protocol.json'),
                installed_algorithm_sha256={k:frozen[k]['sha256'] for k in ('tracker','tracker_config','quality','quality_config')},
                native_exact_reconciliation=not differences, native_differences=differences,
                branches=branch_results, start_source_step=start, end_source_step_exclusive=stop,
                supervision_loaded=False, replays_used_new_yolo=0, new_mj_steps=0)
    write(out/'prediction_seal.json', seal)
    print(json.dumps({k:seal[k] for k in ('status','scenario','visual_frames','native_exact_reconciliation','branches')}),
          flush=True)


def supervision(root, scenario, out):
    worker, vision, frames, _, _ = read_run(root, scenario)
    path, _, _, _ = resolve_action(root, scenario)
    require(frames, 'NO_COMPLETED_FRAMES_FOR_SUPERVISION')
    seal_path = root/'replays'/scenario/'prediction_seal.json'
    seal = read(seal_path)
    require(seal['visual_frames'] == len(frames) and lock(root,seal['protocol']) == path and
            lock(root,seal['preregistration']) == root/'configs/experiment_protocol.json' and
            seal['supervision_loaded'] is False and tuple(seal['branches']) == BRANCHES,
            'CAUSAL_PREDICTIONS_NOT_SEALED')
    # The renderer never ingests a predicted raster or a gate decision. Hash only the sealed indices.
    for entry in seal['branches'].values():
        for key in ('candidates','deliveries'):
            lock(root,entry[key])
    for entry in seal['ordered_online_sources'].values():
        lock(root,entry)
    adapter, config = vision_adapter(root)
    import cv2
    import mujoco as mj
    import numpy as np
    from simulation_validation.appearance_support import WorktopAppearance
    renderer_source = config['dependencies']['renderer']
    renderer = adapter.load_frozen('quality_trajectory_supervision_renderer', renderer_source)
    model = root/'models/frozen_scene/model.xml'
    require(digest(model) == config['model_sha256'], 'SUPERVISION_MODEL_IDENTITY')
    m = mj.MjModel.from_xml_path(str(model))
    d = mj.MjData(m)
    camera = renderer.Capture(mj,m,d,cv2)
    appearance = WorktopAppearance(camera, root/'configs/appearances/D.json',model,renderer_source['path'])
    physical_trace = {r['source_step']:r for r in rows(vision.parent/'trajectory.jsonl')}
    out_index = out/'supervision'
    (out_index/'visible').mkdir(parents=True)
    (out_index/'projected').mkdir()
    generated = []
    try:
        for frame in frames:
            frame_id = frame['frame_id']
            trace = physical_trace[frame['source_step']]
            require(trace['simulation_time_s']==frame['source_time_s'], 'SUPERVISION_TRACE_TIME_MISMATCH')
            require(all(frame['appearance'][k] == appearance.identity[k] for k in ('config_sha256','condition_id',
                        'physical_model_sha256','visual_model_source_sha256','renderer_sha256','requested_rgba'))
                    and frame['appearance']['scene_worktop_rgba']==appearance.expected,
                    'SUPERVISION_RENDER_APPEARANCE_MISMATCH')
            snapshot = array(np,vision,{'path':frame['capture_state_path'],'sha256':frame['capture_state_sha256']})
            mj.mj_setState(m,d,snapshot,mj.mjtState.mjSTATE_INTEGRATION)
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            mj.mj_camlight(m,d)
            appearance.before_render()
            rebuilt_rgb, rebuilt_depth, _, projected, visible, meta = camera.capture()
            # Empty truth masks still represent assessed absence and are persisted with identity.
            paths = {}
            for kind, values in (('visible',visible),('projected',projected)):
                raster = out_index/kind/f'{frame_id:06d}.npy'
                with raster.open('xb') as f:
                    np.save(f, values, allow_pickle=False)
                paths[kind+'_mask'] = ref(out,raster)
            raw_rgb = cv2.imread(str(lock(vision,{'path':frame['rgb_path'],'sha256':frame['rgb_sha256']})),cv2.IMREAD_COLOR)
            raw_depth = array(np,vision,{'path':frame['depth_path'],'sha256':frame['depth_sha256']})
            eq_rgb = np.array_equal(cv2.cvtColor(rebuilt_rgb,cv2.COLOR_RGB2BGR),raw_rgb)
            eq_depth = np.array_equal(rebuilt_depth,raw_depth,equal_nan=True)
            generated.append(dict(run_id=worker['run_id'], frame_id=frame_id, frame_uid=frame['frame_uid'],
                source_step=frame['source_step'], sim_time_s=frame['source_time_s'], **meta,
                recorded_robot_target_contact=trace['actual_robot_target_contact'],
                recorded_active_support=trace['active_support'], **paths,
                rgb_matches_online=eq_rgb, depth_matches_online=eq_depth,
                appearance_config_sha256=appearance.identity['config_sha256'],
                snapshot_sha256=frame['capture_state_sha256']))
    finally:
        camera.close()
    index = out_index/'frames.jsonl'
    dump_rows(index, generated)
    result = dict(status='SUPERVISION_GENERATED',scenario=scenario,exposures=len(generated),new_integrations=0,
                  prediction_seal=ref(root,seal_path),index=ref(root,index),
                  matched_online_rgb_frames=sum(f['rgb_matches_online'] for f in generated),
                  matched_online_depth_frames=sum(f['depth_matches_online'] for f in generated),
                  predictor_or_quality_truth_reads=0,mask_input_used_for_truth=False)
    write(out/'supervision_summary.json',result)
    print(json.dumps(result), flush=True)


def classify(row):
    if not row['truth_evaluable']:
        return 'UNEVALUABLE'
    if not row['has_initialization']:
        return 'NO_INITIALIZATION'
    if row['iou'] is None:
        return 'NO_CANDIDATE'
    return 'GOOD_CANDIDATE' if row['iou'] >= 0.50 else 'BAD_CANDIDATE'


def coverage_rows(group, key, predicate):
    count = sum(predicate(x) for x in group)
    secs = sum(x['held_span_s'] for x in group if predicate(x))
    return {f'{key}_frames':count, f'{key}_s':round(secs,9)}


def intervals(group, include, name):
    previous = False
    for row in group:
        active = include(row)
        if active and not previous:
            episode = dict(event=name, start_step=row['source_step'],
                           start_sim_s=row['source_time_s'], end_sim_s=row['held_end_s'],
                           first_frame_uid=row['frame_uid'], last_frame_uid=row['frame_uid'],
                           exposures=0)
        if active:
            episode['end_sim_s'] = row['held_end_s']
            episode['last_frame_uid'] = row['frame_uid']
            episode['exposures'] += 1
        if previous and not active:
            episode['duration_s'] = round(episode['end_sim_s']-episode['start_sim_s'],9)
            yield episode
        previous = active
    if previous:
        episode['duration_s'] = round(episode['end_sim_s']-episode['start_sim_s'],9)
        yield episode


def timing_ms(frames, scheduled, from_key, to_key):
    values = [(f[to_key]-f[from_key])/1e6 for f in frames if
              f['detection_scheduled'] == scheduled and f.get(from_key) is not None and f.get(to_key) is not None]
    if not values:
        return dict(n=0, min=None, median=None, p95=None, max=None)
    return dict(n=len(values), min=min(values), median=median(values),
                p95=sorted(values)[math.ceil(.95*len(values))-1], max=max(values))


def lookup_event(group, predicate):
    found = next((row for row in group if predicate(row)),None)
    return {k:found[k] for k in ('frame_uid','source_step','source_time_s','delivery_step','delivery_time_s')} if found else None


def phase_motion_geometry(scenario, frames, truth, extent):
    subset = [t for t in truth if t['rgb_matches_online'] and t['depth_matches_online']]
    clipped = next((x for x in subset if x['fov_truncated'] and x['visible_area_px']>0),None)
    return_first = next((x for x in subset if clipped and x['source_step'] > clipped['source_step']
                         and not x['fov_truncated'] and x['visible_area_px']>0),None)
    coverage = [x['fov_coverage'] for x in subset if x['fov_coverage'] is not None]
    unquantified = [{k:x.get(k) for k in ('frame_uid','source_step','fov_method','fov_wide_crop_mismatch_px')}
                    for x in subset if x['fov_coverage'] is None]
    return dict(scenario=scenario, complete_runtime_exposures=len(frames), supervision_evaluated=len(subset),
                source_step_range=[frames[0]['source_step'],extent] if frames else None,
                formal_exposure_span_s=round(frames[-1]['source_time_s']-frames[0]['source_time_s'],9) if frames else 0,
                visible_exposures=sum(t['visible_area_px']>0 for t in subset),
                clipped_visible_exposures=sum(t['fov_truncated'] and t['visible_area_px']>0 for t in subset),
                fully_not_visible_exposures=sum(not t['visible_area_px'] for t in subset),
                fov_coverage_min=min(coverage,default=None), fov_coverage_quantified_exposures=len(coverage),
                fov_coverage_unquantified_exposures=len(unquantified), fov_coverage_unquantified=unquantified,
                first_partial_clip={k:clipped[k] for k in ('frame_uid','source_step','sim_time_s')} if clipped else None,
                first_fully_returned={k:return_first[k] for k in ('frame_uid','source_step','sim_time_s')} if return_first else None)


def score_vision(root, scenario):
    worker, vision, frames, detections, excluded = read_run(root, scenario)
    truth_dir = root/'supervision'/scenario
    sup_receipt = read(truth_dir/'supervision_summary.json')
    sup = rows(lock(root,sup_receipt['index']))
    seal = read(lock(root, sup_receipt['prediction_seal']))
    require(len(frames) == len(sup) and seal['scenario'] == scenario, 'SCORING_SUPERVISION_COUNT_MISMATCH')
    vision_adapter(root)
    import numpy as np
    source = {x['frame_id']:x for x in frames}
    independent = {x['frame_id']:x for x in sup}
    true_map = {fid:array(np, truth_dir, t['visible_mask']) for fid,t in independent.items()}
    trajectory_path = vision.parent/'trajectory.jsonl'
    require(digest(trajectory_path)==worker['trajectory']['sha256'],'SCORING_PHYSICAL_TRACE_CHANGED')
    physical=rows(trajectory_path)
    require(all(b['source_step']==a['source_step']+1 for a,b in zip(physical,physical[1:])),
            'PHYSICAL_TRACE_BOUNDARIES_NOT_CONTIGUOUS')
    elapsed=[p['simulation_time_s'] for p in physical]
    require(all(abs(b-a-.002)<1e-9 for a,b in zip(elapsed,elapsed[1:])),
            'PHYSICAL_TRACE_BOUNDARY_TIME_NOT_2MS')
    terminal_s = worker['terminal_simulation_time_s']
    # Failed terminal exposure ends the accepted historical interval. Intervals use left-hold of the preceding actual label.
    if excluded:
        terminal_s = min(terminal_s, excluded[0]['source_time_s'])
    last_step = worker['terminal_source_step']
    fixed_start, fixed_stop = seal['start_source_step'], seal['end_source_step_exclusive']
    all_rows, metrics, episodes, events = [], [], [], []
    branch_summary = {}
    next_time = {f['frame_id']:(frames[i+1]['source_time_s'] if i+1 < len(frames) else terminal_s)
                 for i,f in enumerate(frames)}
    plan = read(root/'configs'/f'{scenario}.json')
    ids = identities(plan,worker,scenario)
    for branch, output in seal['branches'].items():
        trackers = rows(lock(root,output['candidates']))
        deliveries = rows(lock(root,output['deliveries']))
        require(len(trackers) == len(frames)*len(METHODS) and len(deliveries)==len(frames),'SCORING_BRANCH_COUNT_MISMATCH')
        new_after_window = next((d for d in deliveries if d['source_step'] >= fixed_stop and d['branch_anchor_accepted']),None)
        first_after_window_dispatch = next((d for d in deliveries if d['source_step'] >= fixed_stop and
                                            d['branch_detector_scheduled']),None)
        anchor_times = [source[d['frame_id']]['source_time_s'] for d in deliveries if d['branch_anchor_accepted']]
        tail = [*anchor_times,terminal_s]
        branch_summary[branch] = dict(
            true_detection_anchors=len(anchor_times), longest_no_new_detector_anchor_s=(
                round(max((b-a for a,b in zip(tail,tail[1:])),default=0),9) if anchor_times else None),
            max_observed_detector_anchor_age_s=max((row['last_detector_anchor_age_s'] for row in trackers
                                                    if row['last_detector_anchor_age_s'] is not None),default=None),
            actual_gap_affected_frame_count=sum(d['delivery_gap_active'] for d in deliveries),
            masked_scheduled_messages=output['masked_scheduled_messages'],
            first_new_dispatch_after_window=first_after_window_dispatch,
            first_accepted_detector_anchor_after_window=new_after_window,
            replay_wall_s=output['replay_wall_s'], new_yolo_calls=0)
        for record in trackers:
            fid=record['frame_id']
            raw = source[fid]
            truth = independent[fid]
            require(truth['frame_uid']==record['frame_uid']==raw['frame_uid'] and
                    truth['snapshot_sha256']==raw['capture_state_sha256'] and truth['source_step']==record['source_step'],
                    'SCORING_MISMATCHED_EXPOSURE')
            valid = truth['rgb_matches_online'] and truth['depth_matches_online']
            candidate = record['candidate_mask']
            mask = array(np,root,candidate)
            visible = true_map[fid]
            require(mask is None or visible.shape==mask.shape,'CANDIDATE_FOV_SHAPE_MISMATCH')
            overlap, intersection, union = None, None, None
            if valid and mask is not None and mask.any():
                intersection, union = int(np.count_nonzero(mask & visible)), int(np.count_nonzero(mask | visible))
                overlap = intersection / union if union else None
            span = next_time[fid]-record['source_time_s']
            require(span >= 0,'NEGATIVE_LEFT_HELD_EXPOSURE_SPAN')
            joined = {name:record[name] for name in (
                'scenario',*IDENTITY_FIELDS,'observation_branch_id','frame_id','frame_uid','source_step','source_time_s',
                'delivery_step','delivery_time_s','phase','method','has_initialization','detector_message_state',
                'delivery_gap_active','planned_gap_interval','branch_detector_scheduled','branch_anchor_accepted',
                'scheduled_in_native','evidence_kind','visual_quality_status','visual_reject_reason','q0_state','q_age_state',
                'q1_state','q1_reason','q_age_reason','rgbd_age_at_use_sim_s','last_detector_anchor_age_s',
                'visual_observation_age_s','pending_reacquire')}
            joined.update(candidate_path=(candidate or {}).get('path'), candidate_sha256=(candidate or {}).get('sha256'),
                          tracker_rejected_proposal_path=(record['tracker_rejected_proposal'] or {}).get('path'),
                          candidate_area_px=int(mask.sum()) if mask is not None else None,
                          physical_model_sha256=raw['capture_model_sha256'],
                          appearance_config_sha256=raw['appearance']['config_sha256'],
                          truth_path=(truth_dir.relative_to(root)/truth['visible_mask']['path']).as_posix(),
                          truth_sha256=truth['visible_mask']['sha256'], intersection_px=intersection, union_px=union,
                          visible_area_px=truth['visible_area_px'], fov_coverage=truth['fov_coverage'],
                          fov_truncated=truth['fov_truncated'], truth_evaluable=valid, iou=overlap,
                          held_span_s=span, held_end_s=next_time[fid], risk_cue=bool(record['features']['reveal_active_edges']),
                          raw_rgb_path=(vision.relative_to(root)/raw['rgb_path']).as_posix(), raw_rgb_sha256=raw['rgb_sha256'],
                          raw_depth_path=(vision.relative_to(root)/raw['depth_path']).as_posix(),
                          raw_depth_sha256=raw['depth_sha256'])
            joined['mask_class'] = classify(joined)
            all_rows.append(joined)
        for frame in excluded:
            for method in METHODS:
                all_rows.append(dict(scenario=scenario, **ids, observation_branch_id=branch, method=method,
                    frame_id=frame['frame_id'],frame_uid=frame['frame_uid'],source_step=frame['source_step'],
                    source_time_s=frame['source_time_s'],delivery_step=frame['delivery_step'],delivery_time_s=frame['delivery_time_s'],
                    phase=frame['phase'],detector_message_state=frame['detection_status'], truth_evaluable=False,
                    has_initialization=bool(anchor_times),mask_class='UNEVALUABLE',held_span_s=0.0,held_end_s=frame['source_time_s'],
                    candidate_path=None,candidate_sha256=None,iou=None,risk_cue=False,q0_state=None,q_age_state=None,q1_state=None,
                    q1_reason=None,branch_anchor_accepted=False,visible_area_px=None,
                    planned_gap_interval=fixed_start<=frame['source_step']<fixed_stop))

        for method in METHODS:
            group = [r for r in all_rows if r['observation_branch_id']==branch and r['method']==method]
            good = lambda r:r['mask_class']=='GOOD_CANDIDATE'
            bad = lambda r:r['mask_class']=='BAD_CANDIDATE'
            ids_full = dict(scenario=scenario, **ids, observation_branch_id=branch, method=method)
            for policy, state in POLICIES.items():
                accept = lambda r:r[state]=='VALID'
                reject = lambda r:r[state]=='REJECTED'
                uncertain = lambda r:r[state]=='UNCERTAIN'
                withhold = lambda r:reject(r) or uncertain(r)
                classified = {
                    'qualified_accepted':lambda r:good(r) and accept(r),
                    'qualified_rejected':lambda r:good(r) and reject(r),
                    'qualified_uncertain':lambda r:good(r) and uncertain(r),
                    'bad_accepted':lambda r:bad(r) and accept(r),
                    'bad_rejected':lambda r:bad(r) and reject(r),
                    'bad_uncertain':lambda r:bad(r) and uncertain(r),
                    'valid':accept,
                    'rejected':reject,
                    'withheld':withhold,
                    'visible':lambda r:r['truth_evaluable'] and r['visible_area_px']>0,
                    'visible_good_accepted':lambda r:good(r) and accept(r) and r['visible_area_px']>0,
                    'no_initialization':lambda r:r['mask_class']=='NO_INITIALIZATION',
                    'no_candidate':lambda r:r['mask_class']=='NO_CANDIDATE',
                    'unevaluable':lambda r:r['mask_class']=='UNEVALUABLE',
                    'good':good,'bad':bad,
                }
                summary = dict(**ids_full,policy=policy,exposure_count=len(group))
                for label, op in classified.items():
                    summary.update(coverage_rows(group,label,op))
                window = [r for r in group if r['planned_gap_interval']]
                for label, op in (('good',good),('bad',bad),('good_tracker_update',lambda r:good(r) and
                                   r.get('visual_quality_status')=='tracker_update'),('bad_accepted',classified['bad_accepted']),
                                  ('good_accepted',classified['qualified_accepted']),('good_rejected',classified['qualified_rejected']),
                                  ('good_uncertain',classified['qualified_uncertain'])):
                    summary.update(coverage_rows(window,'planned_window_'+label,op))
                summary['planned_window_exposure_count']=len(window)
                summary.update(
                    qualified_candidate_retention=(summary['qualified_accepted_frames']/summary['good_frames']
                                                   if summary['good_frames'] else None),
                    bad_candidate_false_accept_rate=(summary['bad_accepted_frames']/summary['bad_frames']
                                                     if summary['bad_frames'] else None),
                    visible_qualified_output_coverage=(summary['visible_good_accepted_frames']/summary['visible_frames']
                                                        if summary['visible_frames'] else None),
                    visible_open_output_coverage=(sum(r['truth_evaluable'] and r['visible_area_px']>0 and accept(r)
                                                         for r in group)/summary['visible_frames']
                                                      if summary['visible_frames'] else None))
                for name in ('valid','qualified_accepted','rejected','withheld','bad_accepted','qualified_rejected'):
                    found = list(intervals(group,classified[name],name))
                    summary['longest_'+name+'_s'] = max((e['duration_s'] for e in found),default=0)
                    summary[name+'_episodes'] = len(found)
                    episodes.extend({**ids_full,'policy':policy,**e} for e in found)
                metrics.append(summary)
                first_reject = lookup_event(group,reject)
                first_withhold = lookup_event(group,withhold)
                start_reject = first_reject['source_step'] if first_reject else None
                start_withhold = first_withhold['source_step'] if first_withhold else None
                event_choices = {
                    'first_low_iou':lookup_event(group,bad),
                    'first_risk_cue':lookup_event(group,lambda x:x['risk_cue']),
                    'first_hard_rejection':first_reject,
                    'first_withhold':first_withhold,
                    'first_restored_valid_after_withhold':lookup_event(group,lambda r:start_withhold is not None and
                                                          r['source_step']>start_withhold and accept(r)),
                    'first_restored_qualified_after_withhold':lookup_event(group,lambda r:start_withhold is not None and
                                                          r['source_step']>start_withhold and accept(r) and good(r)),
                    'first_restored_qualified_after_hard_rejection':lookup_event(group,lambda r:start_reject is not None and
                                                          r['source_step']>start_reject and accept(r) and good(r)),
                    'first_accepted_detector_after_window':lookup_event(group,lambda r:r['source_step']>=fixed_stop
                                                                                             and r['branch_anchor_accepted']),
                    'first_valid_after_window':lookup_event(group,lambda r:r['source_step']>=fixed_stop and accept(r)),
                    'first_qualified_after_window':lookup_event(group,lambda r:r['source_step']>=fixed_stop and accept(r) and good(r)),
                }
                event_choices['window_start_endpoints_registered'] = dict(
                    source_step=fixed_start,source_time_s=worker['source_time_s']+(fixed_start-worker['source_step'])*.002)
                event_choices['window_end_endpoints_registered'] = dict(
                    source_step=fixed_stop,source_time_s=worker['source_time_s']+(fixed_stop-worker['source_step'])*.002)
                for label, result in event_choices.items():
                    planned = label.endswith('_endpoints_registered')
                    observed = result is not None and (not planned or result['source_step'] <= last_step)
                    events.append(dict(**ids_full,policy=policy,event=label, observed=observed,
                                       planned_boundary=planned,**(result or {})))
                for label, predicate in (('withhold',withhold),('hard_rejection',reject)):
                    ended = list(intervals(group,predicate,label))
                    for interval in ended:
                        recovery = lookup_event(group,lambda r:r['source_time_s']>=interval['end_sim_s'] and accept(r))
                        events.append(dict(**ids_full,policy=policy,event=f'{label}_interval_ended_with_valid',
                            observed=recovery is not None, frame_uid=interval['first_frame_uid'],source_step=interval['start_step'],
                            source_time_s=interval['start_sim_s'],end_source_time_s=interval['end_sim_s'],
                            recovered_frame_uid=(recovery or {}).get('frame_uid'),
                            recovered_source_step=(recovery or {}).get('source_step'),
                            recovered_source_time_s=(recovery or {}).get('source_time_s')))
    summary = phase_motion_geometry(scenario,frames,sup,last_step)
    summary.update(dict(**ids, native_replay_exact=seal['native_exact_reconciliation'],
                        worker_status=worker['status'], simulation_terminal_s=terminal_s,
                        actual_integrations=worker['real_mj_step_calls'],control_writes=worker['ctrl_write_calls'],
                        recorded_robot_carton_contacts=sum(t['recorded_robot_target_contact'] for t in sup),
                        physical_boundaries=len(physical),
                        physical_active_support_boundaries=sum(t['active_support'] is True for t in physical),
                        physical_robot_carton_contact_boundaries=sum(t['actual_robot_target_contact'] is True for t in physical),
                        physical_trace=ref(root,trajectory_path),
                        raw_exposure_count=len(frames)+len(excluded),raw_terminal_missing=len(excluded),
                        config=ref(root,root/'configs'/f'{scenario}.json'), prediction_seal=sup_receipt['prediction_seal'],
                        supervision_receipt=ref(root,truth_dir/'supervision_summary.json'),
                        native_detector_dispatches=sum(f['detection_scheduled'] for f in frames),
                        native_status_counts={status:sum(d['status']==status for d in detections.values())
                                              for status in sorted({d['status'] for d in detections.values()})},
                        nominal_latency={branch:{name:timing_ms(frames,sched,'capture_started_ns',end)
                                          for name,end in (('capture_to_publish','published_ns'),
                                                           ('capture_to_receive','received_ns'),
                                                           ('capture_to_use','used_ns'),
                                                           ('capture_to_complete','processing_completed_ns'))}
                                          for branch,sched in (('scheduled_yolo',True),('tracking_only',False))},
                        worker_wall_timing=worker.get('wall_timing'),branches=branch_summary,
                        first_planned_gap_source_step=fixed_start,last_planned_gap_source_step_exclusive=fixed_stop,
                        analysis_status='PASS' if seal['native_exact_reconciliation'] and summary['supervision_evaluated']==len(frames) else 'PARTIAL'))
    return summary,all_rows,metrics,events,episodes


def score(root, out, scenarios):
    state = {}
    all_rows, metrics, events, episodes = [], [], [], []
    for scenario in scenarios:
        if (root/'supervision'/scenario/'supervision_summary.json').is_file():
            result = score_vision(root,scenario)
            state[scenario] = result[0]
            for full, result_part in zip((all_rows,metrics,events,episodes),result[1:]):
                full.extend(result_part)
        else:
            has_run = (root/'runs'/scenario/'observation_result.json').is_file()
            replay_path=root/'replays'/scenario/'prediction_seal.json'
            if replay_path.is_file():
                seal=read(replay_path)
                stage='NO_COMPLETED_EXPOSURES' if not seal['visual_frames'] else 'SUPERVISION_NOT_RECEIVED'
            else:
                stage='REPLAY_NOT_RECEIVED' if has_run else 'NO_PHYSICAL_RUN'
            state[scenario]=dict(scenario=scenario,analysis_status=stage)
    columns = {
        'quality_per_exposure.csv': (all_rows,list(all_rows[0]) if all_rows else
            ['scenario','observation_branch_id','method','frame_uid','source_step','source_time_s','iou']),
        'quality_policy_metrics.csv':(metrics,list(metrics[0]) if metrics else
            ['scenario','observation_branch_id','method','policy','exposure_count']),
        'quality_events.csv':(events,['scenario',*IDENTITY_FIELDS,'observation_branch_id','method','policy','event',
            'observed','planned_boundary','frame_uid','source_step','source_time_s','delivery_step','delivery_time_s','end_source_time_s',
            'recovered_frame_uid','recovered_source_step','recovered_source_time_s']),
        'quality_episodes.csv':(episodes,['scenario',*IDENTITY_FIELDS,'observation_branch_id','method','policy','event',
            'start_step','start_sim_s','end_sim_s','first_frame_uid','last_frame_uid','exposures','duration_s']),
    }
    for name, (data, fields) in columns.items():
        write_csv(out/name,data,fields)
    outcome = dict(status='QUALITY_TRAJECTORY_ARCHIVE_SCORED' if all_rows else 'NO_EVALUABLE_TRAJECTORIES',
                   simulation_derived=True, evaluated_trajectories=sum(t['analysis_status'] in ('PASS','PARTIAL') for t in state.values()),
                   scenario_summary=state, evaluated_masks_are_before_quality_gate=True,
                   no_initialization_separate_from_no_candidate=True,
                   tracker_internal_rejected_proposals_separate_from_quality_candidates=True,
                   age_rule='Q-age frozen: both candidate evidence age and last delivered detector anchor age at most 0.20 s',
                   uncertainty_rule='UNCERTAIN is separate from hard rejection and excluded from the valid-output numerator',
                   iou_rule='original diagnostic 0.50, empty prediction has null IoU, nonempty prediction against empty truth has IoU 0',
                   denominator_rule='quality rates over same gate-input candidates, safe-output coverage over visible verified exposures',
                   duration_rule='left-hold labels at real exposure times through first missing terminal exposure or final measured simulation time',
                   replay_scope='assumption on detector message delivery, reuses raw exposures, zero new inference or integrations',
                   source_group_scope='new trajectories derived from one shared original parent and one object',
                   new_independent_initialization_sources=0,new_mj_steps=0,
                   formal_m0_m6='HOLD', machine_readable={name:ref(root,out/name) for name in columns})
    write(out/'quality_summary.json',outcome)
    print(json.dumps({k:outcome[k] for k in ('status','evaluated_trajectories','scenario_summary')}, ensure_ascii=False),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('score',))
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--scenario',choices=('N1','N2','N3'),action='append')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    dest=args.output or os.environ.get('SIMULATION_VALIDATION_OUTPUT')
    require(dest is not None,'REPLAY_OUTPUT_NOT_CONFIGURED')
    out=Path(dest).resolve(strict=True)
    require(root in out.parents,'OUTPUT_MUST_BE_IN_NEW_SSD_VERSION')
    if args.action=='score':
        score(root,out,args.scenario or ('N1','N2','N3'))
    else:
        require(args.scenario and len(args.scenario)==1,'SINGLE_SCENARIO_REQUIRED')
        (replay if args.action=='replay' else supervision)(root,args.scenario[0],out)
