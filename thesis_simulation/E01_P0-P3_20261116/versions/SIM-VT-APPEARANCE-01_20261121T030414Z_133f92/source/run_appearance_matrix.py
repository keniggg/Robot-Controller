"""Acquire a frozen worktop-appearance matrix, then score it in a separate process."""
import argparse
from collections import Counter
import csv
import hashlib
from itertools import combinations
import json
import os
from pathlib import Path
import time


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def ref(root, path):
    return {'path': path.relative_to(root).as_posix(), 'sha256': digest(path)}


def locked(root, item):
    relative = Path(item['path'])
    require(not relative.is_absolute() and '..' not in relative.parts, 'NONLOCAL_INPUT_PATH')
    actual = (root / relative).resolve(strict=True)
    require(root in actual.parents and digest(actual) == item['sha256'],
            'MATRIX_INPUT_DIGEST_MISMATCH:' + item['path'])
    return actual


def write(path, obj):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(obj, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def append(path, obj):
    with path.open('a', encoding='utf-8') as stream:
        json.dump(obj, stream, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line]


def save_array(np, path, array):
    with path.open('xb') as stream:
        np.save(stream, array, allow_pickle=False)


def save_rgb(cv2, path, rgb):
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode('.png', bgr)
    require(ok, 'MATRIX_RGB_ENCODE_FAILED')
    with path.open('xb') as stream:
        stream.write(encoded.tobytes())
    return bgr


def load_protocol(a, cfg):
    protocol = read(a.protocol)
    states = {row['id']: row for row in protocol['states']}
    conditions = {row['id']: row for row in protocol['conditions']}
    cells = protocol['cells']
    require(list(states) == ['D0', 'D1', 'D2'] and len(protocol['states']) == 3,
            'MATRIX_STATES_NOT_FIXED')
    condition_ids = list(conditions)
    require(condition_ids in (['A', 'B'], ['A', 'B', 'C', 'D'])
            and len(protocol['conditions']) == len(conditions), 'MATRIX_CONDITIONS_NOT_FIXED')
    require(len(cells) == 3 * len(condition_ids) <= 12
            and [(row['state_id'], row['condition_id']) for row in cells] ==
            [(state, condition) for state in states for condition in conditions],
            'MATRIX_CELL_COUNT_OR_ORDER')
    require(len({row['cell_id'] for row in cells}) == len(cells)
            and all(row['cell_id'].replace('_', '').replace('-', '').isalnum() for row in cells),
            'MATRIX_CELL_IDENTITY')
    rgba = {key: tuple(float(n) for n in val['rgba']) for key,val in conditions.items()}
    require(len(set(rgba.values())) == len(rgba) and all(len(v) == 4 for v in rgba.values()),
            'MATRIX_DUPLICATE_OR_INVALID_EXPOSURE_CONDITION')
    require(protocol['baseline_condition'] == 'A' and conditions[protocol['reference_condition']]['rgba'] == [0,0,0,1],
            'MATRIX_REFERENCE_NOT_FROZEN_BLACK_OPAQUE')
    require(rgba['A'][:3] != rgba['B'][:3] and rgba['A'][3] == rgba['B'][3]
            and rgba['B'][:3] == (0,0,0), 'MATRIX_INVALID_RGB_PAIR')
    if len(conditions) == 2:
        require(rgba['A'][3] == 1 and protocol['reference_condition'] == 'B', 'UNACCOUNTED_ALPHA_FACTOR')
    else:
        require(rgba['C'] == (*rgba['A'][:3], 1) and rgba['D'] == (0,0,0,1)
                and rgba['A'][3] != 1 and protocol['reference_condition'] == 'D', 'INVALID_FACTORIAL_DESIGN')
    require(digest(a.model) == cfg['model_sha256'], 'MATRIX_FROZEN_PHYSICAL_MODEL_MISMATCH')

    for state in states.values():
        snap = read(locked(a.release, state))
        require(snap['model_sha256'] == cfg['model_sha256']
                and len(snap['state']) == 146 and snap['source_step'] == state['source_step']
                and snap['simulation_time_s'] == state['simulation_time_s']
                and snap['source_step'] == 228 and snap['simulation_time_s'] == 0.45600000000000035
                and snap['ctrl'][-2:] == [-.025,.025], 'MATRIX_FROZEN_STATE_MISMATCH')
        locked(a.release, state['baseline_rgb'])
        locked(a.release, state['baseline_depth'])
    for key, value in conditions.items():
        appearance = read(locked(a.release, value['appearance_config']))
        require(appearance['condition_id'] == key and appearance['rgba'] == value['rgba']
                and appearance['model_sha256'] == cfg['model_sha256']
                and appearance['renderer_sha256'] == cfg['dependencies']['renderer']['sha256'],
                'MATRIX_CONFIG_CONDITION_MISMATCH')
    return protocol, states, conditions


def restore(mj, np, model, data, archived, expected_time):
    full = np.asarray(archived, dtype=np.float64)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    require(full.shape == (mj.mj_stateSize(model, spec),) and np.isfinite(full).all(),
            'MATRIX_INTEGRATION_STATE_INVALID')
    mj.mj_setState(model, data, full, spec)
    mj.mj_kinematics(model, data)
    mj.mj_comPos(model, data)
    mj.mj_camlight(model, data)
    require(float(data.time) == expected_time, 'MATRIX_SOURCE_CLOCK_DRIFT')
    check_unchanged(mj, np, model, data, full)
    return full


def check_unchanged(mj, np, model, data, original):
    actual = np.empty_like(original)
    mj.mj_getState(model, data, actual, mj.mjtState.mjSTATE_INTEGRATION)
    require(actual.tobytes() == original.tobytes(), 'MATRIX_DIAGNOSTIC_STATE_CHANGED')


def acquire(mj, np, camera, model, data, cfg, render, appearance):
    width, height = cfg['resolution_wh']
    markers = camera.display_marker_ids
    old_groups = model.geom_group[markers].copy()
    model.geom_group[markers] = 5
    started = time.monotonic_ns()
    try:
        appearance.before_render()
        camera.r.update_scene(data, camera=cfg['camera_name'], scene_option=camera.actual)
        effective = appearance.record()
        rgb = camera.r.render().copy()
        depth = camera.depth().copy()
        k = render.camera_intrinsics(camera.r.scene.camera[0], width, height)
        rotation = data.cam_xmat[camera.cam_id].reshape(3, 3) @ np.diag([1,-1,-1])
        pose = {'position_m': data.cam_xpos[camera.cam_id].tolist(),
                'R_world_from_optical': rotation.tolist(),
                'optical_axes': 'x right y down z forward'}
    finally:
        model.geom_group[markers] = old_groups
    completed = time.monotonic_ns()
    require(rgb.shape == (height, width, 3) and rgb.dtype == np.uint8
            and depth.shape == (height, width) and depth.dtype == np.float32, 'MATRIX_RGBD_LAYOUT')
    return rgb, depth, k, pose, effective, started, completed


def same_array(np,a,b):
    return bool(np.array_equal(a,b,equal_nan=True))


def predict(a, out, vision, cfg, protocol, states, conditions):
    import mujoco as mj
    from simulation_validation.appearance_support import WorktopAppearance
    from OpenGL import GL

    vision.use_local_caches(out)
    control = vision.InferenceConsumer(cfg, a.release)
    np,cv2 = control.np,control.cv2
    render_ref = cfg['dependencies']['renderer']
    render = vision.load_frozen('appearance_matrix_sensor', render_ref)
    recorder_file = a.preprocess_recorder or a.release/'source/run_anchor_contrasts.py'
    recorder_ref = {'path': str(recorder_file.resolve(strict=True)), 'sha256': digest(recorder_file)}
    recorder = vision.load_frozen('appearance_matrix_preprocess', recorder_ref)
    width,height = cfg['resolution_wh']
    cells_dir = out/'cells'
    cells_dir.mkdir()
    status_counts = Counter()
    baselines = {}
    index = out/'prediction_index.jsonl'
    for cell in protocol['cells']:
        ident = cell['cell_id']
        state = states[cell['state_id']]
        condition = conditions[cell['condition_id']]
        snapshot = read(locked(a.release, state))
        apath = locked(a.release, condition['appearance_config'])
        model = mj.MjModel.from_xml_path(str(a.model))
        data = mj.MjData(model)
        camera = render.Capture(mj, model, data, cv2)
        try:
            appearance = WorktopAppearance(camera, apath, a.model, Path(render_ref['path']))
            full = restore(mj, np, model, data, snapshot['state'], state['simulation_time_s'])
            rgb,depth,intrinsics,pose,effective,started,done = acquire(
                mj,np,camera,model,data,cfg,render,appearance)
            check_unchanged(mj,np,model,data,full)
            gl_renderer = GL.glGetString(GL.GL_RENDERER).decode('ascii')
            require(any(key in gl_renderer.lower() for key in ('llvmpipe','softpipe','swrast','software')),
                    'MATRIX_SOFTWARE_OPENGL_REQUIRED')
        finally:
            camera.close()
        dest = cells_dir/ident
        dest.mkdir()
        names = {label: dest/filename for label,filename in
                 (('rgb','rgb.png'),('depth','depth.npy'),('support','support.npy'),('captured_state','state.npy'))}
        bgr = save_rgb(cv2,names['rgb'],rgb)
        support = np.ones((height,width),dtype=bool)
        for key, payload in [('depth',depth),('support',support),('captured_state',full)]:
            save_array(np,names[key],payload)
        baseline = None
        if condition['id'] == protocol['baseline_condition']:
            old_bgr = cv2.imread(str(locked(a.release,state['baseline_rgb'])),cv2.IMREAD_COLOR)
            old_depth = np.load(locked(a.release,state['baseline_depth']),allow_pickle=False)
            baseline = {'rgb_exact': bool(np.array_equal(bgr,old_bgr)),
                        'depth_exact': same_array(np,depth,old_depth),
                        'prior_rgb': state['baseline_rgb'], 'prior_depth': state['baseline_depth'],
                        'rgb_png_digest_equal': digest(names['rgb']) == state['baseline_rgb']['sha256'],
                        'depth_npy_digest_equal': digest(names['depth']) == state['baseline_depth']['sha256']}
            baselines[state['id']] = baseline

        decoded_sha = hashlib.sha256(bgr.tobytes()).hexdigest()
        decoder = {'channel_order':'BGR','layout':'HWC','shape':list(bgr.shape),'dtype':str(bgr.dtype),
                   'channel_min':[int(x) for x in bgr.min(axis=(0,1))],
                   'channel_max':[int(x) for x in bgr.max(axis=(0,1))],
                   'decoded_bytes_sha256':decoded_sha}
        events = {'letterbox': [], 'preprocess': []}
        with recorder.preprocessing_readback(events):
            detector,mask = control.infer(names['rgb'],depth,support,intrinsics,True)
        if detector['status'] != 'inference_error':
            require(len(events['letterbox']) == len(events['preprocess']) == 1
                    and events['preprocess'][0]['decode_u8_hash'] == decoded_sha,
                    'MATRIX_ACTUAL_PREPROCESS_RASTER_MISMATCH')
        require(detector['input_sha256'] == digest(names['rgb']), 'MATRIX_DETECTOR_INPUT_NOT_SAVED_BARE_RGB')
        mask_ref = None
        if mask is not None:
            path = dest/'predicted_mask.npy'
            save_array(np,path,mask.astype(bool,copy=False))
            mask_ref = ref(a.release,path)
        else:
            require(detector['prediction_depth'] is None, 'MATRIX_DEPTH_METRIC_WITHOUT_PREDICTED_MASK')
        status_counts[detector['status']] += 1
        row = {**cell, 'source_state': {key:state[key] for key in ('path','sha256')},
               'source_group_id':state['physical_source_group_id'],'source_run_id':state['source_run_id'],
               'source_step':state['source_step'],'simulation_time_s':state['simulation_time_s'],
               'exposure_id':'APPEARANCE-01-static-'+ident,'scope':'STATIC_DIAGNOSTIC_ZERO_STEP',
               'formal_run_exposure':False,'new_mj_steps':0,'ctrl_writes':0,
               'model_sha256':cfg['model_sha256'],'visual_model_sha256':cfg['model_sha256'],
               'renderer_sha256':render_ref['sha256'],'appearance_config_sha256':condition['appearance_config']['sha256'],
               'appearance_config':condition['appearance_config'],'rgba':condition['rgba'],'effective_appearance':effective,
               'gl_renderer':gl_renderer,'camera_intrinsics':intrinsics,'camera_pose':pose,
               'camera_name':cfg['camera_name'],'depth_unit':'m',
               **{key:ref(a.release,path) for key,path in names.items()},
               'capture_started_ns':started,'capture_complete_ns':done,'clock_domain':'CLOCK_MONOTONIC',
               'rgb_decoder':decoder,'actual_preprocess':events,'preprocess_recorder_sha256':recorder_ref['sha256'],
               'frozen_detector':detector,'detection_status':detector['status'],'detector':detector['detector'],
               'accepted_detector_anchor':detector['accepted_detector_anchor'],'prediction_depth':detector['prediction_depth'],
               'predicted_mask':mask_ref,'baseline_readback':baseline,'supervision_accessed':False}
        write(dest/'prediction.json',row)
        append(index,row)
    baseline_pass = len(baselines) == 3 and all(x['rgb_exact'] and x['depth_exact'] for x in baselines.values())
    summary = {'status':'MATRIX_PREDICTION_PASS' if baseline_pass and not status_counts['inference_error'] else
                         'MATRIX_PREDICTION_BLOCKED',
               'protocol_sha256':digest(a.protocol),'prediction_index':ref(a.release,index),
               'cell_count':len(protocol['cells']),'frozen_detector_calls':sum(status_counts.values()),
               'detector_status_counts':dict(status_counts),'baseline_all_reproduced':baseline_pass,
               'baselines':baselines,'detector_provenance':control.detector.provenance,
               'new_mj_steps':0,'ctrl_writes':0,'formal_exposures':0,'supervision_accessed':False}
    write(out/'prediction_receipt.json',summary)
    print(json.dumps(summary,ensure_ascii=False))


def compare(np, first_data, second_data):
    a, b = first_data['row'], second_data['row']
    depth1, depth2 = first_data['depth'], second_data['depth']
    changed = (depth1 != depth2) & ~(np.isnan(depth1) & np.isnan(depth2))
    finite = np.isfinite(depth1) & np.isfinite(depth2)
    max_delta = float(np.max(np.abs(depth1[finite]-depth2[finite]))) if finite.any() else None
    visible1,visible2 = first_data['visible'],second_data['visible']
    proj1,proj2 = first_data['projected'],second_data['projected']
    c1 = a['detector']['confidence'] if a['detector'] else None
    c2 = b['detector']['confidence'] if b['detector'] else None
    same_alpha = a['rgba'][3] == b['rgba'][3]
    same_rgb = a['rgba'][:3] == b['rgba'][:3]
    return {'state_id':a['state_id'],'cell_a':a['cell_id'],'cell_b':b['cell_id'],'condition_a':a['condition_id'],
            'condition_b':b['condition_id'],'changed_factor':'RGB' if same_alpha else 'alpha' if same_rgb else 'RGB_and_alpha',
            'rgba_a':a['rgba'],'rgba_b':b['rgba'],'depth_exact':not bool(changed.any()),
            'depth_changed_px':int(changed.sum()),'depth_max_abs_delta_m':max_delta,
            'projection_mask_exact':bool(np.array_equal(proj1,proj2)),'visibility_mask_exact':bool(np.array_equal(visible1,visible2)),
            'projected_changed_px':int(np.count_nonzero(proj1 ^ proj2)),
            'visible_changed_px':int(np.count_nonzero(visible1 ^ visible2)),
            'same_fov_truncation':a['fov_truncated']==b['fov_truncated'],
            'status_a':a['detection_status'],'status_b':b['detection_status'],'confidence_a':c1,'confidence_b':c2,
            'confidence_delta':c2-c1 if c1 is not None and c2 is not None else None,
            'accepted_anchor_a':a['accepted_detector_anchor'],'accepted_anchor_b':b['accepted_detector_anchor'],
            'mask_iou_a':a['mask_iou'],'mask_iou_b':b['mask_iou']}


def score(a,out,vision,cfg,protocol,states,conditions):
    import cv2
    import mujoco as mj
    import numpy as np
    from simulation_validation.appearance_support import WorktopAppearance

    require(a.prediction_dir is not None,'MATRIX_PREDICTION_DIR_REQUIRED')
    receipt_path = a.prediction_dir/'prediction_receipt.json'
    receipt = read(receipt_path)
    isolation = read(a.prediction_dir/'isolation_result.json')
    require(isolation['passed'] and receipt['protocol_sha256']==digest(a.protocol)
            and receipt['cell_count']==len(protocol['cells']) and not receipt['supervision_accessed']
            and receipt['new_mj_steps']==receipt['ctrl_writes']==0,'MATRIX_PREDICTION_NOT_SEALED')
    records = rows(locked(a.release,receipt['prediction_index']))
    require([tuple(row[k] for k in ('cell_id','state_id','condition_id')) for row in records] ==
            [tuple(row[k] for k in ('cell_id','state_id','condition_id')) for row in protocol['cells']],
            'MATRIX_SCORE_INPUT_IDS_MISMATCH')
    render_ref = cfg['dependencies']['renderer']
    render = vision.load_frozen('appearance_matrix_offline_truth',render_ref)
    out_index = out/'scored_index.jsonl'
    masks = out/'masks'
    masks.mkdir()
    retained=[]
    for record in records:
        ident=record['cell_id']
        state=states[record['state_id']]
        condition=conditions[record['condition_id']]
        captured=np.load(locked(a.release,record['captured_state']),allow_pickle=False)
        archival=read(locked(a.release,state))['state']
        require(captured.tobytes()==np.asarray(archival,dtype=np.float64).tobytes(),'MATRIX_SCORE_STATE_MISMATCH')
        old_bgr=cv2.imread(str(locked(a.release,record['rgb'])),cv2.IMREAD_COLOR)
        old_depth=np.load(locked(a.release,record['depth']),allow_pickle=False)
        model=mj.MjModel.from_xml_path(str(a.model))
        data=mj.MjData(model)
        camera=render.Capture(mj,model,data,cv2)
        try:
            appearance=WorktopAppearance(camera,locked(a.release,condition['appearance_config']),
                                         a.model,Path(render_ref['path']))
            full=restore(mj,np,model,data,captured,state['simulation_time_s'])
            appearance.before_render()
            rgb,depth,_,projected,visible,meta=camera.capture()
            check_unchanged(mj,np,model,data,full)
        finally:
            camera.close()
        rgb_same=bool(np.array_equal(rgb[:,:,::-1],old_bgr))
        depth_same=same_array(np,depth,old_depth)
        visible_file=masks/(ident+'_visible.npy')
        projected_file=masks/(ident+'_projected.npy')
        save_array(np,visible_file,visible.astype(bool,copy=False))
        save_array(np,projected_file,projected.astype(bool,copy=False))
        intersection=union=iou=None
        if record['predicted_mask'] is not None and rgb_same and depth_same:
            mask=np.load(locked(a.release,record['predicted_mask']),allow_pickle=False)
            require(mask.shape==visible.shape and mask.dtype==np.bool_,'MATRIX_MASK_LAYOUT')
            intersection=int((mask & visible).sum())
            union=int((mask | visible).sum())
            iou=intersection/union if union else None
        p,v=int(projected.sum()),int(visible.sum())
        qualified=bool(rgb_same and depth_same and record['accepted_detector_anchor']
                       and record['detection_status']=='qualified_anchor' and iou is not None and iou>=.50)
        row={**record,'offline_rgb_reproduced':rgb_same,'offline_depth_reproduced':depth_same,
             'fov_truncated':meta['fov_truncated'],'fov_coverage':meta['fov_coverage_ratio'],
             'full_projection_area_px':meta['full_projection_area_px'],
             'projected_pixels_in_frame':p,'visible_pixels_in_frame':v,'occluded_pixels_in_frame':p-v,
             'occlusion_sources':meta['occlusion_sources'],'occluding_front_surfaces':meta['occluding_front_surfaces'],
             'visual_target_metadata':meta,'offline_visible_mask':ref(a.release,visible_file),
             'offline_projected_mask':ref(a.release,projected_file),
             'intersection_px':intersection,'union_px':union,'mask_iou':iou,'offline_mask_iou_threshold':.50,
             'qualified_static_anchor':qualified,'supervision_after_prediction_sealed':True}
        append(out_index,row)
        retained.append({'row':row,'depth':depth,'visible':visible,'projected':projected})

    pairing = [compare(np,i,j) for i,j in combinations(retained,2) if i['row']['state_id']==j['row']['state_id']]
    write(out/'paired_comparisons.json',pairing)
    columns=('cell_id','state_id','condition_id','source_group_id','source_step','simulation_time_s','exposure_id',
             'appearance_config_sha256','rgba','detection_status','accepted_detector_anchor','confidence',
             'predicted_depth_valid_ratio','fov_truncated','projected_pixels_in_frame','visible_pixels_in_frame',
             'occluded_pixels_in_frame','mask_iou','qualified_static_anchor','offline_rgb_reproduced','offline_depth_reproduced')
    with (out/'matrix.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader()
        for item in retained:
            row=item['row']
            values={key:row[key] for key in columns if key in row}
            values['confidence']=row['detector']['confidence'] if row['detector'] else None
            values['predicted_depth_valid_ratio']=row['prediction_depth']['valid_depth_ratio'] if row['prediction_depth'] else None
            writer.writerow(values)
    reference,=(x['row'] for x in retained if x['row']['state_id']=='D0'
                and x['row']['condition_id']==protocol['reference_condition'])
    replays=all(x['row']['offline_rgb_reproduced'] and x['row']['offline_depth_reproduced'] for x in retained)
    pass_ = receipt['status']=='MATRIX_PREDICTION_PASS' and replays
    summary={'status':'MATRIX_SCORE_PASS' if pass_ else 'MATRIX_SCORE_BLOCKED',
             'baseline_all_reproduced':receipt['baseline_all_reproduced'],'offline_all_rgbd_reproduced':replays,
             'protocol_sha256':digest(a.protocol),'prediction_receipt_sha256':digest(receipt_path),
             'scored_index':ref(a.release,out_index),'cell_count':len(retained),'pair_count':len(pairing),
             'qualified_static_anchors':sum(x['row']['qualified_static_anchor'] for x in retained),
             'reference_cell_id':reference['cell_id'],'reference_cell_detection_status':reference['detection_status'],
             'reference_cell_mask_iou':reference['mask_iou'],
             'qualified_reference_cell':bool(pass_ and reference['qualified_static_anchor']),
             'new_mj_steps':0,'ctrl_writes':0,'frozen_detector_calls':0,'formal_exposures':0}
    write(out/'score_receipt.json',summary)
    print(json.dumps(summary,ensure_ascii=False))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stage',choices=('predict','score'),required=True)
    for key in ('release','config','model','protocol'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--prediction-dir',type=Path)
    p.add_argument('--preprocess-recorder',type=Path)
    a=p.parse_args()
    a.release=a.release.resolve(strict=True)
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    require(a.release in out.parents,'MATRIX_OUTPUT_NOT_IN_INDEPENDENT_VERSION')
    from simulation_validation import observation_pilot_vision as vision
    cfg=vision.prepare_vision_runtime(a.config)
    protocol,states,conditions=load_protocol(a,cfg)
    (predict if a.stage=='predict' else score)(a,out,vision,cfg,protocol,states,conditions)


if __name__=='__main__':
    main()
