"""Lockstep source-ID-preserving wrist camera consumer for the fixed observation pilot."""
import argparse
from collections import deque
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time


CLOCK = 'CLOCK_MONOTONIC in the single isolated process'
PREVIEW_ID = 'OBS-PILOT-01_start_preview'


def checked(condition, message):
    if not condition:
        raise RuntimeError(message)


def read(path):
    return json.loads(Path(path).read_bytes())


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write(path, payload):
    with path.open('x', encoding='utf-8') as stream:
        stream.write(json.dumps(payload, ensure_ascii=False, allow_nan=False, indent=2) + '\n')


def append(stream, payload):
    stream.write(json.dumps(payload, ensure_ascii=False, allow_nan=False) + '\n')
    stream.flush()


def load_frozen(name, source):
    p = Path(source['path'])
    checked(sha(p) == source['sha256'], f'Frozen source hash mismatch {name}: {p}')
    spec = importlib.util.spec_from_file_location(name, str(p))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def prepare_vision_runtime(cfg_file):
    """Resolve the frozen third-party import paths before importing NumPy or MuJoCo."""
    checked(os.environ.get('INTEGRATED_SANDBOX') == '1', 'VISION_REQUIRES_ORIGINAL_ISOLATION')
    cfg = read(cfg_file)
    locations = [cfg[k] for k in ('opengl_path','mujoco_path','python_user_site')]
    for path in locations:
        checked(Path(path).is_dir(), 'VISION_RUNTIME_PATH_MISSING: ' + path)
    sys.path[:0] = [p for p in locations if p not in sys.path]
    # Ubuntu's startup .pth file preinstalls the system mpl_toolkits namespace.
    # Keep the archived user Matplotlib and its toolkit in the same package root.
    import mpl_toolkits
    toolkit = str(Path(cfg['python_user_site']) / 'mpl_toolkits')
    checked(Path(toolkit, 'mplot3d', '__init__.py').is_file(), 'VISION_MATPLOTLIB_TOOLKIT_MISSING')
    mpl_toolkits.__path__ = [toolkit] + [p for p in mpl_toolkits.__path__ if p != toolkit]
    os.environ.update(MUJOCO_GL='egl', PYOPENGL_PLATFORM='egl', LIBGL_ALWAYS_SOFTWARE='1',
                      EGL_PLATFORM='surfaceless', LP_NUM_THREADS='2', YOLO_OFFLINE='true',
                      YOLO_AUTOINSTALL='false', YOLO_VERBOSE='false', WANDB_MODE='disabled',
                      HF_HUB_OFFLINE='1', PIP_NO_INDEX='1')
    return cfg


def use_local_caches(output):
    runtime = output / 'runtime'
    runtime.mkdir()
    for key, name in [('YOLO_CONFIG_DIR','ultralytics'),('TORCH_HOME','torch'),
                      ('MPLCONFIGDIR','matplotlib'),('XDG_CACHE_HOME','cache')]:
        loc = runtime / name
        loc.mkdir()
        os.environ[key] = str(loc)


class InferenceConsumer:
    """Per-run detector and sequential estimators. Accepts only a sensor payload."""
    def __init__(self, cfg, version):
        for k in ('weights','detector_wrapper','tracker_config','quality_config',
                  'numpy_init','opencv_init','torch_init','ultralytics_init'):
            source = cfg['dependencies'][k]
            checked(sha(source['path']) == source['sha256'], f'Frozen input hash mismatch {k}')
        self.cfg = cfg
        import cv2
        import numpy as np

        self.cv2, self.np = cv2, np
        checked(cv2.__version__ == cfg['detector_provenance']['opencv_version'], 'FROZEN_OPENCV_VERSION_MISMATCH')
        self.perception = load_frozen('obspilot_frozen_e01_detector', cfg['dependencies']['detector_code'])
        tracker = load_frozen('obspilot_frozen_track01', cfg['dependencies']['tracker'])
        quality = load_frozen('obspilot_frozen_quality02', cfg['dependencies']['quality'])
        t0 = time.monotonic_ns()
        self.detector = self.perception.FrozenDetector(version)
        self.model_load_ns = time.monotonic_ns() - t0
        for k, expected in cfg['detector_provenance'].items():
            actual = self.detector.provenance[k]
            if k == 'class_map':
                actual = {str(k): v for k, v in actual.items()}
            checked(actual == expected, f'FROZEN_YOLO_RUNTIME_MISMATCH:{k}')
        checked(str(self.detector.checkpoint.resolve()) == cfg['dependencies']['weights']['path'], 'FROZEN_YOLO_WEIGHT_ORIGIN')
        self.track_config = read(cfg['dependencies']['tracker_config']['path'])
        self.tracker = tracker.TrackerSuite(self.track_config)
        self.gate = quality.Gate(read(cfg['dependencies']['quality_config']['path']))
        self.last_received_frame = -1

    def infer(self, rgb_path, depth, support, intrinsics, scheduled):
        record = {'scheduled': bool(scheduled), 'status': 'not_scheduled',
                  'frozen_accepted': False, 'accepted_detector_anchor': False,
                  'detector': None, 'prediction_depth': None, 'model_output_counts': None,
                  'input_sha256': sha(rgb_path), 'error': None}
        if not scheduled:
            return record, None
        begin = time.monotonic_ns()
        try:
            det, mask = self.detector.predict(rgb_path, depth.shape)
            record['model_output_counts'] = self.detector.result_counts
            if mask is None:
                record['status'] = 'no_detection'
                return record, None
            geometry = self.perception.prediction_depth(depth, support, mask, intrinsics)
            ratio = geometry['valid_depth_ratio']
            qualifies = ratio is not None and ratio >= self.track_config['depth_valid_ratio_min']
            record.update(status='qualified_anchor' if qualifies else 'accepted_mask_quality_failed',
                          frozen_accepted=True, accepted_detector_anchor=bool(qualifies),
                          detector=dict(label=det['label'], class_id=int(det['class_id']),
                                        confidence=float(det['confidence']), bbox=[float(x) for x in det['bbox']]),
                          prediction_depth=geometry)
            return record, mask
        except Exception as exc:
            record.update(status='inference_error', error=repr(exc))
            return record, None
        finally:
            record['inference_started_ns'] = begin
            record['inference_complete_ns'] = time.monotonic_ns()

    def consume(self, packet):
        frame = packet['frame']
        rgb_bgr, depth, support = (packet[k] for k in ('rgb_bgr','depth_m','depth_support'))
        accepted = packet['accepted_detector_mask']
        checked(frame['frame_id'] == self.last_received_frame + 1, 'NON_SEQUENTIAL_ESTIMATOR_DELIVERY')
        checked(frame['source_step'] <= frame['delivery_step'], 'FUTURE_ESTIMATOR_SAMPLE')
        self.last_received_frame = frame['frame_id']
        outputs = self.tracker.step(frame, rgb_bgr, depth, support, accepted)
        result = {}
        for method in ('V1', 'V2'):
            record, mask = outputs[method]
            record.update(is_new_observation=record['visual_quality_status'] in ('tracker_update','detector_seed')
                          and record['visual_valid'],
                          evidence_kind=('tracker' if record['tracker_valid'] else
                                         'detector' if record['detector_valid'] else None))
            decision, outside = self.gate.step(method, record, frame, rgb_bgr, depth, support, mask)
            reject = self.tracker.rejected_proposals[method]
            result[method] = ({**record, **decision}, mask, reject, outside)
        return result


class ObservationVision:
    """Uses only copied integration states and publishes no commands."""
    def __init__(self, output_dir, run_id, model_path, vision_config_path, mj):
        t0 = time.monotonic_ns()
        self.cfg = prepare_vision_runtime(vision_config_path)
        self.mj, self.run_id = mj, run_id
        self.model_path = Path(model_path).resolve()
        self.base = Path(output_dir).resolve()
        self.out = self.base / 'vision'
        self.out.mkdir()
        self.cfg_path = Path(vision_config_path).resolve()
        self.out_dirs = ('raw_rgb','raw_depth','capture_states','detection_masks',
                         'track_masks','rejected_proposals','outside_support')
        for dirname in self.out_dirs:
            (self.out / dirname).mkdir()
        use_local_caches(self.out)
        cfg = self.cfg
        checked(mj.__version__ == cfg['mujoco_version'] and sha(self.model_path) == cfg['model_sha256'],
                'VISION_MODEL_IDENTITY')
        self.c = InferenceConsumer(cfg, self.model_path.parents[2])
        self.np, self.cv2 = self.c.np, self.c.cv2
        self.renderer_method = load_frozen('obspilot_frozen_e02b_acquisition', cfg['dependencies']['renderer'])
        self.model = mj.MjModel.from_xml_path(str(self.model_path))
        self.d = mj.MjData(self.model)
        self.state_spec = mj.mjtState.mjSTATE_INTEGRATION
        self.full_size = mj.mj_stateSize(self.model, self.state_spec)
        self.camera = self.renderer_method.Capture(mj, self.model, self.d, self.cv2)
        from OpenGL import GL
        gl_renderer = GL.glGetString(GL.GL_RENDERER)
        gl_renderer = gl_renderer.decode('ascii') if gl_renderer is not None else 'unknown'
        checked(any(word in gl_renderer.lower() for word in ('llvmpipe','softpipe','swrast','software')),
                'VISION_SOFTWARE_OPENGL_REQUIRED:' + gl_renderer)
        self.gl_renderer = gl_renderer
        self.w, self.h = cfg['resolution_wh']
        self.support = self.np.ones((self.h,self.w), dtype=bool)
        self.support_path = self.out / 'depth_support.npy'
        self.put_array(self.support_path, self.support)
        self.support_sha = sha(self.support_path)
        self.index = (self.out / 'frames.jsonl').open('x', encoding='utf-8')
        self.predictions = (self.out / 'detections.jsonl').open('x', encoding='utf-8')
        self.tracks = (self.out / 'tracking_q1.jsonl').open('x', encoding='utf-8')
        self.events = (self.out / 'events.jsonl').open('x', encoding='utf-8')
        self.inference_bus, self.bus = deque(), deque()
        self.sequence = 0
        self.first_source_step = None
        self.capture_every_steps = 1_000_000 / (cfg['camera_fps'] * cfg['physics_step_us'])
        self.rows, self.rows_track = [], []
        self.started_ns, self.closed = t0, False
        self.startup_wall_ns = time.monotonic_ns() - t0
        self.cam_name = cfg['camera_name']
        found = int(self.camera.cam_id)
        checked(self.model.camera(found).name == self.cam_name, 'MODEL_CAMERA_NAME_MISMATCH')

    def due(self, local_step):
        expected = (self.sequence * 1_000_000 + self.cfg['camera_fps'] * self.cfg['physics_step_us'] - 1) // (
            self.cfg['camera_fps'] * self.cfg['physics_step_us'])
        checked(local_step <= expected, 'MISSED_FROZEN_RGBD_SCHEDULER_BOUNDARY')
        return local_step == expected

    def ref(self, path):
        return str(path.relative_to(self.out))

    def put_array(self, path, array):
        with path.open('xb') as stream:
            self.np.save(stream, array, allow_pickle=False)

    def mask_asset(self, folder, pref, arr):
        if arr is None:
            return None
        path = self.out / folder / (pref + '.npy')
        self.put_array(path, arr.astype(bool,copy=False))
        return dict(path=self.ref(path), sha256=sha(path), area_px=int(arr.sum()))

    def restore_copy(self, state, t):
        state = self.np.asarray(state, dtype=self.np.float64).copy()
        checked(state.shape == (self.full_size,) and self.np.isfinite(state).all(), 'INVALID_CAMERA_PAYLOAD_STATE')
        self.mj.mj_setState(self.model,self.d,state,self.state_spec)
        self.mj.mj_kinematics(self.model,self.d)
        self.mj.mj_comPos(self.model,self.d)
        self.mj.mj_camlight(self.model,self.d)
        actual = self.np.empty_like(state)
        self.mj.mj_getState(self.model,self.d,actual,self.state_spec)
        checked(float(self.d.time) == t and actual.tobytes() == state.tobytes(),'CAMERA_COPY_CHANGED_PHYSICAL_STATE')
        return state

    def event(self, phase, ns, row):
        if ns is not None:
            append(self.events, dict(event=phase, at_monotonic_ns=ns, clock_domain=CLOCK,
                                     run_id=self.run_id, frame_id=row['frame_id'], source_step=row['source_step'],
                                     simulation_time_s=row['source_time_s']))

    def capture(self, state, source_step, simulation_time_s, phase):
        checked(not self.closed, 'CAMERA_SESSION_CLOSED')
        begin = time.monotonic_ns()
        if self.first_source_step is None:
            self.first_source_step = int(source_step)
        checked(self.due(source_step-self.first_source_step), 'UNSCHEDULED_CAMERA_EXPOSURE')
        full = self.restore_copy(state, simulation_time_s)
        camera = self.camera
        # Same measurement marker removal and optical display options as frozen SIM-E02-B.
        groups = self.model.geom_group[camera.display_marker_ids].copy()
        self.model.geom_group[camera.display_marker_ids] = 5
        try:
            camera.r.update_scene(self.d,camera=self.cam_name,scene_option=camera.actual)
            rgb = camera.r.render().copy()
            depth = camera.depth().copy()
            intrinsic = self.renderer_method.camera_intrinsics(camera.r.scene.camera[0], self.w, self.h)
            pose = dict(position_m=self.d.cam_xpos[camera.cam_id].tolist(),
                        R_world_from_optical=(self.d.cam_xmat[camera.cam_id].reshape(3,3)
                                              @ self.np.diag([1,-1,-1])).tolist(),
                        optical_axes='x right y down z forward')
        finally:
            self.model.geom_group[camera.display_marker_ids] = groups
        capture_complete = time.monotonic_ns()
        checked(rgb.shape == (self.h,self.w,3) and depth.shape == self.support.shape
                and depth.dtype == self.np.float32,'RGBD_RASTER_SHAPE_OR_TYPE')
        fid = self.sequence
        pref = f'{fid:06d}'
        rgb_path = self.out / 'raw_rgb' / (pref + '.png')
        depth_path = self.out / 'raw_depth' / (pref + '.npy')
        state_path = self.out / 'capture_states' / (pref + '.npy')
        bgr = self.cv2.cvtColor(rgb,self.cv2.COLOR_RGB2BGR)
        good, encoded = self.cv2.imencode('.png',bgr)
        checked(bool(good), 'RGB_PNG_ENCODE_FAILED')
        with rgb_path.open('xb') as stream:
            stream.write(encoded.tobytes())
        self.put_array(depth_path,depth)
        self.put_array(state_path,full)
        saved = time.monotonic_ns()
        scheduled = fid % self.cfg['detection_stride_regular_frames'] == 0
        row = dict(run_id=self.run_id, frame_id=fid, regular_sample=True, phase=phase,
                   source_step=source_step, source_time_s=simulation_time_s,
                   camera_id=self.cam_name, camera_numeric_id=int(camera.cam_id),
                   clock_domain=CLOCK, synchronization='LOCKSTEP_PHYSICS_WAIT',
                   capture_started_ns=begin, capture_complete_ns=capture_complete,
                   rgbd_persisted_ns=saved,
                   rgb_path=self.ref(rgb_path), rgb_sha256=sha(rgb_path),
                   depth_path=self.ref(depth_path), depth_sha256=sha(depth_path),
                   support_path=self.ref(self.support_path),support_sha256=self.support_sha,
                   capture_state_path=self.ref(state_path),capture_state_sha256=sha(state_path),
                   camera_intrinsics=intrinsic,camera_pose=pose,
                   capture_model_sha256=self.cfg['model_sha256'],
                   detection_scheduled=scheduled)
        row['enqueue_ns'] = time.monotonic_ns()
        self.inference_bus.append((rgb_path,depth,self.support,intrinsic,scheduled))
        detection, mask = self.c.infer(*self.inference_bus.popleft())
        prediction_complete = time.monotonic_ns()
        for key in ('inference_started_ns','inference_complete_ns'):
            row[key] = detection.get(key)
        row.update(detection_status=detection['status'],
                   accepted_detector_anchor=detection['accepted_detector_anchor'],
                   prediction_valid=detection['accepted_detector_anchor'])
        # Only the typed observation fields are published; no capture state path or geometry.
        packet_fields = ('run_id','frame_id','source_step','source_time_s','regular_sample',
                         'camera_id','camera_numeric_id','camera_intrinsics','camera_pose',
                         'detection_scheduled','accepted_detector_anchor','prediction_valid')
        meta = {key:row[key] for key in packet_fields}
        meta.update(delivery_step=source_step,delivery_time_s=simulation_time_s)
        pub = time.monotonic_ns()
        accepted = mask if detection['accepted_detector_anchor'] else None
        self.bus.append(dict(frame=meta,prediction_status=detection['status'],rgb_bgr=bgr,
                             depth_m=depth,depth_support=self.support,accepted_detector_mask=accepted))
        packet = self.bus.popleft()
        receive = time.monotonic_ns()
        use = time.monotonic_ns()
        outputs = self.c.consume(packet)
        done = time.monotonic_ns()
        row.update(delivery_step=packet['frame']['delivery_step'],delivery_time_s=packet['frame']['delivery_time_s'],
                   published_ns=pub,received_ns=receive,used_ns=use,processing_completed_ns=done,
                   observation_age_at_delivery_sim_s=0.0, observation_age_at_use_sim_s=0.0,
                   camera_step_wait_wall_ns=done-begin, camera_acquisition_wall_ns=capture_complete-begin,
                   enqueue_to_publish_wall_ns=pub-row['enqueue_ns'], publish_to_receive_wall_ns=receive-pub,
                   receive_to_use_wall_ns=use-receive, consumer_compute_wall_ns=done-use,
                   decision_completed_before_simulation_resumes=True, frame_dropped=False,
                   outputs_affect_control=False, tactile_interface=self.cfg['tactile_interface'])
        detection.update(frame_id=fid,run_id=self.run_id,source_step=source_step,source_time_s=simulation_time_s,
                         status_available_ns=prediction_complete,
                         mask=self.mask_asset('detection_masks',pref,mask))
        checked(begin <= capture_complete <= saved <= row['enqueue_ns'] <= pub <= receive <= use <= done,'NON_MONOTONE_VISION_TIMESTAMPS')
        if scheduled:
            checked(row['enqueue_ns'] <= row['inference_started_ns'] <= row['inference_complete_ns'] <= pub,
                    'NON_MONOTONE_INFERENCE_TIMESTAMPS')
        for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
                      'inference_complete_ns','published_ns','received_ns','used_ns','processing_completed_ns'):
            self.event(stage,row.get(stage),row)
        append(self.index,row)
        append(self.predictions,detection)
        for method, (record, region, reject, outside) in outputs.items():
            label = pref + '_' + method
            record.update(run_id=self.run_id,phase=phase,received_ns=receive,used_ns=use,
                          processing_completed_ns=done,clock_domain=CLOCK,
                          mask=self.mask_asset('track_masks',label,region),
                          rejected_proposal=self.mask_asset('rejected_proposals',label,reject),
                          outside_support=self.mask_asset('outside_support',label,outside if outside.any() else None))
            append(self.tracks,record)
            self.rows_track.append(record)
        self.rows.append(row)
        self.sequence += 1
        return row

    def close(self):
        if self.closed:
            return
        self.closed = True
        for stream in (self.index,self.predictions,self.tracks,self.events):
            stream.close()
        self.camera.close()
        rows = self.rows
        scheduled = [x for x in rows if x['detection_scheduled']]
        inference = [x['inference_complete_ns']-x['inference_started_ns'] for x in scheduled]
        waits = [x['camera_step_wait_wall_ns'] for x in rows]
        parts = {
            'capture': [x['camera_acquisition_wall_ns'] for x in rows],
            'enqueue_to_inference_start': [x['inference_started_ns']-x['enqueue_ns'] for x in scheduled],
            'inference': inference,
            'publish_to_receive': [x['publish_to_receive_wall_ns'] for x in rows],
            'sample_to_receive': [x['received_ns']-x['capture_started_ns'] for x in rows],
            'sample_to_use': [x['used_ns']-x['capture_started_ns'] for x in rows],
            'estimator_compute': [x['consumer_compute_wall_ns'] for x in rows],
            'physics_lockstep_wait': waits,
        }
        def stat(values):
            return {'samples': len(values), 'min_ns': min(values), 'max_ns': max(values),
                    'sum_ns': sum(values), 'median_ns': float(self.np.median(values))} if values else {'samples':0}
        status = ('PREVIEW_COMPLETE' if self.run_id == PREVIEW_ID and len(rows)==1 else
                  'ONLINE_VISUAL_SESSION_CLOSED' if rows else 'NO_ONLINE_FRAMES')
        summary = dict(status=status, run_id=self.run_id, nominal_camera_fps=self.cfg['camera_fps'],
                       nominal_yolo_hz=self.cfg['camera_fps']/self.cfg['detection_stride_regular_frames'],
                       tracker_and_q1='each causally received frame, two methods, diagnostic only',
                       camera_name=self.cam_name, camera_numeric_id=int(self.camera.cam_id),
                       acquisition_source=self.cfg['dependencies']['renderer'],
                       implemented_display_groups=self.cfg['render_group_ids'],
                       clock_domain=CLOCK, delivery_policy=self.cfg['delivery_policy'],frame_count=len(rows),
                       yolo_scheduled=len(scheduled),yolo_detection_count=sum(x['detection_status'] in
                       ('qualified_anchor','accepted_mask_quality_failed') for x in rows),
                       anchor_count=sum(x['accepted_detector_anchor'] for x in rows),
                       inference_error_count=sum(x['detection_status']=='inference_error' for x in rows),
                       frames_used=len(rows),frozen_vis_thresholds=self.c.detector.provenance,
                       viz_adapter_mj_step_calls=0,new_mj_steps=0 if self.run_id==PREVIEW_ID else None,
                       truth_files_used_by_predictor=0, estimator_outputs_used_for_motion=False,
                       startup_wall_ns=self.startup_wall_ns, detector_model_load_ns=self.c.model_load_ns,
                       wall_budget_samples_ns={key:stat(values) for key,values in parts.items()},
                       gl_renderer=self.gl_renderer, near_plane=self.camera.near_scope,
                       tactile_interface=self.cfg['tactile_interface'],
                       v1_updates=sum(x['method']=='V1' and x['tracker_valid'] for x in self.rows_track),
                       v2_updates=sum(x['method']=='V2' and x['tracker_valid'] for x in self.rows_track),
                       q1_counts={method:{s:sum(x['method']==method and x['q1_state']==s for x in self.rows_track)
                                         for s in ('VALID','UNCERTAIN','REJECTED')} for method in ('V1','V2')},
                       state_scope='acquisition MjData is separate; no physics integration or actuation')
        write(self.out/'vision_summary.json',summary)
        return summary


def preview(args):
    cfg = prepare_vision_runtime(args.config)
    import mujoco as mj
    snapshot = read(args.snapshot)
    checked(snapshot['source_step'] == 228 and snapshot['simulation_time_s'] == .45600000000000035
            and snapshot['model_sha256'] == cfg['model_sha256'], 'PREVIEW_SOURCE_IDENTITY')
    capture = ObservationVision(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']), PREVIEW_ID,
                                args.model,args.config,mj)
    try:
        capture.capture(snapshot['state'], snapshot['source_step'],snapshot['simulation_time_s'],'candidate_preview_start')
    finally:
        summary = capture.close()
    print(json.dumps(summary,ensure_ascii=False),flush=True)
    checked(summary['inference_error_count']==0,'FROZEN_MODEL_PREVIEW_INFERENCE_ERROR')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--preview',action='store_true',required=True)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--model',type=Path,required=True)
    p.add_argument('--snapshot',type=Path,required=True)
    preview(p.parse_args())
