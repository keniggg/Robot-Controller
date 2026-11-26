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
import traceback


CLOCK = 'CLOCK_MONOTONIC in the single isolated process'
PREVIEW_ID = 'OBS-PILOT-01_start_preview'
NORMAL_DETECTOR_RETURNS = frozenset(('no_detection','qualified_anchor','accepted_mask_quality_failed'))
CACHE_PATHS = {
    'YOLO_CONFIG_DIR':'ultralytics','TORCH_HOME':'torch',
    'MPLCONFIGDIR':'matplotlib','XDG_CACHE_HOME':'cache',
}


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
    expected_numpy = cfg['dependencies']['numpy_init']['path']
    if 'numpy' in sys.modules:
        loaded = str(Path(sys.modules['numpy'].__file__).resolve())
        checked(loaded == expected_numpy, f'VISION_RUNTIME_NUMPY_IMPORTED_TOO_EARLY:{loaded}')
    fingerprint = sha(cfg_file)
    configured = os.environ.get('OBS_VISION_RUNTIME_CONFIG_SHA256')
    if configured:
        checked(configured == fingerprint, 'VISION_RUNTIME_CONFIG_CHANGED')
        return cfg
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
    os.environ['OBS_VISION_RUNTIME_CONFIG_SHA256'] = fingerprint
    return cfg


def use_local_caches(output):
    runtime = Path(output).resolve() / 'runtime'
    bound = os.environ.get('OBS_VISION_CACHE_ROOT')
    if bound is not None:
        checked(bound == str(runtime), 'VISION_CACHE_OWNER_MISMATCH')
        for key, name in CACHE_PATHS.items():
            loc = runtime / name
            checked(os.environ.get(key) == str(loc) and loc.is_dir(), 'VISION_CACHE_BINDING_CHANGED:' + key)
        return runtime
    runtime.mkdir()
    for key, name in CACHE_PATHS.items():
        loc = runtime / name
        loc.mkdir()
        os.environ[key] = str(loc)
    os.environ['OBS_VISION_CACHE_ROOT'] = str(runtime)
    return runtime


class InferenceConsumer:
    """Per-run detector and sequential estimators. Accepts only a sensor payload."""
    def __init__(self, cfg, version, m3_root=None, m3_binding=None):
        for k in ('weights','detector_wrapper','tracker_config','quality_config',
                  'numpy_init','opencv_init','torch_init','ultralytics_init'):
            source = cfg['dependencies'][k]
            checked(sha(source['path']) == source['sha256'], f'Frozen input hash mismatch {k}')
        self.cfg = cfg
        dependency_started_ns = time.monotonic_ns()
        import cv2
        import numpy as np
        import torch
        import ultralytics
        from ultralytics import YOLO
        self.detector_dependency_import_ns = time.monotonic_ns() - dependency_started_ns
        checked(torch.__version__ == cfg['detector_provenance']['torch_version']
                and ultralytics.__version__ == cfg['detector_provenance']['ultralytics_version']
                and YOLO.__name__ == 'YOLO', 'FROZEN_DETECTOR_IMPORT_PROVENANCE')

        self.cv2, self.np = cv2, np
        checked(cv2.__version__ == cfg['detector_provenance']['opencv_version'], 'FROZEN_OPENCV_VERSION_MISMATCH')
        self.perception = load_frozen('obspilot_frozen_e01_detector', cfg['dependencies']['detector_code'])
        tracker = load_frozen('obspilot_frozen_track01', cfg['dependencies']['tracker'])
        quality = load_frozen('obspilot_frozen_quality02', cfg['dependencies']['quality'])
        # Keep the original constructor and measure weight loading after the imports.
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
        self.gate_config = read(cfg['dependencies']['quality_config']['path'])
        self.tracker_type, self.gate_type = tracker.TrackerSuite, quality.Gate
        self.m3 = None
        if m3_binding is not None:
            from .m3_online_vision import M3Stage
            cfg_path=(m3_root/m3_binding['path']).resolve(strict=True)
            checked(m3_root in cfg_path.parents and sha(cfg_path)==m3_binding['sha256'],'M3_BINDING_IDENTITY')
            bundle=read(cfg_path)
            checked(bundle['status']=='FROZEN_M3_ONLINE_INPUTS','M3_BINDING_STATUS')
            refs={}
            for key, ref in bundle['dependencies'].items():
                if 'path' in ref:
                    actual=(m3_root/ref['path']).resolve(strict=True)
                    checked(m3_root in actual.parents and sha(actual)==ref['sha256'],'M3_HASH_MISMATCH:'+key)
                    refs[key]={**ref,'path':str(actual)}
            for old,new in (('tracker','original_tracker'),('quality','original_q1'),
                            ('tracker_config','tracker_config'),('quality_config','q1_config')):
                checked(cfg['dependencies'][old]['sha256']==refs[new]['sha256'],'M3_PARENT_VISUAL_SOURCE_MISMATCH:'+old)
            checked(cfg['dependencies']['weights']==bundle['weights'],'M3_WEIGHT_IDENTITY')
            checked(cfg['dependencies']['renderer']['sha256']==bundle['dependencies']['camera_intrinsics_source']['sha256'],
                    'M3_CALIBRATION_SOURCE_IDENTITY')
            accumulator=load_frozen('m3_frozen_accumulator',refs['accumulator'])
            tracker_hook=load_frozen('m3_frozen_tracker_hook',refs['tracker_raster_hook'])
            q2_type=load_frozen('region_support_q2',refs['q2']).RegionSupportQ2
            recovery=load_frozen('m3_frozen_region_recovery',refs['region'])
            frozen=read(refs['recovery_config']['path'])
            checked(frozen['status']=='FROZEN_BEFORE_RECOVERY_CANDIDATE_REPLAY_AND_SCORING','M3_CONFIG_PARENT_STATUS')
            self.tracker_type=accumulator.causal_tracker(tracker_hook)
            self.m3=M3Stage(np,self.gate_type,self.gate_config,recovery,q2_type,read(refs['q2_config']['path']),
                            frozen['parameters'])
        self.reset_sequence(0)

    def reset_sequence(self, first_frame_id):
        self.tracker = self.tracker_type(self.track_config)
        self.gate = self.gate_type(self.gate_config)
        self.last_received_frame = first_frame_id - 1
        if getattr(self,'m3',None) is not None:
            self.m3.reset()
        checked(self.tracker.last_detector is None and all(v is None for v in self.tracker.state.values())
                and all(v is None for v in self.tracker.last_evidence.values())
                and all(not ep.pending and not ep.seen_edges and ep.previous_meta is None
                        for ep in self.gate.by_method.values()), 'VISUAL_SEQUENCE_RESET_INCOMPLETE')

    def infer(self, rgb_path, depth, support, intrinsics, scheduled):
        record = {'scheduled': bool(scheduled), 'status': 'not_scheduled',
                  'frozen_accepted': False, 'accepted_detector_anchor': False,
                  'detector': None, 'prediction_depth': None, 'model_output_counts': None,
                  'input_sha256': sha(rgb_path), 'error': None, 'exception_chain': None}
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
            record.update(status='inference_error', error=repr(exc), exception_chain=traceback.format_exc())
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
        if getattr(self,'m3',None) is not None:
            return self.m3.consume(self.tracker,packet)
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
    def __init__(self, output_dir, run_id, model_path, vision_config_path, mj, *, preflight_dir=None,
                 appearance_config=None, m3_required=False):
        t0 = time.monotonic_ns()
        self.cfg = prepare_vision_runtime(vision_config_path)
        self.mj, self.run_id = mj, run_id
        self.model_path = Path(model_path).resolve()
        self.base = Path(output_dir).resolve()
        self.formal_out = self.base / 'vision'
        self.preflight_out = Path(preflight_dir).resolve() if preflight_dir is not None else None
        if self.preflight_out is not None:
            checked(self.base in self.preflight_out.parents and self.preflight_out != self.formal_out,
                    'PREFLIGHT_VISION_PATH_OUTSIDE_ISOLATION')
        self.cfg_path = Path(vision_config_path).resolve()
        self.cache_root = use_local_caches(self.base)
        cfg = self.cfg
        checked(mj.__version__ == cfg['mujoco_version'] and sha(self.model_path) == cfg['model_sha256'],
                'VISION_MODEL_IDENTITY')
        m3_ref=cfg.get('m3_online_dependencies') if m3_required else None
        checked(not m3_required or m3_ref is not None,'CONTACT_M3_FROZEN_CONFIGURATION_REQUIRED')
        self.c = InferenceConsumer(cfg,self.model_path.parents[2],self.cfg_path.parent.parent,m3_ref)
        self.result_consumer = None
        self.np, self.cv2 = self.c.np, self.c.cv2
        self.renderer_method = load_frozen('obspilot_frozen_e02b_acquisition', cfg['dependencies']['renderer'])
        self.model = mj.MjModel.from_xml_path(str(self.model_path))
        self.d = mj.MjData(self.model)
        self.state_spec = mj.mjtState.mjSTATE_INTEGRATION
        self.full_size = mj.mj_stateSize(self.model, self.state_spec)
        before_renderer = time.monotonic_ns()
        self.camera = self.renderer_method.Capture(mj, self.model, self.d, self.cv2)
        self.appearance = None
        self.last_appearance = None
        if appearance_config is not None:
            from .appearance_support import WorktopAppearance
            self.appearance = WorktopAppearance(self.camera, appearance_config, self.model_path,
                                                cfg['dependencies']['renderer']['path'])
        self.renderer_init_ns = time.monotonic_ns() - before_renderer
        from OpenGL import GL
        gl_renderer = GL.glGetString(GL.GL_RENDERER)
        gl_renderer = gl_renderer.decode('ascii') if gl_renderer is not None else 'unknown'
        checked(any(word in gl_renderer.lower() for word in ('llvmpipe','softpipe','swrast','software')),
                'VISION_SOFTWARE_OPENGL_REQUIRED:' + gl_renderer)
        self.gl_renderer = gl_renderer
        self.w, self.h = cfg['resolution_wh']
        self.support = self.np.ones((self.h,self.w), dtype=bool)
        self.support.setflags(write=False)
        self.warmup_result = None
        self.preflight_completed = False
        self.run_started = False
        self.started_ns, self.closed = t0, False
        self.startup_wall_ns = time.monotonic_ns() - t0
        self.cam_name = cfg['camera_name']
        found = int(self.camera.cam_id)
        checked(self.model.camera(found).name == self.cam_name, 'MODEL_CAMERA_NAME_MISMATCH')
        self.resource_identity = dict(
            process_pid=os.getpid(), consumer_id=id(self.c), detector_id=id(self.c.detector),
            renderer_id=id(self.camera), model_id=id(self.model), camera_data_id=id(self.d),
            numpy_id=id(self.np), cache_root=str(self.cache_root))
        if self.preflight_out is not None:
            self._open_sequence(self.preflight_out, 'PREFLIGHT', -1)
        else:
            self._open_sequence(self.formal_out, 'STANDALONE_PREVIEW' if run_id == PREVIEW_ID else 'RUN', 0)

    def _open_sequence(self, output, stage, first_frame_id):
        self.out, self.sequence_phase, self.first_frame_id = output, stage, first_frame_id
        self.out.mkdir()
        self.sequence = 0
        self.first_source_step = None
        self.rows, self.rows_track = [], []
        self.inference_bus, self.bus = deque(), deque()
        self.result_bus=deque()
        self.c.reset_sequence(first_frame_id)
        for name in ('raw_rgb','raw_depth','capture_states','detection_masks',
                     'track_masks','rejected_proposals','outside_support'):
            (self.out / name).mkdir()
        self.support_path = self.out / 'depth_support.npy'
        self.put_array(self.support_path, self.support)
        self.support_sha = sha(self.support_path)
        self.index = (self.out / 'frames.jsonl').open('x', encoding='utf-8')
        self.predictions = (self.out / 'detections.jsonl').open('x', encoding='utf-8')
        self.tracks = (self.out / 'tracking_q1.jsonl').open('x', encoding='utf-8')
        self.events = (self.out / 'events.jsonl').open('x', encoding='utf-8')
        self.result_log=None
        if self.c.m3 is not None:
            for name in ('base_masks','recovery_support'):
                (self.out/name).mkdir()
            self.result_log=(self.out/'result_delivery.jsonl').open('x',encoding='utf-8')
        self.capture_every_steps = 1_000_000 / (self.cfg['camera_fps'] * self.cfg['physics_step_us'])

    def bind_result_consumer(self, receive):
        checked(self.c.m3 is not None and callable(receive) and self.result_consumer is None,
                'M3_RESULT_RECEIPT_OWNER')
        self.result_consumer=receive

    def frame_uid(self, phase, frame_id):
        return f'{self.run_id}:{phase}:{frame_id}'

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
                                     sequence_phase=row['sequence_phase'], frame_uid=row['frame_uid'],
                                     simulation_time_s=row['source_time_s']))

    def _sample(self, state, simulation_time_s):
        full = self.restore_copy(state, simulation_time_s)
        camera = self.camera
        # Same measurement marker removal and optical display options as frozen SIM-E02-B.
        groups = self.model.geom_group[camera.display_marker_ids].copy()
        self.model.geom_group[camera.display_marker_ids] = 5
        try:
            if self.appearance is not None:
                self.appearance.before_render()
            camera.r.update_scene(self.d,camera=self.cam_name,scene_option=camera.actual)
            if self.appearance is not None:
                self.last_appearance = self.appearance.record()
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
        return (rgb, depth, full, intrinsic, pose, capture_complete)

    def _persist_sample(self, rgb, depth, full, rgb_path, depth_path, state_path):
        bgr = self.cv2.cvtColor(rgb,self.cv2.COLOR_RGB2BGR)
        good, encoded = self.cv2.imencode('.png',bgr)
        checked(bool(good), 'RGB_PNG_ENCODE_FAILED')
        with rgb_path.open('xb') as stream:
            stream.write(encoded.tobytes())
        self.put_array(depth_path,depth)
        self.put_array(state_path,full)
        return bgr

    def warmup(self, state, source_step, simulation_time_s):
        checked(not self.closed and self.sequence_phase == 'PREFLIGHT'
                and self.warmup_result is None and not self.rows, 'WARMUP_PHASE_OR_DUPLICATE')
        warmup = self.out / 'warmup'
        warmup.mkdir()
        begin = time.monotonic_ns()
        rgb, depth, full, intrinsic, pose, complete = self._sample(state, simulation_time_s)
        rgb_path = warmup / 'original.png'
        depth_path = warmup / 'depth_m.npy'
        state_path = warmup / 'integration_state.npy'
        self._persist_sample(rgb, depth, full, rgb_path, depth_path, state_path)
        detection, mask = self.c.infer(rgb_path, depth, self.support, intrinsic, True)
        if mask is not None:
            f = warmup / 'detector_mask.npy'
            self.put_array(f,mask)
            detection['mask'] = {'path':self.ref(f),'sha256':sha(f)}
        ready = detection['status'] in NORMAL_DETECTOR_RETURNS
        result = dict(status='WARMUP_COMPLETE' if ready else 'WARMUP_INFERENCE_FAILED',
                      run_id=self.run_id, frame_id=-2, frame_uid=self.frame_uid('WARMUP',-2),
                      sequence_phase='WARMUP', source_step=source_step, source_time_s=simulation_time_s,
                      clock_domain=CLOCK,warmup_started_ns=begin,warmup_completed_ns=time.monotonic_ns(),
                      capture_started_ns=begin,capture_complete_ns=complete,inference_started_ns=detection.get('inference_started_ns'),
                      inference_complete_ns=detection.get('inference_complete_ns'),detection_status=detection['status'],
                      raw_rgb_path=self.ref(rgb_path),raw_rgb_sha256=sha(rgb_path),
                      raw_depth_path=self.ref(depth_path),raw_depth_sha256=sha(depth_path),
                      integration_state_path=self.ref(state_path),integration_state_sha256=sha(state_path),
                      camera_id=self.cam_name,camera_pose=pose,camera_intrinsics=intrinsic,
                      detection=detection,formal_run_exposure=False,consumer_called=False,native_integrations=0)
        if self.appearance is not None:
            result['appearance'] = self.last_appearance
        write(warmup/'receipt.json',result)
        self.warmup_result = result
        for event in ('warmup_started_ns','capture_complete_ns','inference_started_ns','inference_complete_ns','warmup_completed_ns'):
            self.event(event,result.get(event),result)
        checked(ready, 'VISUAL_WARMUP_INFERENCE_ERROR: ' + (detection['exception_chain'] or str(detection['status'])))
        return result

    def preflight_capture(self, state, source_step, simulation_time_s):
        checked(not self.closed and self.sequence_phase == 'PREFLIGHT' and not self.rows
                and self.warmup_result is not None and self.warmup_result['status'] == 'WARMUP_COMPLETE'
                and source_step == self.warmup_result['source_step']
                and simulation_time_s == self.warmup_result['source_time_s'], 'PREFLIGHT_VISUAL_SEQUENCE_OR_SOURCE')
        row = self._capture(state,source_step,simulation_time_s,'initial_preflight')
        checked(row['detection_status'] in NORMAL_DETECTOR_RETURNS and row['consumer_completed']
                and row['frame_id'] == -1 and row['sequence_phase'] == 'PREFLIGHT'
                and row['capture_state_sha256'] == self.warmup_result['integration_state_sha256'],
                'VISUAL_PREFLIGHT_NOT_READY')
        if self.c.m3 is not None:
            checked(row['accepted_detector_anchor'] and row['m3_calibration_passed']
                    and row['m3_result_consumer_completed'] and all(row['m3_result_available'].values())
                    and self.c.m3.appearance.target is not None,'M3_PREFLIGHT_ANCHOR_AND_CONSUMPTION_REQUIRED')
        self.preflight_completed = True
        return row

    def begin_run(self):
        checked(not self.closed and self.sequence_phase == 'PREFLIGHT' and self.preflight_completed
                and not self.bus and not self.inference_bus and not self.result_bus and len(self.rows) == 1,
                'VISUAL_RUN_BEFORE_END_TO_END_PREFLIGHT')
        checked(self.resource_identity['process_pid'] == os.getpid()
                and self.resource_identity['detector_id'] == id(self.c.detector)
                and self.resource_identity['renderer_id'] == id(self.camera)
                and self.resource_identity['model_id'] == id(self.model),
                'VISUAL_RESOURCES_CHANGED_AT_RUN_TRANSITION')
        preflight_frame_uid = self.rows[0]['frame_uid']
        self._seal_sequence()
        self._open_sequence(self.formal_out,'RUN',0)
        self.run_started = True
        reset = dict(status='RUN_SEQUENCE_READY',sequence_phase='RUN',first_run_frame_id=0,
                     scheduler_reset=self.sequence == 0 and self.first_source_step is None,
                     consumer_history_reset=self.c.last_received_frame == -1,
                     tracker_and_q1_histories_reset=True, preflight_frame_uid=preflight_frame_uid,
                     prior_data_reused_as_formal_exposure=False,resources_reused=True,
                     detector_id=id(self.c.detector),renderer_id=id(self.camera),
                     reset_monotonic_ns=time.monotonic_ns(),**{'resource_identity':self.resource_identity})
        write(self.out/'sequence_reset.json',reset)
        return reset

    def capture(self, state, source_step, simulation_time_s, phase):
        checked(not self.closed and self.sequence_phase in ('RUN','STANDALONE_PREVIEW'),
                'FORMAL_CAPTURE_REQUIRES_RUN_SEQUENCE')
        return self._capture(state,source_step,simulation_time_s,phase)

    def _capture(self, state, source_step, simulation_time_s, phase):
        begin = time.monotonic_ns()
        if self.first_source_step is None:
            self.first_source_step = int(source_step)
        checked(self.due(source_step-self.first_source_step), 'UNSCHEDULED_CAMERA_EXPOSURE')
        rgb, depth, full, intrinsic, pose, capture_complete = self._sample(state,simulation_time_s)
        fid = self.first_frame_id + self.sequence
        pref = f'{fid:06d}'
        rgb_path = self.out / 'raw_rgb' / (pref + '.png')
        depth_path = self.out / 'raw_depth' / (pref + '.npy')
        state_path = self.out / 'capture_states' / (pref + '.npy')
        bgr = self._persist_sample(rgb,depth,full,rgb_path,depth_path,state_path)
        saved = time.monotonic_ns()
        scheduled = self.sequence % self.cfg['detection_stride_regular_frames'] == 0
        row = dict(run_id=self.run_id, frame_id=fid, regular_sample=True, phase=phase,
                   sequence_phase=self.sequence_phase, frame_uid=self.frame_uid(self.sequence_phase,fid),
                   formal_run_exposure=self.sequence_phase == 'RUN',
                   source_step=source_step, source_time_s=simulation_time_s,
                   camera_id=self.cam_name, camera_numeric_id=int(self.camera.cam_id),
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
        if self.appearance is not None:
            row['appearance'] = self.last_appearance
        row['enqueue_ns'] = time.monotonic_ns()
        self.inference_bus.append((rgb_path,depth,self.support,intrinsic,scheduled))
        detection, mask = self.c.infer(*self.inference_bus.popleft())
        prediction_complete = time.monotonic_ns()
        for key in ('inference_started_ns','inference_complete_ns'):
            row[key] = detection.get(key)
        row.update(detection_status=detection['status'],
                   accepted_detector_anchor=detection['accepted_detector_anchor'],
                   prediction_valid=detection['accepted_detector_anchor'])
        detection.update(frame_id=fid,run_id=self.run_id,source_step=source_step,source_time_s=simulation_time_s,
                         sequence_phase=self.sequence_phase, frame_uid=row['frame_uid'],
                         status_available_ns=prediction_complete,mask=self.mask_asset('detection_masks',pref,mask))
        append(self.predictions,detection)
        if (scheduled and detection['status'] not in NORMAL_DETECTOR_RETURNS) or (
                not scheduled and detection['status'] != 'not_scheduled'):
            row.update(frame_dropped=True,consumer_completed=False,delivery_step=None,delivery_time_s=None,
                       published_ns=None,received_ns=None,used_ns=None,processing_completed_ns=None,
                       terminal_reason=detection['error'] or detection['status'])
            append(self.index,row)
            for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns','inference_complete_ns'):
                self.event(stage,row.get(stage),row)
            self.rows.append(row)
            raise RuntimeError('VISUAL_FRAME_INFERENCE_ERROR: ' + (detection['exception_chain'] or str(detection['status'])))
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
        try:
            outputs = self.c.consume(packet)
            checked(tuple(outputs)==('V1','V2') and all('q1_state' in x[0] for x in outputs.values()),
                    'VISUAL_GATE_CONSUMER_CHAIN_INCOMPLETE')
        except Exception:
            row.update(delivery_step=packet['frame']['delivery_step'], delivery_time_s=packet['frame']['delivery_time_s'],
                       published_ns=pub,received_ns=receive,used_ns=use,processing_completed_ns=None,
                       frame_dropped=True, consumer_completed=False, terminal_reason=traceback.format_exc())
            append(self.index,row)
            for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns',
                          'inference_complete_ns','published_ns','received_ns','used_ns'):
                self.event(stage,row.get(stage),row)
            self.rows.append(row)
            raise
        done = time.monotonic_ns()
        row.update(delivery_step=packet['frame']['delivery_step'],delivery_time_s=packet['frame']['delivery_time_s'],
                   published_ns=pub,received_ns=receive,used_ns=use,processing_completed_ns=done,
                   observation_age_at_delivery_sim_s=0.0, observation_age_at_use_sim_s=0.0,
                   camera_step_wait_wall_ns=done-begin, camera_acquisition_wall_ns=capture_complete-begin,
                   enqueue_to_publish_wall_ns=pub-row['enqueue_ns'], publish_to_receive_wall_ns=receive-pub,
                   receive_to_use_wall_ns=use-receive, consumer_compute_wall_ns=done-use,
                   decision_completed_before_simulation_resumes=True, frame_dropped=False,consumer_completed=True,
                   outputs_affect_control=False, tactile_interface=self.cfg['tactile_interface'])
        checked(begin <= capture_complete <= saved <= row['enqueue_ns'] <= pub <= receive <= use <= done,'NON_MONOTONE_VISION_TIMESTAMPS')
        if scheduled:
            checked(row['enqueue_ns'] <= row['inference_started_ns'] <= row['inference_complete_ns'] <= pub,
                    'NON_MONOTONE_INFERENCE_TIMESTAMPS')
        for stage in ('capture_started_ns','capture_complete_ns','enqueue_ns',
                      'inference_started_ns','inference_complete_ns','published_ns',
                      'received_ns','used_ns','processing_completed_ns'):
            self.event(stage,row.get(stage),row)
        result_rows=[]
        public_masks={}
        for method, values in outputs.items():
            record, region, reject, outside = values[:4]
            label = pref + '_' + method
            record.update(run_id=self.run_id,phase=phase,received_ns=receive,used_ns=use,
                          sequence_phase=self.sequence_phase,frame_uid=row['frame_uid'],
                          processing_completed_ns=done,clock_domain=CLOCK,
                          mask=self.mask_asset('track_masks',label,region),
                          rejected_proposal=self.mask_asset('rejected_proposals',label,reject),
                          outside_support=self.mask_asset('outside_support',label,outside if outside.any() else None))
            if self.c.m3 is not None:
                base,layers=values[4:]
                filename=self.out/'recovery_support'/(label+'.npz')
                with filename.open('xb') as stream:
                    self.np.savez_compressed(stream,**{key:layers[key] for key in
                                                       ('appearance','geometry','joint','unknown','search')})
                record.update(base_mask=self.mask_asset('base_masks',label,base),m3_mask=record['mask'],
                              available_mask=record['mask'] if record['available_for_use'] else None,
                              m3_support=dict(path=self.ref(filename),sha256=sha(filename),
                                              support_px={k:int(v.sum()) for k,v in layers.items() if k!='base'}))
                record['m0_shadow']['mask']=record['base_mask']
                public_masks[method]=region.copy() if record['available_for_use'] else None
            result_rows.append(record)
        if self.c.m3 is not None:
            self._deliver_m3(row,result_rows,public_masks)
        append(self.index,row)
        for record in result_rows:
            append(self.tracks,record)
            self.rows_track.append(record)
        self.rows.append(row)
        self.sequence += 1
        return row

    def _deliver_m3(self,row,result_rows,masks):
        checked(self.result_consumer is not None and not self.result_bus,'M3_RESULT_CONSUMER_OR_QUEUE_MISSING')
        row.update(capture_start_ns=row['capture_started_ns'],capture_end_ns=row['capture_complete_ns'],
                   detector_start_ns=row['inference_started_ns'],detector_end_ns=row['inference_complete_ns'],
                   m3_calibration_passed=True,**self.c.m3.times)
        row['publish_ns']=time.monotonic_ns()
        self.result_bus.append((row['frame_uid'],result_rows,masks))
        received_uid,received,received_masks=self.result_bus.popleft()
        row['receive_ns']=time.monotonic_ns()
        checked(received_uid==row['frame_uid'],'M3_RESULT_DELIVERY_FRAME_ID')
        row['consume_ns']=time.monotonic_ns()
        outcome=self.result_consumer(row,received,received_masks)
        row['consume_end_ns']=time.monotonic_ns()
        checked(tuple(outcome)==('V1','V2'),'M3_RESULT_CONSUMPTION_INCOMPLETE')
        row.update(m3_result_consumer_completed=True,m3_result_available={m:x['available'] for m,x in outcome.items()},
                   camera_step_wait_wall_ns=row['consume_end_ns']-row['capture_start_ns'])
        order=[row[k] for k in ('capture_start_ns','capture_end_ns','detector_start_ns','detector_end_ns',
                'tracker_start_ns','tracker_end_ns','M3_start_ns','M3_end_ns','Q1_start_ns','Q1_end_ns',
                'Q2_start_ns','Q2_end_ns','publish_ns','receive_ns','consume_ns','consume_end_ns') if row[k] is not None]
        checked(order==sorted(order),'M3_NON_MONOTONE_RESULT_CLOCK')
        for record in result_rows:
            record.update({key:row[key] for key in ('publish_ns','receive_ns','consume_ns','consume_end_ns')})
        append(self.result_log,dict(frame_uid=received_uid,frame_id=row['frame_id'],run_id=self.run_id,
                 sequence_phase=self.sequence_phase,clock_domain=CLOCK,source_step=row['source_step'],
                 delivery_step=row['delivery_step'],source_time_s=row['source_time_s'],
                 delivery_time_s=row['delivery_time_s'],publish_ns=row['publish_ns'],
                 receive_ns=row['receive_ns'],consume_ns=row['consume_ns'],consume_end_ns=row['consume_end_ns'],
                 consumer='ContactRuntime.accept_m3_result',methods=outcome))
        for stage in ('tracker_start_ns','tracker_end_ns','M3_start_ns','M3_end_ns','Q1_start_ns','Q1_end_ns',
                      'Q2_start_ns','Q2_end_ns','publish_ns','receive_ns','consume_ns','consume_end_ns'):
            self.event(stage,row[stage],row)

    def _seal_sequence(self):
        for stream in (self.index,self.predictions,self.tracks,self.events,self.result_log):
            if stream is not None:
                stream.close()
        rows = self.rows
        completed = [x for x in rows if x['consumer_completed']]
        scheduled = [x for x in rows if x['detection_scheduled'] and x['inference_complete_ns'] is not None]
        inference = [x['inference_complete_ns']-x['inference_started_ns'] for x in scheduled]
        waits = [x['camera_step_wait_wall_ns'] for x in completed]
        parts = {
            'capture': [x['camera_acquisition_wall_ns'] for x in completed],
            'enqueue_to_inference_start': [x['inference_started_ns']-x['enqueue_ns'] for x in scheduled],
            'inference': inference,
            'publish_to_receive': [x['publish_to_receive_wall_ns'] for x in completed],
            'sample_to_publish': [x['published_ns']-x['capture_started_ns'] for x in completed],
            'sample_to_receive': [x['received_ns']-x['capture_started_ns'] for x in completed],
            'sample_to_use': [x['used_ns']-x['capture_started_ns'] for x in completed],
            'sample_to_processing_complete': [x['processing_completed_ns']-x['capture_started_ns'] for x in completed],
            'estimator_compute': [x['consumer_compute_wall_ns'] for x in completed],
            'physics_lockstep_wait': waits if self.sequence_phase=='RUN' else [],
        }
        def stat(values):
            return {'samples': len(values), 'min_ns': min(values), 'max_ns': max(values),
                    'sum_ns': sum(values), 'median_ns': float(self.np.median(values))} if values else {'samples':0}
        if self.sequence_phase == 'PREFLIGHT':
            status = 'SAME_PROCESS_VISUAL_PREFLIGHT_COMPLETE' if self.preflight_completed else 'VISUAL_PREFLIGHT_STOPPED'
        elif self.sequence_phase == 'STANDALONE_PREVIEW':
            status = 'PREVIEW_COMPLETE' if len(completed)==1 else 'PREVIEW_FAILED'
        else:
            status = 'ONLINE_VISUAL_SESSION_CLOSED' if completed else 'NO_ONLINE_FRAMES'
        summary = dict(status=status, run_id=self.run_id, sequence_phase=self.sequence_phase,
                       resource_identity=self.resource_identity, nominal_camera_fps=self.cfg['camera_fps'],
                       nominal_yolo_hz=self.cfg['camera_fps']/self.cfg['detection_stride_regular_frames'],
                       tracker_and_q1='each causally received frame, two methods, diagnostic only',
                       m3_in_same_process=self.c.m3 is not None,
                       m3_result_delivery='post-Q2 FIFO to ContactRuntime' if self.c.m3 is not None else None,
                       camera_name=self.cam_name, camera_numeric_id=int(self.camera.cam_id),
                       acquisition_source=self.cfg['dependencies']['renderer'],
                       implemented_display_groups=self.cfg['render_group_ids'],
                       clock_domain=CLOCK, delivery_policy=self.cfg['delivery_policy'],frame_count=len(rows),
                       yolo_scheduled=len(scheduled),yolo_detection_count=sum(x['detection_status'] in
                       ('qualified_anchor','accepted_mask_quality_failed') for x in rows),
                       anchor_count=sum(x['accepted_detector_anchor'] for x in rows),
                       inference_error_count=sum(x['detection_status']=='inference_error' for x in rows),
                       frames_used=len(completed),dropped_frames=len(rows)-len(completed),
                       frozen_vis_thresholds=self.c.detector.provenance,
                       viz_adapter_mj_step_calls=0,new_mj_steps=0 if self.sequence_phase != 'RUN' else None,
                       truth_files_used_by_predictor=0, estimator_outputs_used_for_motion=False,
                       startup_wall_ns=self.startup_wall_ns, detector_model_load_ns=self.c.model_load_ns,
                       detector_dependency_import_ns=self.c.detector_dependency_import_ns,
                       renderer_init_ns=self.renderer_init_ns, warmup=self.warmup_result,
                       wall_budget_samples_ns={key:stat(values) for key,values in parts.items()},
                       gl_renderer=self.gl_renderer, near_plane=self.camera.near_scope,
                       tactile_interface=self.cfg['tactile_interface'],
                       v1_updates=sum(x['method']=='V1' and x['tracker_valid'] for x in self.rows_track),
                       v2_updates=sum(x['method']=='V2' and x['tracker_valid'] for x in self.rows_track),
                       q1_counts={method:{s:sum(x['method']==method and x['q1_state']==s for x in self.rows_track)
                                         for s in ('VALID','UNCERTAIN','REJECTED')} for method in ('V1','V2')},
                       q2_counts={method:{state:sum(rec['method']==method and rec.get('q2_state')==state
                                         for rec in self.rows_track) for state in ('VALID','UNKNOWN','REJECTED')}
                                  for method in ('V1','V2')} if self.c.m3 is not None else None,
                       m3_updates={method:sum(rec['method']==method and rec['m3_update'] for rec in self.rows_track)
                                   for method in ('V1','V2')} if self.c.m3 is not None else None,
                       state_scope='acquisition MjData is separate; no physics integration or actuation')
        write(self.out/'vision_summary.json',summary)
        return summary

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            return self._seal_sequence()
        finally:
            self.camera.close()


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
