#!/usr/bin/env python3
"""Standalone ROS1 subscriber. Only an explicit save command writes a view.

No project runtime imports, device access, publishers, services or launch calls.
The .rosmsg files are lossless ROS serialization; .npy preserves pixel dtype.
"""
import argparse
from collections import deque
import datetime as dt
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import socket
import threading
import time
import uuid
import sys

# Bound this process alongside the live camera and control UI. No ROS or
# robot configuration is changed by these local library thread defaults.
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np


# User-selected local storage; ROS/runtime logs have a separate destination.
DEFAULT_ROOT = Path(__file__).resolve().parents[1] / 'picture' / 'rgbd_upstream_sessions'


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def digest(data):
    return hashlib.sha256(data).hexdigest()


def jsonable(value):
    """Keep seconds/nanoseconds as integers; JSON never silently emits NaN."""
    if hasattr(value, '__slots__'):
        return {key: jsonable(getattr(value, key)) for key in value.__slots__}
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return {'nonfinite_float': repr(value)}
    return value


def json_bytes(value):
    return (json.dumps(jsonable(value), ensure_ascii=False, indent=2,
                       sort_keys=True, allow_nan=False) + '\n').encode('utf-8')


def image_array(msg):
    """Decode without cv_bridge conversion, quantization or dropping precision.

    Row padding remains in the authoritative serialized Image. Array pixels
    retain original byte order, including floating point NaN bit patterns.
    """
    types = {'bgr8': ('u1', 3), 'rgb8': ('u1', 3), 'bgra8': ('u1', 4),
             'rgba8': ('u1', 4), 'mono8': ('u1', 1), 'mono16': ('u2', 1)}
    spec = types.get(msg.encoding)
    if spec is None:
        match = re.fullmatch(r'(8|16|32|64)(U|S|F)C([1-4])', msg.encoding)
        if not match:
            raise ValueError('unsupported array encoding: ' + msg.encoding)
        bits, kind, channels = match.groups()
        spec = ({'U': 'u', 'S': 'i', 'F': 'f'}[kind] + str(int(bits) // 8),
                int(channels))
    dtype = np.dtype(('>' if msg.is_bigendian else '<') + spec[0])
    channels = spec[1]
    if (msg.width <= 0 or msg.height <= 0
            or msg.step < msg.width * channels * dtype.itemsize
            or len(msg.data) != msg.height * msg.step):
        raise ValueError('invalid Image dimensions, step or payload length')
    shape = (msg.height, msg.width) + ((channels,) if channels != 1 else ())
    strides = (msg.step, channels * dtype.itemsize) + ((dtype.itemsize,) if channels != 1 else ())
    return np.ndarray(shape, dtype=dtype, buffer=msg.data, strides=strides).copy()


def geometry_contract(cfg):
    """The exact geometry fields used by the capture compatibility guard."""
    rt = cfg.get('runtime_profile', {})
    return {
        'parameters': {k: cfg.get(k) for k in (
            'width', 'height', 'frame_id', 'color_topic', 'depth_topic',
            'fx', 'fy', 'cx', 'cy', 'depth_scale', 'simulate', 'align_depth_to_color')},
        'profile': {k: rt.get(k) for k in (
            'source', 'device', 'geometry_intrinsics', 'geometry_intrinsics_source',
            'depth_scale_m_per_unit', 'depth_scale_source', 'alignment', 'rectification',
            'geometry_activation_stamp_ns', 'color_projection_correction', 'publication')},
    }


def geometry_signature(cfg):
    return digest(json_bytes(geometry_contract(cfg)))


def ns(msg):
    return msg.header.stamp.to_nsec()


def header_record(msg):
    return {'stamp_ns': ns(msg), 'stamp': jsonable(msg.header.stamp),
            'frame_id': msg.header.frame_id, 'seq': msg.header.seq}


def select_pair(rgb, depth, trigger_mono, trigger_ns, now_mono, now_ns, max_age_ns, slop_ns):
    def eligible(entry):
        received, _, msg = entry
        stamp = ns(msg)
        return (received >= trigger_mono and now_mono - received <= max_age_ns / 1e9
                and (stamp == 0 or (trigger_ns <= stamp <= now_ns + 10**6
                                     and now_ns - stamp <= max_age_ns)))
    pairs = [(r, d) for r in rgb if eligible(r) for d in depth if eligible(d)]
    if not pairs:
        return None
    # Prefer a close source-clock pair, then the most recent one. A missing
    # source clock cannot become an apparently exact pair through 0 == 0.
    def distance(pair):
        a, b = ns(pair[0][2]), ns(pair[1][2])
        return abs(a - b) if a and b else 2**63
    pairs.sort(key=lambda p: (distance(p) > slop_ns, -min(p[0][0], p[1][0]), distance(p)))
    return pairs[0]


class Store:
    def __init__(self, root):
        self.root = Path(root).expanduser().resolve()
        if not self.root.parent.is_dir():
            raise ValueError('output parent does not exist; this tool cannot locate a WSL filesystem')
        self.root.mkdir(exist_ok=True)
        self.device = self.root.stat().st_dev

    def check(self):
        if not self.root.is_dir() or self.root.stat().st_dev != self.device:
            raise RuntimeError('output filesystem unavailable or changed; no fallback')
        if shutil.disk_usage(self.root).free < 128 * 1024**2:
            raise RuntimeError('less than 128 MiB free; capture stopped without cleanup')

    def reserve(self, scene, view):
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', scene):
            raise ValueError('scene must be a single safe directory name')
        if view not in ('view_A', 'view_B'):
            raise ValueError('view must be view_A or view_B')
        self.check()
        folder = self.root / scene
        folder.mkdir(exist_ok=True)
        if folder.is_symlink():
            raise ValueError('scene directory may not be a symlink')
        target = folder / view
        target.mkdir()  # Exclusive, including across processes. Never overwrite.
        return target


class Writer:
    def __init__(self, folder, guard=None):
        self.folder, self.files, self.guard = folder, {}, guard

    def write(self, name, data):
        if self.guard:
            self.guard()
        path = self.folder / name
        path.parent.mkdir(exist_ok=True)
        with path.open('xb') as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        if digest(path.read_bytes()) != digest(data):
            raise IOError('readback SHA256 mismatch: ' + name)
        self.files[name] = {'bytes': len(data), 'sha256': digest(data)}

    def message(self, name, msg, topic, receive=None):
        data = io.BytesIO()
        msg.serialize(data)
        self.write(name + '.rosmsg', data.getvalue())
        definition = 'definitions/' + msg._type.replace('/', '_') + '.msg'
        if definition not in self.files:
            self.write(definition, msg._full_text.encode())
        row = {'topic': topic, 'type': msg._type, 'md5sum': msg._md5sum,
               'serialized': name + '.rosmsg',
               'publisher_callerid': (getattr(msg, '_connection_header', None) or {}).get('callerid')}
        if hasattr(msg, 'header'):
            row.update(header_record(msg))
        if receive is not None:
            row.update(received_monotonic_sec=receive[0], received_ros_ns=receive[1])
        return row

    def image(self, name, entry, topic, issues):
        msg = entry[2]
        row = self.message(name, msg, topic, entry)
        row.update(encoding=msg.encoding, width=msg.width, height=msg.height,
                   step=msg.step, is_bigendian=msg.is_bigendian,
                   data_sha256=digest(bytes(msg.data)))
        try:
            array = image_array(msg)
            data = io.BytesIO()
            np.save(data, array, allow_pickle=False)
            self.write(name + '.npy', data.getvalue())
            row.update(array=name + '.npy', dtype=array.dtype.str, shape=list(array.shape))
            if name == 'rgb' and msg.encoding in ('bgr8', 'rgb8'):
                import cv2
                cv2.setNumThreads(1)
                bgr = array if msg.encoding == 'bgr8' else array[:, :, ::-1]
                ok, png = cv2.imencode('.png', bgr)
                if ok:
                    self.write('rgb.png', png.tobytes())
                    row['png'] = 'rgb.png (standard RGB PNG; npy retains original channel order)'
        except (ValueError, TypeError) as exc:
            issues.append(name + '_array_unavailable: ' + str(exc))
        return row


class Collector:
    def __init__(self, args):
        import rospy
        import rosgraph
        import tf2_ros
        from sensor_msgs.msg import Image, CameraInfo, JointState
        from tf2_msgs.msg import TFMessage
        self.ros, self.args = rospy, args
        self.store = Store(args.output_root)
        self.lock = threading.Lock()
        self.buffers = {k: deque(maxlen=256 if k == 'joints' else 8)
                        for k in ('rgb', 'depth', 'rgb_info', 'depth_info', 'joints')}
        self.dynamic_tf, self.static_tf = deque(maxlen=256), {}
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(15))
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        self.master = rosgraph.Master(rospy.get_name())
        self.scene = args.scene or self.new_name()
        self.saved_views = 0
        cfg = rospy.get_param('/camera', {})
        self.topics = {
            'rgb': args.rgb_topic or cfg.get('color_topic', '/supervisor/camera/color/image_raw'),
            'depth': args.depth_topic or cfg.get('depth_topic', '/supervisor/camera/depth/image_raw'),
            'rgb_info': cfg.get('camera_info_topic', '/supervisor/camera/color/camera_info'),
            'depth_info': args.depth_info_topic,
            'joints': '/alicia_d/accepted_joint_states',
        }
        self.subscribers = []
        for key, topic in self.topics.items():
            kind = Image if key in ('rgb', 'depth') else JointState if key == 'joints' else CameraInfo
            self.subscribers.append(rospy.Subscriber(
                topic, kind, self.receive, callback_args=key, queue_size=2 if kind == Image else 32,
                buff_size=4 * 1024**2 if kind == Image else 65536))
        for topic in ('/tf', '/tf_static'):
            self.subscribers.append(rospy.Subscriber(
                topic, TFMessage, self.receive_tf, callback_args=topic, queue_size=50))

    @staticmethod
    def new_name():
        return 'scene_' + dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ_') + uuid.uuid4().hex[:8]

    def receive(self, msg, key):
        entry = (time.monotonic(), self.ros.Time.now().to_nsec(), msg)
        with self.lock:
            self.buffers[key].append(entry)

    def receive_tf(self, msg, topic):
        entry = (time.monotonic(), self.ros.Time.now().to_nsec(), msg)
        with self.lock:
            if topic == '/tf_static':
                caller = (msg._connection_header or {}).get('callerid')
                for transform in msg.transforms:
                    self.static_tf[(caller, transform.header.frame_id, transform.child_frame_id)] = (
                        entry[0], entry[1], caller, transform)
            else:
                self.dynamic_tf.append(entry)

    def snapshot(self):
        cam = self.ros.get_param('/camera', {})
        hand = self.ros.get_param('/handeye', {})
        model = self.ros.get_param('/robot_description', '')
        file_path, raw, error = hand.get('calibration_file'), None, None
        if file_path:
            try:
                path = Path(os.path.expandvars(file_path)).expanduser()
                if path.stat().st_size > 4 * 1024**2:
                    raise ValueError('calibration file exceeds 4 MiB')
                raw = path.read_bytes()
            except (OSError, ValueError) as exc:
                error = str(exc)
        pubs, subs, _ = self.master.getSystemState()
        relevant = set(self.topics.values()) | {'/tf', '/tf_static'}
        return {'read_utc': utc_now(), 'read_ros_ns': self.ros.Time.now().to_nsec(),
                'camera': cam, 'handeye': hand, 'robot_description_sha256': digest(model.encode()),
                'calibration': {'path': file_path, 'sha256': digest(raw) if raw is not None else None,
                                'error': error, 'validation_status': 'not_independently_verified'},
                'publishers': {t: nodes for t, nodes in pubs if t in relevant},
                'tf_joint_subscriptions': {t: nodes for t, nodes in subs
                                           if t == '/alicia_d/accepted_joint_states'},
                '_calibration_bytes': raw, '_model': model}

    @staticmethod
    def public_snapshot(snapshot):
        return {key: value for key, value in snapshot.items() if not key.startswith('_')}

    def status(self):
        snapshot = self.snapshot()
        with self.lock:
            streams = {key: {'received_in_buffer': len(values),
                             'latest': header_record(values[-1][2]) if values else None,
                             'receive_age_sec': time.monotonic() - values[-1][0] if values else None}
                       for key, values in self.buffers.items()}
        cfg = snapshot['camera']
        return {'scene': self.scene, 'output_root': str(self.store.root),
                'filesystem_device': self.store.device,
                'free_gib': shutil.disk_usage(self.store.root).free / 1024**3,
                'topics': self.topics, 'streams': streams,
                'geometry': {k: cfg.get(k) for k in ('width', 'height', 'frame_id', 'fx', 'fy',
                                                   'cx', 'cy', 'depth_scale', 'intrinsics_source')},
                'publishers': snapshot['publishers'], 'calibration': snapshot['calibration'],
                'registration_verified': False,
                'saved_views_by_this_process': self.saved_views}

    def lookup(self, source, stamp, target=None):
        target = target or self.args.base_frame
        if not source or stamp.to_nsec() <= 0:
            return None, {'available': False, 'reason': 'missing frame or positive source timestamp'}
        try:
            transform = self.tf.lookup_transform(target, source, stamp, self.ros.Duration(.25))
            q = transform.transform.rotation
            t = transform.transform.translation
            x, y, z, w = q.x, q.y, q.z, q.w
            norm = x*x+y*y+z*z+w*w
            if (not math.isfinite(norm) or norm <= 1e-12
                    or not all(math.isfinite(v) for v in (t.x, t.y, t.z))):
                raise ValueError('invalid TF rotation or translation')
            s = 2.0 / norm
            matrix = [[1-s*(y*y+z*z), s*(x*y-z*w), s*(x*z+y*w), t.x],
                      [s*(x*y+z*w), 1-s*(x*x+z*z), s*(y*z-x*w), t.y],
                      [s*(x*z-y*w), s*(y*z+x*w), 1-s*(x*x+y*y), t.z], [0, 0, 0, 1]]
            return transform, {'available': True, 'source_frame': source, 'target_frame': target,
                               'requested_stamp_ns': stamp.to_nsec(), 'returned_stamp_ns': ns(transform),
                               'lookup': 'requested image time; interpolation allowed; no latest fallback',
                               'direction': 'p_target = T_target_from_source @ p_source',
                               'translation_unit': 'm', 'T_target_from_source': matrix,
                               'transform': jsonable(transform)}
        except Exception as exc:
            return None, {'available': False, 'source_frame': source, 'target_frame': target,
                          'requested_stamp_ns': stamp.to_nsec(), 'reason': str(exc)}

    def geometry(self, pair, before, after, issues):
        cfg, rt = after['camera'], after['camera'].get('runtime_profile', {})
        stable = geometry_signature(before['camera']) == geometry_signature(cfg)
        if not stable:
            issues.append('camera_geometry_changed_during_capture')
        intrinsic = rt.get('geometry_intrinsics', {})
        frames_match = all(e[2].header.frame_id == cfg.get('frame_id') for e in pair)
        dims_match = all((e[2].width, e[2].height) ==
                         (intrinsic.get('width'), intrinsic.get('height')) for e in pair)
        binding = (self.topics['rgb'] == cfg.get('color_topic')
                   and self.topics['depth'] == cfg.get('depth_topic')
                   and all(after['publishers'].get(self.topics[k]) == ['/supervisor_camera']
                           for k in ('rgb', 'depth')))
        activation = rt.get('geometry_activation_stamp_ns')
        try:
            generation_matches = activation is not None and all(ns(e[2]) >= int(activation) for e in pair)
        except (ValueError, TypeError):
            generation_matches = False
        valid_k = all(isinstance(intrinsic.get(k), (int, float)) and math.isfinite(intrinsic[k])
                      for k in ('fx', 'fy', 'cx', 'cy')) and intrinsic.get('fx', 0) > 0 and intrinsic.get('fy', 0) > 0
        bound = stable and frames_match and dims_match and binding and generation_matches and valid_k
        if not bound:
            issues.append('runtime_intrinsics_not_bound_to_saved_images')
        scale = rt.get('depth_scale_m_per_unit')
        valid_scale = isinstance(scale, (int, float)) and math.isfinite(scale) and scale > 0
        if pair[1][2].encoding == '32FC1':
            scale, scale_source, valid_scale = 1.0, 'ROS float depth meters convention', True
        else:
            scale_source = rt.get('depth_scale_source')
            valid_scale = (valid_scale and bound and scale_source == 'sdk_depth_sensor'
                           and cfg.get('depth_scale') == scale)
        if not valid_scale:
            issues.append('depth_scale_unconfirmed')
        if pair[1][2].encoding not in ('16UC1', '32FC1'):
            issues.append('unsupported_depth_geometry_encoding')
        alignment = rt.get('alignment', {})
        aligned = bound and alignment.get('enabled') is True and alignment.get('target_stream') == 'color'
        if not aligned:
            issues.append('rgb_depth_alignment_unconfirmed')
        if cfg.get('simulate') is not False or rt.get('source') != 'realsense_active_profile':
            issues.append('real_camera_source_unconfirmed')
        k = [[intrinsic.get('fx'), 0, intrinsic.get('cx')],
             [0, intrinsic.get('fy'), intrinsic.get('cy')], [0, 0, 1]]
        return {'source': '/camera/runtime_profile (parameter snapshot; not a CameraInfo message)',
                'before_after_stable': stable, 'bound_to_saved_images': bound,
                'geometry_activation_stamp_ns': activation, 'intrinsics': intrinsic, 'K': k,
                'rgb_and_depth_share_reported_intrinsics': aligned,
                'depth_scale_m_per_unit': scale, 'depth_scale_confirmed': valid_scale,
                'depth_scale_source': scale_source, 'conversion': 'depth_m = saved_value * depth_scale_m_per_unit',
                'alignment': alignment, 'alignment_confirmed_from_runtime_profile': aligned,
                'rectification': rt.get('rectification'), 'depth_filters': rt.get('depth_filters'),
                'stationary_temporal_snapshot': rt.get('stationary_temporal'),
                'upstream_note': 'Exact received depth values. Upstream alignment, filtering, clipping and '
                                 'rectification cannot be undone. This is not unprocessed sensor-native depth.',
                'publication_clock': rt.get('publication')}

    def save(self, view):
        # This function is invoked ONLY by the two explicit human commands.
        started = time.monotonic()
        trigger = {'utc': utc_now(), 'ros_ns': self.ros.Time.now().to_nsec(),
                   'monotonic_sec': started, 'command': 'save ' + view[-1], 'automatic': False}
        if (self.store.root / self.scene / view).exists():
            raise FileExistsError('view already exists; use new or another scene; nothing overwritten')
        before = self.snapshot()
        pair, deadline = None, time.monotonic() + self.args.wait_sec
        while time.monotonic() < deadline and not self.ros.is_shutdown():
            with self.lock:
                pair = select_pair(self.buffers['rgb'], self.buffers['depth'], started, trigger['ros_ns'],
                                   time.monotonic(), self.ros.Time.now().to_nsec(),
                                   int(self.args.max_age_sec*1e9), int(self.args.sync_slop_sec*1e9))
            if pair and ns(pair[0][2]) and ns(pair[1][2]) and abs(ns(pair[0][2])-ns(pair[1][2])) <= self.args.sync_slop_sec*1e9:
                break
            time.sleep(.02)
        if pair is None:
            raise RuntimeError('no fresh post-command RGB/depth pair; no view saved; camera was not started')
        # Allow nearby measured feedback, TF and delayed read diagnostics to
        # arrive. The chosen image messages remain frozen throughout this wait.
        time.sleep(.6)
        after = self.snapshot()
        issues = []
        rgb, depth = pair[0][2], pair[1][2]
        skew = abs(ns(rgb)-ns(depth)) if ns(rgb) and ns(depth) else None
        if skew is None or skew > self.args.sync_slop_sec*1e9:
            issues.append('rgb_depth_source_timestamps_missing_or_outside_sync_budget')
        geometry = self.geometry(pair, before, after, issues)
        with self.lock:
            joints = min(self.buffers['joints'], key=lambda e: abs(ns(e[2])-ns(rgb)), default=None)
            infos = {k: min(self.buffers[k], key=lambda e: abs(ns(e[2])-ns(rgb)), default=None)
                     for k in ('rgb_info', 'depth_info')}
            static = list(self.static_tf.values())
            dynamic = [e for e in self.dynamic_tf if abs(e[0]-pair[0][0]) <= .5]
        joint_dt = abs(ns(joints[2])-ns(rgb)) if joints and ns(rgb) and ns(joints[2]) else None
        measured = bool(joints and joints[2].header.frame_id == 'sdk_measured'
                        and (joints[2]._connection_header or {}).get('callerid') == '/alicia_d_driver_node'
                        and len(joints[2].name) == len(joints[2].position) > 0
                        and all(math.isfinite(x) for x in joints[2].position))
        if not measured or joint_dt is None or joint_dt > self.args.joint_slop_sec*1e9:
            issues.append('measured_joints_missing_invalid_or_outside_time_budget')
        transforms = {key: self.lookup(msg.header.frame_id, msg.header.stamp)
                      for key, msg in (('rgb', rgb), ('depth', depth))}
        for key, (_, record) in transforms.items():
            if not record['available']:
                issues.append(key + '_image_time_tf_unavailable')
        if (before['calibration']['sha256'] != after['calibration']['sha256']
                or before['handeye'] != after['handeye']
                or before['robot_description_sha256'] != after['robot_description_sha256']):
            issues.append('calibration_or_robot_model_changed_during_capture')
        if after['_calibration_bytes'] is None:
            issues.append('handeye_calibration_file_unavailable')
        # A filename/TF/file hash match is not an accuracy validation.
        issues.extend(['calibration_accuracy_not_independently_verified',
                       'exposure_time_and_physical_scene_stationarity_not_verified'])
        exact_read = None
        try:
            diagnostic = self.ros.get_param('/camera_read_diagnostics', {})
            payload = json.loads(diagnostic.get('payload_json', '{}'))
            exact_read = next((e for e in payload.get('entries', [])
                               if e.get('source_stamp_ns') == ns(rgb) == ns(depth)
                               and str(e.get('geometry_activation_stamp_ns')) ==
                               str(geometry['geometry_activation_stamp_ns'])), None)
        except (ValueError, TypeError):
            pass
        destination = self.store.reserve(self.scene, view)
        writer = Writer(destination, self.store.check)
        writer.write('STARTED.json', json_bytes({'trigger': trigger, 'status': 'incomplete_until_manifest_exists'}))
        try:
            images = {k: writer.image(k, e, self.topics[k], issues) for k, e in zip(('rgb', 'depth'), pair)}
            joint_record = None
            if joints:
                joint_record = writer.message('joint_state', joints[2], self.topics['joints'], joints)
                joint_record.update(values=jsonable(joints[2]), offset_from_rgb_ns=joint_dt,
                                    measured_source_confirmed=measured,
                                    within_budget=joint_dt is not None and joint_dt <= self.args.joint_slop_sec*1e9,
                                    units='ROS JointState: revolute radians; prismatic meters; see saved robot_model.urdf',
                                    note='nearest received actual feedback sample; not interpolated or commanded position')
            info_records = {}
            for key, entry in infos.items():
                info_records[key] = None
                if entry:
                    info_records[key] = writer.message(key, entry[2], self.topics[key], entry)
                    info_records[key]['values'] = jsonable(entry[2])
                    info_records[key]['used_as_intrinsics'] = False
            for key, (msg, record) in transforms.items():
                if msg:
                    record['message'] = writer.message('T_base_from_' + key, msg, 'TF lookup result')
            tf_records = []
            for i, entry in enumerate(dynamic):
                tf_records.append(writer.message('tf_dynamic_%03d' % i, entry[2], '/tf', entry))
            for i, entry in enumerate(static):
                row = writer.message('tf_static_%03d' % i, entry[3], '/tf_static')
                row.update(publisher_callerid=entry[2], received_monotonic_sec=entry[0], received_ros_ns=entry[1])
                tf_records.append(row)
            if after['_calibration_bytes'] is not None:
                writer.write('handeye_calibration.yaml', after['_calibration_bytes'])
            if after['_model']:
                writer.write('robot_model.urdf', after['_model'].encode())
            writer.write('parameters_before.json', json_bytes(self.public_snapshot(before)))
            writer.write('parameters_after.json', json_bytes(self.public_snapshot(after)))
            writer.write('collector_source.py', Path(__file__).read_bytes())
            metadata = {'schema': 'standalone_dual_view_rgbd_v1', 'scene': self.scene, 'view': view,
                        'saved_utc': utc_now(), 'trigger': trigger, 'images': images,
                        'synchronization': {'rgb_depth_skew_ns': skew,
                                            'rgb_depth_budget_sec': self.args.sync_slop_sec,
                                            'joint_budget_sec': self.args.joint_slop_sec,
                                            'exact_stamp_matched_device_read_diagnostic': exact_read,
                                            'equal_host_timestamps_do_not_prove_simultaneous_exposure': True},
                        'camera_geometry': geometry, 'joint_state': joint_record,
                        'camera_info_messages': info_records,
                        'camera_to_base_transforms': {k: record for k, (_, record) in transforms.items()},
                        'tf_source_evidence': tf_records, 'calibration': after['calibration'],
                        'robot_description_sha256': after['robot_description_sha256'],
                        'quality': {'status': 'incomplete_for_verified_registration',
                                    'registration_verified': False, 'issues': sorted(set(issues)),
                                    'object_mask': 'not_generated',
                                    'scene_correspondence': 'human scene label only; no stability or overlap guarantee'},
                        'storage': {'absolute_path': str(destination), 'device': self.store.device,
                                    'same_as_wsl_path': False, 'fallback_used': False},
                        'timing': {'trigger_to_before_write_sec': time.monotonic()-started}}
            writer.write('metadata.json', json_bytes(metadata))
            self.store.check()
            writer.write('manifest.json', json_bytes({'status': 'saved_and_sha256_readback_verified',
                                                      'registration_verified': False, 'files': writer.files.copy()}))
            self.saved_views += 1
            print('已保存 {}；配准验证未完成。'.format(destination), flush=True)
            return destination
        except Exception as exc:
            print('保存未完成，保留现场目录 {}：{}'.format(destination, exc), flush=True)
            raise

    def preview(self):
        import cv2
        cv2.setNumThreads(1)
        print('预览：A/B 保存一个视角，N 换新场景，Q 退出。深度伪彩色仅供显示。', flush=True)
        try:
            while not self.ros.is_shutdown():
                with self.lock:
                    latest = {k: self.buffers[k][-1] if self.buffers[k] else None for k in ('rgb', 'depth')}
                for key, entry in latest.items():
                    if not entry:
                        continue
                    try:
                        msg = entry[2]
                        array = image_array(msg)
                        if key == 'rgb':
                            if msg.encoding == 'rgb8':
                                array = array[:, :, ::-1]
                            if msg.encoding not in ('rgb8', 'bgr8'):
                                continue
                        else:
                            valid = np.isfinite(array) & (array > 0)
                            upper = np.percentile(array[valid], 95) if np.any(valid) else 1
                            array = cv2.applyColorMap(np.clip(np.nan_to_num(array.astype(float))
                                                             * (255/max(upper, 1)), 0, 255).astype('uint8'),
                                                      cv2.COLORMAP_TURBO)
                        array = cv2.resize(array, (640, 480))
                        age = time.monotonic()-entry[0]
                        cv2.putText(array, '{} age={:.2f}s {}'.format(key, age, self.scene), (8, 22),
                                    cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
                        cv2.imshow('RGB-D ' + key + (' PREVIEW ONLY' if key == 'depth' else ''), array)
                    except ValueError:
                        continue
                key = cv2.waitKey(50) & 0xff
                if key in (ord('a'), ord('A'), ord('b'), ord('B')):
                    # Consume queued repeated keys before returning to preview.
                    self.command('save ' + chr(key).upper())
                    while cv2.waitKey(1) != -1:
                        pass
                elif key in (ord('n'), ord('N')):
                    self.command('new')
                elif key in (ord('q'), ord('Q'), 27):
                    break
        finally:
            cv2.destroyAllWindows()

    def command(self, command):
        command = command.strip().lower()
        try:
            if command in ('save a', 'save b'):
                self.save('view_' + command[-1].upper())
            elif command == 'new':
                self.scene = self.new_name()
                print('新场景：' + self.scene, flush=True)
            elif command == 'status':
                print(json_bytes(self.status()).decode(), flush=True)
            elif command in ('quit', 'q', 'exit'):
                return False
            elif command:
                print('指令：save A / save B / new / status / quit；只有 save 指令保存视角。', flush=True)
        except (OSError, RuntimeError, ValueError) as exc:
            print('未保存新视角：' + str(exc), flush=True)
        return True


def legacy_main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--scene', help='optional scene name; existing view_A/view_B cannot be overwritten')
    parser.add_argument('--rgb-topic')
    parser.add_argument('--depth-topic')
    parser.add_argument('--depth-info-topic', default='/supervisor/camera/depth/camera_info')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--sync-slop-sec', type=float, default=.03)
    parser.add_argument('--joint-slop-sec', type=float, default=.05)
    parser.add_argument('--max-age-sec', type=float, default=.75)
    parser.add_argument('--wait-sec', type=float, default=3)
    parser.add_argument('--inspect', action='store_true', help='read-only inspect; no views saved; exit after 2 seconds')
    parser.add_argument('--preview', action='store_true', help='optional OpenCV preview with explicit A/B save keys')
    args = parser.parse_args()
    if any(not math.isfinite(v) or v <= 0 for v in (
            args.sync_slop_sec, args.joint_slop_sec, args.max_age_sec, args.wait_sec)):
        parser.error('time budgets must be finite and positive')
    if args.scene and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', args.scene):
        parser.error('invalid scene name')
    if args.preview and not os.environ.get('DISPLAY'):
        parser.error('--preview needs DISPLAY; omit it for terminal commands')
    # Do not create logs in ~/.ros or silently fall back if a mount disappears.
    store = Store(args.output_root)
    store.check()
    logs = store.root / '_logs'
    logs.mkdir(exist_ok=True)
    os.environ['ROS_LOG_DIR'] = str(logs)
    socket.setdefaulttimeout(4)
    import rospy
    rospy.init_node('standalone_dual_view_rgbd', anonymous=True, disable_rosout=True)
    collector = Collector(args)
    try:
        if args.inspect:
            time.sleep(2)
            print(json_bytes(collector.status()).decode(), flush=True)
        elif args.preview:
            collector.preview()
        else:
            print('只订阅已有数据，等待明确指令；save A / save B / new / status / quit。\n'
                  '目录：{}\n场景：{}'.format(store.root, collector.scene), flush=True)
            while not rospy.is_shutdown():
                try:
                    command = input('RGB-D> ')
                except EOFError:
                    break
                if not collector.command(command):
                    break
    finally:
        rospy.signal_shutdown('manual collector closed')


def main():
    # The staged workflow is the default after the diagnostic revision.
    # Keep the original single-view implementation available explicitly;
    # none of its functions is called by the staged burst collector.
    if '--legacy-single' in sys.argv:
        sys.argv.remove('--legacy-single')
        return legacy_main()
    import importlib.util
    source = Path(__file__).resolve().parents[1]/'picture/rgbd_diagnostics_tool/staged_capture.py'
    spec = importlib.util.spec_from_file_location('rgbd_staged_capture', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.main(sys.modules[__name__])


if __name__ == '__main__':
    main()
