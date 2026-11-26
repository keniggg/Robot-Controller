"""Human-triggered diagnostic bursts. Imports no robot, camera SDK or model."""
import argparse
import copy
import datetime as dt
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import shlex
import socket
import threading
import time
import uuid

import numpy as np


HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('rgbd_offline_diagnostics', HERE/'analysis.py')
analysis = importlib.util.module_from_spec(spec)
spec.loader.exec_module(analysis)
spec_upstream = importlib.util.spec_from_file_location('rgbd_upstream_depth', HERE/'upstream_depth.py')
upstream_depth = importlib.util.module_from_spec(spec_upstream)
spec_upstream.loader.exec_module(upstream_depth)


def unique_name(prefix):
    return prefix+'_'+dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:8]


def add_depth_source_arguments(parser):
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--require-upstream-depth', dest='require_upstream_depth', action='store_true', default=True,
                      help='default: require native SDK depth plus same-pair unfiltered depth; no processed substitute')
    mode.add_argument('--processed-diagnostic-only', dest='require_upstream_depth', action='store_false',
                      help='explicitly retain processed-only diagnostic observations; does not satisfy the raw-depth requirement')


def save_array(writer, name, array):
    data = io.BytesIO()
    np.save(data, array, allow_pickle=False)
    writer.write(name, data.getvalue())


def processing_contract(camera):
    rt = camera.get('runtime_profile', {})
    temporal = rt.get('stationary_temporal', {})
    return {
        'depth_filter_request': camera.get('depth_filter'), 'preset_request': camera.get('mode_depth_preset'),
        'runtime': {k: rt.get(k) for k in ('sdk_version', 'depth_filters', 'mode_depth_preset',
                                         'color_intrinsics', 'native_depth_intrinsics', 'depth_to_color_extrinsics')},
        'temporal_policy': {k: temporal.get(k) for k in ('enabled', 'regional_enabled', 'alpha', 'delta_depth_units',
                                                       'persistence', 'stationary_window_sec', 'visual_window_sec',
                                                       'visual_max_motion_full_resolution_px', 'owner_schema')},
    }


def processing_signature(legacy, camera):
    return legacy.digest(legacy.json_bytes(processing_contract(camera)))


def resume_configuration_changes(legacy, live, recorded, summary):
    """Explain the existing strict guard; never relax or replace its checks."""
    def changed_fields(old, new, prefix):
        if isinstance(old, dict) and isinstance(new, dict):
            changes = []
            for key in sorted(set(old) | set(new)):
                path = prefix+'.'+str(key)
                if key not in old or key not in new:
                    changes.append({'field': path, 'recorded': old.get(key, '<missing>'),
                                    'current': new.get(key, '<missing>')})
                else:
                    changes.extend(changed_fields(old[key], new[key], path))
            return changes
        if legacy.json_bytes(old) == legacy.json_bytes(new):
            return []
        return [{'field': prefix, 'recorded': old, 'current': new}]

    old_geometry = legacy.geometry_signature(recorded['camera'])
    new_geometry = legacy.geometry_signature(live['camera'])
    new_processing = processing_signature(legacy, live['camera'])
    groups = [
        ('calibration.sha256', summary['calibration']['sha256'], live['calibration']['sha256'],
         summary['calibration']['sha256'] == live['calibration']['sha256']),
        ('robot_description.sha256', summary['robot_description_sha256'], live['robot_description_sha256'],
         summary['robot_description_sha256'] == live['robot_description_sha256']),
        ('handeye', recorded['handeye'], live['handeye'], recorded['handeye'] == live['handeye']),
        ('projection_frame_convention', recorded.get('projection_frame_convention'), live.get('projection_frame_convention'),
         recorded.get('projection_frame_convention') == live.get('projection_frame_convention')),
        ('camera_geometry', legacy.geometry_contract(recorded['camera']), legacy.geometry_contract(live['camera']),
         old_geometry == new_geometry),
        ('processing_policy', processing_contract(recorded['camera']), processing_contract(live['camera']),
         summary['processing_signature'] == new_processing),
    ]
    differences = []
    for name, old, new, compatible in groups:
        if not compatible:
            rows = changed_fields(old, new, name)
            if not rows:
                # An inconsistent stored signature must still block recovery.
                rows = [{'field': name+'.signature',
                         'recorded': summary['processing_signature'] if name == 'processing_policy' else old_geometry,
                         'current': new_processing if name == 'processing_policy' else new_geometry}]
            differences.extend(rows)
    return differences


def describe_configuration_changes(legacy, differences):
    def short(value):
        encoded = json.dumps(value, ensure_ascii=False, sort_keys=True)
        if len(encoded) > 180:
            return encoded[:120]+'… (sha256='+legacy.digest(encoded.encode())[:12]+')'
        return encoded
    rows = ['当前配置与历史不一致，不能继承旧阶段结果：']
    rows.extend('  {}：{} → {}'.format(r['field'], short(r['recorded']), short(r['current']))
                for r in differences[:12])
    if len(differences) > 12:
        rows.append('  另有 {} 项差异。'.format(len(differences)-12))
    rows.append('旧资料保留；请去掉 --resume-scene，新建场景并重新做同姿态诊断。本工具不会调整相机配置。')
    return '\n'.join(rows)


def first_pairs(events, count, stamp_ns):
    """First N received RGB frames, not the N best matching RGB frames.

    Depth association never reuses a message. Timing errors are retained and
    reported rather than selecting a later/easier RGB frame.
    """
    rgb, depth = events['rgb'][:count], events['depth']
    unused = set(range(len(depth)))
    pairs = []
    for row in rgb:
        source = stamp_ns(row[2])
        candidates = sorted(unused, key=lambda i: (abs(stamp_ns(depth[i][2])-source), i))
        index = candidates[0] if candidates else None
        pair = (row, depth[index] if index is not None else None)
        if index is not None:
            unused.remove(index)
        pairs.append(pair)
    return pairs, [depth[i] for i in sorted(unused)]


def verify_saved_manifest(legacy, folder):
    """Verify closed files without executing any archived Python or ROS data."""
    folder = Path(folder)
    manifest_path = folder/'manifest.json'
    if folder.is_symlink() or manifest_path.is_symlink() or not manifest_path.is_file():
        raise ValueError('saved observation is incomplete or uses a symlink: '+str(folder))
    manifest = json.loads(manifest_path.read_text())
    for relative, expected in manifest['files'].items():
        path = folder/relative
        try:
            path.resolve().relative_to(folder.resolve())
        except ValueError:
            raise ValueError('manifest path escapes observation directory')
        if (Path(relative).is_absolute() or '..' in Path(relative).parts
                or any(p.is_symlink() for p in [path]+list(path.parents) if p != folder.parent)):
            raise ValueError('manifest contains an unsafe path')
        if (not path.is_file() or path.stat().st_size != expected['bytes']
                or legacy.digest(path.read_bytes()) != expected['sha256']):
            raise ValueError('saved observation SHA256/size verification failed: '+relative)
    return manifest


def collector_class(legacy):
    class BurstCollector(legacy.Collector):
        def __init__(self, args):
            self.active_burst = None
            super().__init__(args)
            self.upstream = upstream_depth.UpstreamSupport(self, legacy) if getattr(args, 'require_upstream_depth', False) else None

        def receive(self, msg, key):
            entry = (time.monotonic(), self.ros.Time.now().to_nsec(), msg)
            with self.lock:
                self.buffers[key].append(entry)
                burst = self.active_burst
                if burst is not None and key in ('rgb', 'depth') and entry[0] >= burst['trigger_monotonic']:
                    if len(burst['events'][key]) < burst['capacity']:
                        burst['events'][key].append(entry)
                    else:
                        burst['overflow'][key] += 1

        def snapshot(self):
            record = super().snapshot()
            record['projection_frame_convention'] = self.ros.get_param('/perception/projection_frame_convention', None)
            if self.upstream is not None:
                record['required_upstream_depth'] = self.upstream.status()
            return record
    return BurstCollector


def pipeline_contract(snapshot):
    cfg = snapshot['camera']; rt = cfg.get('runtime_profile', {})
    return {
        'available_depth_source': 'processed_ROS_Image_only',
        'before_temporal_depth_available': False,
        'before_hole_filling_depth_available': False,
        'driver_change_authorized': False,
        'processing_order': [
            {'stage': 'device_streams', 'color': rt.get('color_intrinsics'), 'depth': rt.get('native_depth_intrinsics'),
             'sensor_preset': rt.get('mode_depth_preset'), 'hardware_internal_processing': 'not fully exposed by this interface'},
            {'stage': 'device_pair_time_check', 'policy': 'half slowest stream period; see exact per-read diagnostic'},
            {'stage': 'SDK_depth_to_color_alignment', 'parameters': rt.get('alignment')},
            {'stage': 'configured_filters_in_order', 'parameters': rt.get('depth_filters')},
            {'stage': 'independent_stationary_temporal', 'parameters': cfg.get('mode_depth_preset'),
             'telemetry_snapshot': rt.get('stationary_temporal'),
             'history': 'owned by live camera process and per-region visual anchors; scene/A/B names DO NOT reset it'},
            {'stage': 'optional_legacy_RGB_projection', 'parameters': rt.get('color_projection_correction')},
            {'stage': 'depth_range_clipping_to_zero', 'range_m': rt.get('depth_filters', {}).get('range_m')},
            {'stage': 'paired_RGB_depth_undistortion_canvas', 'parameters': rt.get('rectification'),
             'depth_mapping': 'no depth interpolation; values copied to injective nearest canvas cells',
             'RGB_mapping': 'linear resampling; unobserved padding zero'},
            {'stage': 'host_read_completion_timestamp_and_bounded_async_publication', 'parameters': rt.get('publication')},
            {'stage': 'standalone_subscriber', 'resize_or_crop': False, 'spatial_filter': False,
             'temporal_filter': False, 'hole_filling': False, 'frame_average': False,
             'save': 'lossless received .rosmsg + original array depth_processed.npy; NOT sensor raw'},
        ],
        'native_depth_to_color_extrinsics': rt.get('depth_to_color_extrinsics'),
        'depth_units': {'m_per_integer_unit': rt.get('depth_scale_m_per_unit'),
                        'source': rt.get('depth_scale_source'),
                        'scale_applied_to_saved_original_arrays': False,
                        'offline_metric_conversion_count': 1},
        'temporal_history_policy': {
            'collector_resets_live_history': False,
            'reset_conditions_in_source': ['camera/preset/geometry owner change', 'missing/rejected pair or source discontinuity',
                                           'encoder/mode permission unavailable', 'per-region visual anchor/motion/continuity failure'],
            'warmup': '0.35 s; history can accumulate during warmup before being applied',
            'regional_alpha': .4, 'regional_delta_integer_units': 100, 'regional_persistence': 0,
            'per_frame_truth_source': 'exact source stamp AND geometry activation matched camera_read_diagnostics',
            'unmatched_parameter_telemetry': 'not a per-frame measurement',
            'cross_view_history_validity': 'never assumed; comparisons remain confounded if upstream frames/history reset proof unavailable'},
        'optical_coordinates': {
            'numerical_backprojection_axes': 'SDK aligned color optical pinhole: x right, y down, z forward',
            'rectification_changes_physical_axes': rt.get('rectification', {}).get('physical_camera_axes_changed'),
            'RGB_ROS_header_frame': cfg.get('frame_id'), 'depth_ROS_header_frame': cfg.get('frame_id'),
            'declared_projection_convention': snapshot.get('projection_frame_convention'),
            'optical_named_TF_not_synthesized': True,
            'T_camera_link_from_optical_if_ros_camera_link': analysis.ROS_LINK_FROM_OPTICAL.tolist(),
            'definition': 'p_camera_link = [z_optical, -x_optical, -y_optical]; fixed axis definition, no fitted correction',
            'separate_native_depth_optical_frame': 'SDK native depth optical; not camera_link or color optical',
        },
        'registration_verified': False,
    }


class Session:
    def __init__(self, legacy, collector):
        self.legacy, self.c = legacy, collector
        self.rois, self.roi_shape, self.positions = {}, None, {}
        self.repeat_result = None
        self.frames_per_position = collector.args.frames
        self.resume_evidence = None
        self.audit_root = HERE/'audit'

    def _load_closed_bundle(self, folder, label, live):
        legacy = self.legacy
        manifest = verify_saved_manifest(legacy, folder)
        required = ('STARTED.json', 'summary.json', 'same_pose_report.json', 'parameters_after.json')
        if any(name not in manifest['files'] for name in required):
            raise ValueError('saved bundle lacks hashed acquisition/report metadata')
        summary = json.loads((folder/'summary.json').read_text())
        stored = json.loads((folder/'same_pose_report.json').read_text())
        recorded = json.loads((folder/'parameters_after.json').read_text())
        start = json.loads((folder/'STARTED.json').read_text())
        if (summary['position'] != label or summary['scene'] != folder.parent.name
                or any(summary[k] != self.frames_per_position for k in (
                    'planned_frame_count', 'saved_RGB_frame_count', 'analysable_frame_count'))):
            raise ValueError('saved stage/scene/frame count is incompatible; no partial stage restored')
        if start['rois_fixed_before_capture'] != summary['rois_fixed_before_capture']:
            raise ValueError('saved pre-capture ROIs differ from closed summary')
        if stored.get('limits_fixed_before_capture') != analysis.ALERT_LIMITS:
            raise ValueError('diagnostic policy differs; history cannot be promoted with different limits')
        differences = resume_configuration_changes(legacy, live, recorded, summary)
        if differences:
            raise ValueError(describe_configuration_changes(legacy, differences))
        if (legacy.digest((folder/'handeye_calibration.yaml').read_bytes()) != summary['calibration']['sha256']
                or legacy.digest((folder/'robot_model.urdf').read_bytes()) != summary['robot_description_sha256']):
            raise ValueError('saved calibration/model version is inconsistent')
        from xml.etree import ElementTree
        try:
            model = ElementTree.fromstring((folder/'robot_model.urdf').read_text())
        except ElementTree.ParseError as exc:
            raise ValueError('saved robot model is not valid URDF XML: '+str(exc))
        joint_types = {joint.get('name'): joint.get('type') for joint in model.findall('joint')}
        frame_dirs = sorted((folder/'frames').iterdir())
        if [f.name for f in frame_dirs] != ['%06d' % i for i in range(self.frames_per_position)]:
            raise ValueError('saved first-N frame sequence is incomplete or contains extra frames')
        frames = []
        for i, frame_dir in enumerate(frame_dirs):
            relative = str((frame_dir/'manifest.json').relative_to(folder))
            expected = manifest.get('frame_manifests_sha256', {}).get(relative)
            if expected is None or legacy.digest((frame_dir/'manifest.json').read_bytes()) != expected:
                raise ValueError('saved frame manifest identity mismatch')
            frame_manifest = verify_saved_manifest(legacy, frame_dir)
            if any(name not in frame_manifest['files'] for name in ('metadata.json', 'depth_processed.npy', 'valid_depth.npy')):
                raise ValueError('frame lacks hashed geometry input or validity mask')
            meta = json.loads((frame_dir/'metadata.json').read_text())
            geometry = meta['geometry']
            if (meta['acquisition_issues'] or not geometry['bound_to_saved_images']
                    or not geometry['rgb_and_depth_share_reported_intrinsics']):
                raise ValueError('saved frame has unresolved acquisition/geometry issues')
            raw = np.load(frame_dir/'depth_processed.npy', allow_pickle=False)
            if not np.array_equal(np.load(frame_dir/'valid_depth.npy', allow_pickle=False), analysis.valid_depth(raw)):
                raise ValueError('saved validity mask differs from received depth')
            source = meta.get('geometry_input', {})
            if getattr(self.c.args, 'require_upstream_depth', False) and not meta['depth_source'].get('raw_sensor_depth_available'):
                raise ValueError('旧组只有处理后深度，不能恢复成原始深度实验；须保留旧组并新建场景。')
            if source.get('kind') == 'aligned_rectified_before_host_filters_and_clip':
                raw = upstream_depth.validate_saved(legacy, frame_dir, meta)
            feedback = meta['joint_feedback']['values']
            pose = meta['T_base_from_color_optical']['depth']
            if not pose['available']:
                raise ValueError('saved image-time optical transform is unavailable')
            frames.append({'frame_index': i,
                'depth_m': analysis.meters(raw, meta['depth_processed']['encoding'], geometry['depth_scale_m_per_unit'],
                                           geometry['depth_scale_confirmed']),
                'intrinsics': geometry['intrinsics'], 'base_from_optical': np.asarray(pose['T_base_from_optical']),
                'acquisition_issues': meta['acquisition_issues'],
                'joint_positions': dict(zip(feedback['name'], feedback['position'])),
                'joint_types': joint_types, 'metadata': meta})
        rois = summary['rois_fixed_before_capture']
        if set(rois) != {'table', 'object'}:
            raise ValueError('saved pre-capture ROI definitions are missing')
        shape = tuple(rois['table']['image_shape'])
        recomputed = analysis.repeat_report(frames, rois, shape)
        # Repeat remains a prerequisite. A complete numeric hold at A/B/return
        # may be restored as a hold, so a restart cannot erase or bypass it.
        saved_status = stored.get('status')
        saved_alerts = sorted(stored.get('alerts', []))
        if ((label == 'repeat' and (saved_status != 'no_obvious_same_pose_anomaly' or saved_alerts))
                or saved_status not in ('no_obvious_same_pose_anomaly', 'hold_and_diagnose')):
            raise ValueError('latest saved stage has unresolved anomalies; no older/easier pass selected')
        if (recomputed['status'] != saved_status or sorted(recomputed['alerts']) != saved_alerts
                or summary.get('status') != saved_status):
            raise ValueError('saved data did not reproduce its previous diagnostic result')
        for scope, rows in recomputed['scopes'].items():
            previous = stored['scopes'][scope]
            if len(previous) != len(rows):
                raise ValueError('stored diagnostic frame count differs')
            for old, new in zip(previous, rows):
                if old['invalid_pixels'] != new['invalid_pixels'] or old['both_frames_valid_count'] != new['both_frames_valid_count']:
                    raise ValueError('saved coverage statistics did not reproduce')
                for key, value in old['depth_change_from_first'].items():
                    if not np.isclose(value, new['depth_change_from_first'][key], rtol=1e-12, atol=1e-12):
                        raise ValueError('saved depth statistics did not reproduce')
        position = {'folder': str(folder), 'frames': frames, 'rois': rois,
                    'same_pose_status': recomputed['status'], 'same_pose_alerts': recomputed['alerts'],
                    'calibration_sha256': summary['calibration']['sha256'],
                    'robot_model_sha256': summary['robot_description_sha256'],
                    'pipeline_signature': legacy.geometry_signature(recorded['camera']),
                    'processing_signature': summary['processing_signature']}
        return summary, recomputed, position

    def resume_scene(self, name):
        if not __import__('re').fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', name):
            raise ValueError('resume requires one safe scene name, not a path')
        scene = self.c.store.root/name
        if not scene.is_dir() or scene.is_symlink():
            raise ValueError('saved scene directory unavailable')
        self.c.store.check()
        live = self.c.snapshot()
        def trigger_ns(folder):
            p = folder/'STARTED.json'
            if not p.is_file() or p.is_symlink():
                raise ValueError('incomplete stage without a trustworthy start record blocks resume')
            value = json.loads(p.read_text())['trigger']['ros_ns']
            if type(value) is not int or value <= 0:
                raise ValueError('saved stage trigger time invalid')
            return value
        def latest(label, after):
            candidates = [p for p in scene.glob(label+'_*') if p.is_dir()]
            ordered = [(trigger_ns(p), p) for p in candidates]
            ordered = [row for row in ordered if row[0] >= after]
            return max(ordered, key=lambda row: (row[0], row[1].name))[1] if ordered else None
        repeat = latest('repeat', 0)
        if repeat is None:
            raise ValueError('scene has no saved same-pose diagnostic')
        repeat_summary, repeat_result, repeat_position = self._load_closed_bundle(repeat, 'repeat', live)
        positions, loaded = {}, {'repeat': repeat}
        stage_diagnostics = {'repeat': {'status': repeat_result['status'], 'alerts': repeat_result['alerts']}}
        latest_position = repeat_position
        boundary = repeat_summary['trigger']['ros_ns']
        for label in ('A', 'B', 'return'):
            folder = latest(label, boundary)
            if folder is None:
                break
            summary, result, position = self._load_closed_bundle(folder, label, live)
            positions[label] = position; loaded[label] = folder; latest_position = position
            stage_diagnostics[label] = {'status': result['status'], 'alerts': result['alerts']}
            boundary = summary['trigger']['ros_ns']
            if result['status'] != 'no_obvious_same_pose_anomaly':
                break  # Preserve the latest hold; never recover a later/easier view over it.
        # Commit recovered state only after every selected stage passes.
        self.audit_root.mkdir(exist_ok=True)
        receipt = self.audit_root/unique_name('session_resume'); receipt.mkdir()
        evidence = {'schema': 1, 'scene': name, 'restored_utc': self.legacy.utc_now(),
                    'loaded_bundles': {k: str(p) for k, p in loaded.items()},
                    'source_manifest_sha256': {k: self.legacy.digest((p/'manifest.json').read_bytes()) for k, p in loaded.items()},
                    'loaded_stage_diagnostics': stage_diagnostics,
                    'file_and_frame_SHA256_verified': True, 'same_pose_result_independently_recomputed': True,
                    'current_camera_calibration_model_policy_match': True, 'older_pass_not_selected_over_newer_failure': True,
                    'operator_must_recheck_current_scene_ROIs_and_stationarity': True,
                    'live_filter_history_restored_or_reset': False, 'registration_verified': False}
        writer = self.legacy.Writer(receipt, self.c.store.check)
        writer.write('resume.json', self.legacy.json_bytes(evidence))
        writer.write('manifest.json', self.legacy.json_bytes({'files': writer.files.copy()}))
        self.c.scene = name; self.repeat_result = repeat_result; self.positions = positions
        self.rois = copy.deepcopy(latest_position['rois'])
        self.roi_shape = tuple(self.rois['table']['image_shape'])
        self.resume_evidence = {'receipt': str(receipt/'resume.json'),
                                'sha256': self.legacy.digest((receipt/'resume.json').read_bytes())}
        print('已核验并恢复场景 {}：{}；repeat 同姿态阶段无明显异常。\n'
              '已恢复框选；请复核当前画面及停稳。恢复不会采集、移动或重置相机滤波历史。'.format(
                  name, ', '.join(loaded)), flush=True)
        for label, result in stage_diagnostics.items():
            if result['status'] != 'no_obvious_same_pose_anomaly':
                print('{} 保持原诊断 {}：{}；后续视角仍受阻断。'.format(
                    label, result['status'], ', '.join(result['alerts'])), flush=True)
        return evidence

    def latest_rgb(self):
        with self.c.lock:
            entry = self.c.buffers['rgb'][-1] if self.c.buffers['rgb'] else None
        if entry is None or time.monotonic()-entry[0] > self.c.args.max_age_sec:
            raise RuntimeError('no current RGB for ROI selection; no camera will be started')
        return entry[2], self.legacy.image_array(entry[2])

    def set_roi(self, name, bounds=None):
        if name not in ('table', 'object'):
            raise ValueError('ROI name must be table or object (measurement rectangle, not a truth mask)')
        msg, pixels = self.latest_rgb()
        if bounds is None:
            if not os.environ.get('DISPLAY'):
                raise RuntimeError('no DISPLAY; use roi table/object x0 y0 x1 y1')
            import cv2
            cv2.setNumThreads(1)
            if msg.encoding == 'rgb8':
                pixels = pixels[:, :, ::-1]
            if msg.encoding not in ('rgb8', 'bgr8'):
                raise ValueError('RGB preview encoding unsupported; no automatic conversion')
            title = 'Choose '+name+' INTERIOR; ENTER confirms; ESC cancels'
            x, y, w, h = [int(v) for v in cv2.selectROI(title, pixels, showCrosshair=True, fromCenter=False)]
            cv2.destroyWindow(title)
            if not w or not h:
                print('ROI selection cancelled; no capture.', flush=True)
                return
            bounds = [x, y, x+w, y+h]
        shape = (msg.height, msg.width)
        analysis.roi_mask(shape, bounds)
        if self.roi_shape is not None and self.roi_shape != shape:
            self.rois.clear()
        self.roi_shape = shape
        self.rois[name] = {'bounds_xyxy': bounds, 'image_shape': list(shape), 'selected_utc': self.legacy.utc_now(),
                           'selected_before_next_capture': True, 'selection_method': 'operator rectangle; no residual used',
                           'meaning': 'operator-declared static interior measurement region; not an object truth mask'}
        print(name+' ROI fixed: '+str(bounds), flush=True)

    def preview(self):
        import cv2
        cv2.setNumThreads(1)
        print('预览 T=框选桌面内部，O=框选物体内部，Q/ESC=返回终端；预览按键不会采集。', flush=True)
        try:
            while not self.c.ros.is_shutdown():
                try:
                    msg, pixels = self.latest_rgb()
                    if msg.encoding == 'rgb8':
                        pixels = pixels[:, :, ::-1]
                    elif msg.encoding != 'bgr8':
                        raise ValueError('unsupported RGB encoding for preview')
                    for name, row in self.rois.items():
                        x0, y0, x1, y1 = row['bounds_xyxy']
                        cv2.rectangle(pixels, (x0, y0), (x1-1, y1-1), (0, 220, 220), 1)
                        cv2.putText(pixels, name, (x0, max(12, y0)), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 220, 220), 1)
                    cv2.imshow('RGB-D diagnostic ROI preview (NO CAPTURE)', pixels)
                except RuntimeError:
                    pass
                key = cv2.waitKey(50) & 255
                if key in (ord('t'), ord('T')):
                    self.set_roi('table')
                elif key in (ord('o'), ord('O')):
                    self.set_roi('object')
                elif key in (ord('q'), ord('Q'), 27):
                    return
        finally:
            cv2.destroyAllWindows()

    def stage1(self):
        snapshot = self.c.snapshot()
        with self.c.lock:
            headers = {key: self.legacy.header_record(rows[-1][2]) if rows else None
                       for key, rows in self.c.buffers.items()}
            tf_static = [{'authority': row[2], 'transform': self.legacy.jsonable(row[3])}
                         for row in self.c.static_tf.values()]
        project = HERE.parents[1]
        worktree = project/'.worktrees/protocol-v3-upgrade'
        relative_sources = [
            'src/alicia_flexible_grasp_supervisor/scripts/camera_node.py',
            'src/alicia_flexible_grasp_supervisor/scripts/handeye_transform_node.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/realsense_manager.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/regional_stationary_depth.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/rgbd_rectification.py',
            'src/alicia_flexible_grasp_supervisor/scripts/perception_node.py',
            'src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py']
        sources = {}
        for relative in relative_sources:
            path = worktree/relative
            sources[str(path)] = {'sha256': self.legacy.digest(path.read_bytes()),
                                  'scope': 'source on disk at inspection; corroborate with actual runtime metadata'} if path.is_file() else {'missing': True}
        report = {'schema': 2, 'scope': 'stage1 read-only subscription inspection; no image files saved',
                  'inspected_utc': self.legacy.utc_now(), 'snapshot': self.c.public_snapshot(snapshot),
                  'pipeline': pipeline_contract(snapshot), 'received_message_headers': headers,
                  'observed_static_TF': tf_static, 'source_fingerprints': sources,
                  'old_scene_at_original_path_exists': (project/'picture/dual_view_rgbd/scene_20261022T101307Z_50342260').exists(),
                  'upstream_acquisition_change_needed': {
                      'proposal_only': 'camera owner would publish pre-temporal depth and processed depth with shared acquisition identity',
                      'impact': 'requires camera-owner code change and likely camera-only restart; interrupts existing stream and resets filter history',
                      'needed': True, 'upstream_topics_observed': False,
                      'camera_changes_by_this_collector': False,
                      'changes_if_needed_require_user_confirmation': True},
                  'saved_real_burst_frames': 0}
        report['latest_image_time_transforms'] = {}
        report['required_upstream_depth'] = self.c.upstream.status() if getattr(self.c, 'upstream', None) is not None else None
        if report['required_upstream_depth'] is not None:
            observed = bool(report['required_upstream_depth']['ready'])
            report['upstream_acquisition_change_needed'].update(
                needed=not observed, upstream_topics_observed=observed,
                observation_scope='current subscribed interfaces; per-frame content validation occurs on explicit capture')
            report['pipeline']['required_upstream_depth'] = report['required_upstream_depth']
            report['pipeline']['upstream_expected_planes'] = list(upstream_depth.PLANES)
            report['pipeline']['before_temporal_depth_available'] = bool(report['required_upstream_depth']['ready'])
            report['pipeline']['before_hole_filling_depth_available'] = bool(report['required_upstream_depth']['ready'])
            report['pipeline']['available_depth_source'] = 'upstream SDK + before-filter outputs when per-frame validation succeeds; processed output always labeled separately'
        with self.c.lock:
            latest = {key: self.c.buffers[key][-1][2] if self.c.buffers[key] else None for key in ('rgb', 'depth')}
        for key, msg in latest.items():
            if msg is not None:
                _, tf_record = self.c.lookup(msg.header.frame_id, msg.header.stamp)
                optical = analysis.optical_transform(tf_record, snapshot.get('projection_frame_convention'),
                                                      msg.header.frame_id, snapshot['handeye'].get('camera_frame'))
                report['latest_image_time_transforms'][key] = {'T_base_from_ROS_header': tf_record,
                    'T_base_from_color_optical': optical.tolist() if optical is not None else None,
                    'direction': 'p_base = T_base_from_color_optical @ p_optical'}
        log_root = getattr(self.c.args, 'log_root', None)
        audit_root = Path(log_root).expanduser().resolve()/'audit' if log_root is not None else HERE/'audit'
        audit_root.mkdir(exist_ok=True)
        folder = audit_root/unique_name('stage1')
        folder.mkdir()
        writer = self.legacy.Writer(folder, self.c.store.check)
        writer.write('stage1_report.json', self.legacy.json_bytes(report))
        writer.write('manifest.json', self.legacy.json_bytes({'files': writer.files.copy()}))
        print('第一阶段只读报告：'+str(folder/'stage1_report.json'), flush=True)
        return report

    def _reserve(self, label):
        self.c.store.check()
        scene = self.c.scene
        if not __import__('re').fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', scene):
            raise ValueError('unsafe scene name')
        parent = self.c.store.root/scene
        parent.mkdir(exist_ok=True)
        if parent.is_symlink():
            raise ValueError('scene symlink refused')
        folder = parent/unique_name(label)
        folder.mkdir()
        return folder

    def _frame(self, writer, pair, before, after, diagnostics):
        legacy, c = self.legacy, self.c
        rgb_entry, depth_entry = pair
        rgb = rgb_entry[2]; issues = []
        record = {'rgb': writer.image('rgb', rgb_entry, c.topics['rgb'], issues),
                  'depth_source': {'kind': 'processed_live_ROS_output', 'array': 'depth_processed.npy',
                                   'before_temporal_depth': None, 'before_hole_filling_depth': None,
                                   'raw_sensor_depth_available': False},
                  'acquisition_issues': issues, 'calibration': after['calibration'],
                  'robot_description_sha256': after['robot_description_sha256']}
        if depth_entry is None:
            record['acquisition_issues'].append('depth_message_missing')
            writer.write('metadata.json', legacy.json_bytes(record))
            return None
        depth = depth_entry[2]
        record['depth_processed'] = writer.image('depth_processed', depth_entry, c.topics['depth'], issues)
        geometry = c.geometry(pair, before, after, issues)
        if before.get('projection_frame_convention') != after.get('projection_frame_convention'):
            issues.append('optical_convention_changed_during_capture')
        record['geometry'] = geometry
        record['processing_signature'] = processing_signature(legacy, after['camera'])
        if processing_signature(legacy, before['camera']) != record['processing_signature']:
            issues.append('upstream_processing_policy_changed_during_capture')
        profile = after['camera'].get('runtime_profile', {})
        record['separate_camera_models'] = {
            'RGB_output_intrinsics': profile.get('geometry_intrinsics') if profile.get('rectification') else profile.get('color_intrinsics'),
            'depth_output_intrinsics': profile.get('geometry_intrinsics'),
            'native_RGB_intrinsics': profile.get('color_intrinsics'),
            'native_depth_intrinsics': profile.get('native_depth_intrinsics'),
            'SDK_native_depth_to_color_extrinsics': profile.get('depth_to_color_extrinsics'),
            'SDK_extrinsic_direction': 'p_color_optical = R_column_major @ p_native_depth_optical + translation_m',
            'aligned_output_uses_color_optical_axes': geometry['rgb_and_depth_share_reported_intrinsics']}
        skew = abs(legacy.ns(rgb)-legacy.ns(depth))
        if not legacy.ns(rgb) or not legacy.ns(depth) or skew > c.args.sync_slop_sec*1e9:
            issues.append('rgb_depth_pair_time_missing_or_outside_fixed_budget')
        for name, entry in (('rgb', rgb_entry), ('depth', depth_entry)):
            age = entry[1]-legacy.ns(entry[2])
            record.setdefault('source_stamp_age_at_receive_ns', {})[name] = age
            if not legacy.ns(entry[2]) or age < -10**6 or age > c.args.max_age_sec*1e9:
                issues.append(name+'_source_time_stale_missing_or_future_at_receive')
        if (before['calibration']['sha256'] != after['calibration']['sha256']
                or before['handeye'] != after['handeye']
                or before['robot_description_sha256'] != after['robot_description_sha256']):
            issues.append('calibration_model_or_handeye_config_changed')
        if after['_calibration_bytes'] is None:
            issues.append('handeye_calibration_version_unavailable')
        activation = geometry['geometry_activation_stamp_ns']
        exact = next((r for r in diagnostics if r.get('source_stamp_ns') == legacy.ns(rgb) == legacy.ns(depth)
                      and str(r.get('geometry_activation_stamp_ns')) == str(activation)), None)
        record['synchronization'] = {'source_skew_ns': skew, 'rgb_depth_budget_sec': c.args.sync_slop_sec,
                                     'exact_stamp_matched_device_diagnostic': exact,
                                     'host_stamp_is_not_calibrated_exposure': True}
        if exact is None:
            issues.append('exact_per_frame_device_and_filter_history_evidence_missing')
        with c.lock:
            joints = min(c.buffers['joints'], key=lambda r: abs(legacy.ns(r[2])-legacy.ns(depth)), default=None)
            static, dynamic = list(c.static_tf.values()), [r for r in c.dynamic_tf if abs(r[0]-rgb_entry[0]) <= .2]
            infos = {key: min(c.buffers[key], key=lambda r: abs(legacy.ns(r[2])-legacy.ns(
                         depth if key == 'depth_info' else rgb)), default=None)
                     for key in ('rgb_info', 'depth_info')}
        record['geometry_reference_stamp_ns'] = legacy.ns(depth)
        record['geometry_reference'] = 'depth message time; RGB time/TF recorded separately'
        record['joint_feedback'] = None
        if joints:
            row = writer.message('joint_feedback', joints[2], c.topics['joints'], joints)
            offset = legacy.ns(joints[2])-legacy.ns(depth)
            valid = (joints[2].header.frame_id == 'sdk_measured'
                     and (joints[2]._connection_header or {}).get('callerid') == '/alicia_d_driver_node'
                     and len(joints[2].position) == len(joints[2].name) > 0
                     and np.isfinite(joints[2].position).all() and legacy.ns(joints[2]) > 0)
            row.update(values=legacy.jsonable(joints[2]), signed_offset_from_depth_ns=offset,
                       signed_offset_from_rgb_ns=legacy.ns(joints[2])-legacy.ns(rgb),
                       actual_feedback_source_confirmed=bool(valid))
            record['joint_feedback'] = row
            if not valid or abs(offset) > c.args.joint_slop_sec*1e9:
                issues.append('measured_feedback_invalid_or_outside_time_budget')
        else:
            issues.append('actual_joint_feedback_missing')
        record['camera_info_messages'] = {}
        for key, entry in infos.items():
            record['camera_info_messages'][key] = None
            if entry:
                row = writer.message(key, entry[2], c.topics[key], entry)
                row['values'] = legacy.jsonable(entry[2])
                record['camera_info_messages'][key] = row
        record['T_base_from_ROS_header'] = {}
        record['T_base_from_color_optical'] = {}
        base_optical = None
        for key, msg in (('rgb', rgb), ('depth', depth)):
            transform, tf_row = c.lookup(msg.header.frame_id, msg.header.stamp)
            record['T_base_from_ROS_header'][key] = tf_row
            if transform is not None:
                writer.message('T_base_from_'+key+'_ROS_header', transform, 'exact image-time TF lookup; no latest fallback')
            else:
                issues.append(key+'_image_time_TF_missing')
            optical = analysis.optical_transform(tf_row, after.get('projection_frame_convention'),
                                                  msg.header.frame_id, after['handeye'].get('camera_frame'))
            record['T_base_from_color_optical'][key] = {
                'available': optical is not None, 'T_base_from_optical': optical.tolist() if optical is not None else None,
                'direction': 'p_base = T_base_from_color_optical @ p_color_optical',
                'image_stamp_ns': legacy.ns(msg), 'axes': 'x right, y down, z forward',
                'construction': 'recorded image-time TF composed with documented fixed axes; no fitted transform',
                'declared_convention': after.get('projection_frame_convention')}
            if optical is None:
                issues.append(key+'_optical_to_ROS_coordinate_contract_unconfirmed')
            if key == 'depth':
                base_optical = optical
        record['TF_authority_evidence'] = []
        for i, row in enumerate(static):
            evidence = writer.message('tf_static_%03d' % i, row[3], '/tf_static')
            evidence.update(publisher_callerid=row[2], received_ros_ns=row[1])
            record['TF_authority_evidence'].append(evidence)
        for i, row in enumerate(dynamic):
            record['TF_authority_evidence'].append(writer.message('tf_dynamic_%03d' % i, row[2], '/tf', row))
        depth_array = legacy.image_array(depth)
        save_array(writer, 'valid_depth.npy', analysis.valid_depth(depth_array))
        record['masks'] = {'valid_depth.npy': 'finite AND positive depth in received processed output; NOT object truth, NOT pre-filter validity'}
        try:
            rgb_valid = analysis.rgb_observed_mask(geometry.get('rectification') or {}, depth_array.shape)
            save_array(writer, 'rgb_observed.npy', rgb_valid)
            record['masks']['rgb_observed.npy'] = 'published rectification RGB sensor-observability bitmap; NOT semantic/object mask'
        except ValueError as exc:
            record['rgb_observability_unavailable'] = str(exc)
        record['registration_verified'] = False
        analysis_array = depth_array
        if getattr(c, 'upstream', None) is not None:
            upstream_array = c.upstream.save_frame(writer, pair, record, before, after, base_optical)
            if upstream_array is not None:
                analysis_array = upstream_array
        writer.write('metadata.json', legacy.json_bytes(record))
        writer.write('manifest.json', legacy.json_bytes({'files': writer.files.copy(), 'registration_verified': False}))
        try:
            depth_m = analysis.meters(analysis_array, depth.encoding, geometry['depth_scale_m_per_unit'],
                                      geometry['depth_scale_confirmed'])
            if not geometry['bound_to_saved_images'] or not geometry['rgb_and_depth_share_reported_intrinsics']:
                raise ValueError('aligned output geometry not bound; retain native models without guessing an optical chain')
            from xml.etree import ElementTree
            try:
                model = ElementTree.fromstring(after['_model'])
                joint_types = {joint.get('name'): joint.get('type') for joint in model.findall('joint')}
            except ElementTree.ParseError:
                joint_types = {}
            return {'depth_m': depth_m, 'intrinsics': geometry['intrinsics'],
                    'base_from_optical': base_optical, 'acquisition_issues': issues,
                    'joint_positions': dict(zip(joints[2].name, joints[2].position)) if joints else {},
                    'joint_types': joint_types,
                    'metadata': record}
        except ValueError:
            return None

    def capture(self, label, command, delay_sec=0):
        if type(delay_sec) is not int or not 0 <= delay_sec <= 30:
            raise ValueError('after 秒数必须为 0..30 的整数；不按图像质量等待或挑帧。')
        if label not in ('repeat', 'A', 'B', 'return'):
            raise ValueError('capture label must be repeat/A/B/return')
        if label != 'repeat' and (self.repeat_result is None or self.repeat_result['status'] != 'no_obvious_same_pose_anomaly'):
            raise RuntimeError('第二阶段尚未完成或有异常；停在同姿态诊断，不开始第二视角。')
        if label == 'B' and 'A' not in self.positions:
            raise RuntimeError('请先按阶段保存 A；位置由你使用原安全界面控制。')
        if label == 'B' and self.positions['A']['same_pose_status'] != 'no_obvious_same_pose_anomaly':
            raise RuntimeError('A 位置重复性存在异常；先定位，不继续要求第二视角。')
        if label == 'return' and not all(k in self.positions for k in ('A', 'B')):
            raise RuntimeError('返回诊断需先有本场景 A 和 B。')
        if set(self.rois) != {'table', 'object'}:
            raise RuntimeError('请先在 preview 中 T/O 框选桌面/物体内部统计矩形；不需要人工物体真值掩膜。')
        if getattr(self.c, 'upstream', None) is not None:
            upstream_status = self.c.upstream.status()
            if not upstream_status['ready']:
                raise RuntimeError(upstream_status['reason']+'；本次未开始采集，不降级为处理后深度实验。')
        legacy, c = self.legacy, self.c
        trigger = {'utc': legacy.utc_now(), 'ros_ns': c.ros.Time.now().to_nsec(), 'command': command,
                   'operator_confirms_arm_still': True, 'operator_confirms_objects_still': True,
                   'operator_confirmation_scope': 'this burst only; stationary token was explicitly entered',
                   'requested_delay_sec': delay_sec, 'monotonic_sec': time.monotonic()}
        not_before = trigger['monotonic_sec']+delay_sec
        if delay_sec:
            print('{} 秒后开始保留连续 {} 帧；请撤手并让线缆等停稳，期间不移动机械臂或物体。'
                  'Ctrl+C 可取消倒计时。'.format(delay_sec, self.frames_per_position), flush=True)
            try:
                while time.monotonic() < not_before:
                    if c.ros.is_shutdown():
                        print('已取消倒计时；未开始保存，原阶段状态保持。', flush=True)
                        return None
                    time.sleep(min(.05, max(0., not_before-time.monotonic())))
            except KeyboardInterrupt:
                print('已取消倒计时；未开始保存，原阶段状态保持。', flush=True)
                return None
        before = c.snapshot()
        folder = self._reserve(label)
        if label == 'repeat':
            self.repeat_result = None
            self.positions.clear()
            self.resume_evidence = None
        elif label == 'A':
            self.positions.clear()  # In-memory session state only; no files deleted.
        elif label == 'B':
            self.positions.pop('B', None)
            self.positions.pop('return', None)
        writer = legacy.Writer(folder, c.store.check)
        rois = copy.deepcopy(self.rois)
        if self.resume_evidence:
            trigger['verified_session_resume'] = copy.deepcopy(self.resume_evidence)
        with c.lock:
            acquisition_start = {'utc': legacy.utc_now(), 'ros_ns': c.ros.Time.now().to_nsec(),
                                 'monotonic_sec': time.monotonic(), 'not_before_monotonic_sec': not_before,
                                 'selection': 'first N RGB received after this activation, regardless of quality; no depth reuse',
                                 'filter_history_reset': False}
            burst = {'trigger_monotonic': acquisition_start['monotonic_sec'], 'events': {'rgb': [], 'depth': []},
                     'overflow': {'rgb': 0, 'depth': 0}, 'capacity': 2*self.frames_per_position+20}
            c.active_burst = burst
        if delay_sec:
            print('倒计时结束，开始保留连续帧。', flush=True)
        deadline = time.monotonic()+max(c.args.wait_sec, self.frames_per_position/5+2)
        try:
            writer.write('STARTED.json', legacy.json_bytes({'trigger': trigger, 'acquisition_start': acquisition_start,
                                                           'scene': c.scene, 'position': label,
                                                           'planned_frames': self.frames_per_position, 'rois_fixed_before_capture': rois,
                                                           'diagnostic_limits_fixed_before_capture': analysis.ALERT_LIMITS}))
            while time.monotonic() < deadline and not c.ros.is_shutdown():
                with c.lock:
                    pairs, _ = first_pairs(burst['events'], self.frames_per_position, legacy.ns)
                if len(pairs) == self.frames_per_position and all(
                        p[1] is not None and legacy.ns(p[0][2]) and legacy.ns(p[1][2])
                        and abs(legacy.ns(p[0][2])-legacy.ns(p[1][2])) <= c.args.sync_slop_sec*1e9 for p in pairs):
                    break
                time.sleep(.01)
        finally:
            with c.lock:
                c.active_burst = None
                pairs, unused_depth = first_pairs(burst['events'], self.frames_per_position, legacy.ns)
        captured_end = time.monotonic()
        # Capture has ended. Allow exact feedback/TF and the 2 Hz diagnostic
        # publication to catch up, without substituting any newer image.
        time.sleep(.6)
        after = c.snapshot()
        diagnostic_wire = c.ros.get_param('/camera_read_diagnostics', {})
        try:
            diagnostics = json.loads(diagnostic_wire.get('payload_json', '{}')).get('entries', [])
        except (ValueError, TypeError):
            diagnostics = []
        writer.write('parameters_before.json', legacy.json_bytes(c.public_snapshot(before)))
        writer.write('parameters_after.json', legacy.json_bytes(c.public_snapshot(after)))
        contract = pipeline_contract(after)
        if getattr(c, 'upstream', None) is not None:
            contract['required_upstream_depth'] = c.upstream.status()
            contract['upstream_schema'] = upstream_depth.SCHEMA
            contract['upstream_expected_planes'] = list(upstream_depth.PLANES)
            contract['before_temporal_depth_available'] = contract['before_hole_filling_depth_available'] = bool(contract['required_upstream_depth']['ready'])
            contract['available_depth_source'] = 'native SDK Z16 + aligned/rectified before host filters + processed comparison; per-frame validation required'
        writer.write('pipeline_contract.json', legacy.json_bytes(contract))
        if after['_calibration_bytes'] is not None:
            writer.write('handeye_calibration.yaml', after['_calibration_bytes'])
        if before['_calibration_bytes'] is not None and before['_calibration_bytes'] != after['_calibration_bytes']:
            writer.write('handeye_calibration_before.yaml', before['_calibration_bytes'])
        if after['_model']:
            writer.write('robot_model.urdf', after['_model'].encode())
        if before['_model'] != after['_model'] and before['_model']:
            writer.write('robot_model_before.urdf', before['_model'].encode())
        frames_path = folder/'frames'; frames_path.mkdir()
        analysis_frames, frame_manifests = [], {}
        if getattr(c, 'upstream', None) is not None:
            c.upstream.latch(pairs)
        for index, pair in enumerate(pairs):
            target = frames_path/('%06d' % index); target.mkdir()
            frame_writer = legacy.Writer(target, c.store.check)
            try:
                frame = self._frame(frame_writer, pair, before, after, diagnostics)
                if frame is not None:
                    frame['frame_index'] = index
                    analysis_frames.append(frame)
            except (ValueError, TypeError, RuntimeError, OSError) as exc:
                frame_writer.write('ERROR.json', legacy.json_bytes({'error': str(exc), 'status': 'retained_incomplete_observation'}))
            manifest_path = target/'manifest.json'
            if manifest_path.exists():
                frame_manifests[str(manifest_path.relative_to(folder))] = legacy.digest(manifest_path.read_bytes())
            else:
                frame_manifests[str(target.relative_to(folder))] = 'incomplete_frame_no_manifest'
        if unused_depth:
            extra = folder/'unpaired_depth'; extra.mkdir()
            extra_writer = legacy.Writer(extra, c.store.check)
            for i, entry in enumerate(unused_depth):
                extra_writer.image('depth_processed_%06d' % i, entry, c.topics['depth'], [])
            writer.write('unpaired_depth_manifest.json', legacy.json_bytes(extra_writer.files))
        if pairs and (frames_path/'000000/rgb.png').exists():
            writer.write('scene_overview.png', (frames_path/'000000/rgb.png').read_bytes())
        acquisition_alerts = []
        if len(pairs) != self.frames_per_position or len(analysis_frames) != self.frames_per_position:
            acquisition_alerts.append('frame_count_or_analysis_inputs_incomplete')
        if any(burst['overflow'].values()):
            acquisition_alerts.append('subscriber_burst_buffer_overflow')
        for key, col in (('rgb', 0), ('depth', 1)):
            msgs = [pair[col][2] for pair in pairs if pair[col] is not None]
            if any(b.header.seq != a.header.seq+1 or legacy.ns(b) <= legacy.ns(a) for a, b in zip(msgs, msgs[1:])):
                acquisition_alerts.append(key+'_source_sequence_or_timestamp_gap')
            if any(legacy.ns(msg) < trigger['ros_ns'] for msg in msgs):
                acquisition_alerts.append(key+'_source_stamp_precedes_operator_trigger')
            elif any(legacy.ns(msg) < acquisition_start['ros_ns'] for msg in msgs):
                acquisition_alerts.append(key+'_source_stamp_precedes_acquisition_start')
        if getattr(c, 'upstream', None) is not None:
            native_ids = []
            for frame in analysis_frames:
                if frame['metadata'].get('upstream', {}).get('complete'):
                    native_ids.append(frame['metadata']['upstream']['device_frames'])
            for stream in ('color', 'depth'):
                if any(b[stream]['frame_number'] != a[stream]['frame_number']+1
                       or b[stream]['device_timestamp_ms'] <= a[stream]['device_timestamp_ms']
                       for a, b in zip(native_ids, native_ids[1:])):
                    acquisition_alerts.append('upstream_'+stream+'_SDK_frame_or_time_discontinuity')
        shape = tuple(self.roi_shape)
        if any(frame['depth_m'].shape != shape for frame in analysis_frames):
            acquisition_alerts.append('ROI_resolution_changed')
            report = {'status': 'hold_and_diagnose', 'alerts': ['ROI_resolution_changed'], 'registration_verified': False}
        else:
            report = analysis.repeat_report(analysis_frames, rois, shape)
        report['alerts'] = sorted(set(report['alerts']+acquisition_alerts))
        if report['alerts']:
            report['status'] = 'hold_and_diagnose'
            report['next_stage'] = 'remain_stationary_and_review'
        upstream_complete = bool(analysis_frames) and all(frame['metadata'].get('upstream', {}).get('complete') for frame in analysis_frames)
        report.update(input_kind='aligned_rectified_before_host_filters; native SDK depth retained' if upstream_complete else 'processed_depth_or_incomplete_upstream; see per-frame provenance',
                      temporal_confounding_not_resolved=not upstream_complete, expected_frame_count=self.frames_per_position,
                      original_frames_retained_without_average=True,
                      no_object_truth_mask_required=True)
        writer.write('same_pose_report.json', legacy.json_bytes(report))
        writer.write('same_pose_report.md', analysis.repeat_markdown(report).encode())
        summary = {'schema': 2, 'scene': c.scene, 'position': label, 'trigger': trigger,
                   'acquisition_start': acquisition_start,
                   'first_rgb_stamp_ns': legacy.ns(pairs[0][0][2]) if pairs else None,
                   'last_rgb_stamp_ns': legacy.ns(pairs[-1][0][2]) if pairs else None,
                   'received_events': {k: len(v) for k, v in burst['events'].items()}, 'buffer_overflow': burst['overflow'],
                   'first_N_RGB_policy': 'first received frames after acquisition activation following explicit trigger and optional fixed delay; no error-based frame selection',
                   'planned_frame_count': self.frames_per_position, 'saved_RGB_frame_count': len(pairs),
                   'analysable_frame_count': len(analysis_frames), 'unused_depth_count': len(unused_depth),
                   'rois_fixed_before_capture': rois, 'source_signatures': {'collector': legacy.digest(Path(legacy.__file__).read_bytes()),
                                                                            'staged_capture': legacy.digest(Path(__file__).read_bytes()),
                                                                            'analysis': legacy.digest((HERE/'analysis.py').read_bytes())},
                   'calibration': after['calibration'], 'robot_description_sha256': after['robot_description_sha256'],
                   'processing_signature': processing_signature(legacy, after['camera']),
                   'timing': {'command_to_activation_sec': acquisition_start['monotonic_sec']-trigger['monotonic_sec'],
                              'capture_interval_sec': captured_end-acquisition_start['monotonic_sec'],
                              'capture_plus_save_and_diagnose_sec': time.monotonic()-acquisition_start['monotonic_sec'],
                              'command_plus_delay_capture_save_and_diagnose_sec': time.monotonic()-trigger['monotonic_sec']},
                   'status': report['status'], 'registration_verified': False,
                   'raw_sensor_depth_required': bool(getattr(c.args, 'require_upstream_depth', False)),
                   'raw_sensor_depth_complete_all_frames': upstream_complete and len(analysis_frames) == self.frames_per_position,
                   'frame_manifests_sha256': frame_manifests}
        if getattr(c, 'upstream', None) is not None:
            summary['source_signatures']['upstream_depth'] = legacy.digest((HERE/'upstream_depth.py').read_bytes())
        writer.write('summary.json', legacy.json_bytes(summary))
        if getattr(c, 'upstream', None) is not None:
            writer.write('upstream_depth_source.py', (HERE/'upstream_depth.py').read_bytes())
            c.upstream.selection = None
        for name, source in (('collector_source.py', Path(legacy.__file__)), ('staged_capture_source.py', Path(__file__)),
                             ('analysis_source.py', HERE/'analysis.py')):
            writer.write(name, source.read_bytes())
        writer.write('manifest.json', legacy.json_bytes({'status': 'closed_observation_bundle', 'files': writer.files.copy(),
                                                        'frame_manifests_sha256': frame_manifests, 'registration_verified': False}))
        if label == 'repeat':
            self.repeat_result = report
        else:
            self.positions[label] = {'folder': str(folder), 'frames': analysis_frames, 'rois': rois,
                                     'same_pose_status': report['status'], 'same_pose_alerts': report['alerts'],
                                     'calibration_sha256': after['calibration']['sha256'],
                                     'robot_model_sha256': after['robot_description_sha256'],
                                     'pipeline_signature': legacy.geometry_signature(after['camera']),
                                     'processing_signature': processing_signature(legacy, after['camera'])}
        c.saved_views += len(pairs)
        print('已保留 RGB 观测 {} / {}；可分析 RGB-D {} / {}：{}\n同姿态诊断：{}；配准仍未验证。'.format(
            len(pairs), self.frames_per_position, len(analysis_frames), self.frames_per_position,
            folder, report['status']), flush=True)
        if report['alerts']:
            print('需先定位：'+', '.join(report['alerts']), flush=True)
        return folder

    def compare(self):
        if not all(k in self.positions for k in ('A', 'B')):
            raise RuntimeError('当前场景尚无已采集的 A 与 B；不会移动相机或运行抓取模型。')
        a, b = self.positions['A'], self.positions['B']
        if len(a['frames']) != self.frames_per_position or len(b['frames']) != self.frames_per_position:
            raise RuntimeError('A/B 数据不完整，先报告采集问题。')
        folder = self._reserve('cross_view_diagnostic')
        writer = self.legacy.Writer(folder, self.c.store.check)
        results = []
        for index, (fa, fb) in enumerate(zip(a['frames'], b['frames'])):
            if any(f.get('base_from_optical') is None for f in (fa, fb)):
                results.append({'index': index, 'error': 'optical image-time pose unavailable'})
                continue
            za, zb = fa['depth_m'], fb['depth_m']; ka, kb = fa['intrinsics'], fb['intrinsics']
            ta, tb = fa['base_from_optical'], fb['base_from_optical']
            row = {'index': index, 'global': analysis.global_cloud_compare(za, zb, ka, kb, ta, tb),
                   'full_a_to_b': analysis.projective_compare(za, zb, ka, kb, np.linalg.inv(tb)@ta),
                   'full_b_to_a': analysis.projective_compare(zb, za, kb, ka, np.linalg.inv(ta)@tb), 'declared_static_regions': {}}
            for region in ('table', 'object'):
                ma = analysis.roi_mask(za.shape, a['rois'][region]['bounds_xyxy'])
                mb = analysis.roi_mask(zb.shape, b['rois'][region]['bounds_xyxy'])
                row['declared_static_regions'][region] = {
                    'a_to_b': analysis.projective_compare(za, zb, ka, kb, np.linalg.inv(tb)@ta, ma, mb),
                    'b_to_a': analysis.projective_compare(zb, za, kb, ka, np.linalg.inv(ta)@tb, mb, ma),
                    'selection': 'operator rectangles fixed before each acquisition; no small-residual selection'}
            results.append(row)
        report = {'schema': 1, 'scene': self.c.scene, 'A': a['folder'], 'B': b['folder'], 'all_index_pairs': results,
                  'input_kind': 'processed_depth_only; all original frames retained',
                  'calibration_versions_equal': a['calibration_sha256'] == b['calibration_sha256'],
                  'robot_model_versions_equal': a['robot_model_sha256'] == b['robot_model_sha256'],
                  'pipeline_geometry_signatures_equal': a['pipeline_signature'] == b['pipeline_signature'],
                  'processing_policy_signatures_equal': a['processing_signature'] == b['processing_signature'],
                  'visibility_note': 'source z-buffer geometric; target-behind conflicts ambiguous; all residuals also reported',
                  'registration_verified': False, 'temporal_history_confounding': 'unresolved without upstream frames/history ownership proof',
                  'no_ICP_no_transform_fit_no_motion': True,
                  'interpretation': 'table plane coincidence alone does not establish full 6D alignment; inspect object interior and visibility coverage too'}
        if all(f['metadata'].get('upstream', {}).get('complete') for view in (a, b) for f in view['frames']):
            report['input_kind'] = 'aligned_rectified_before_host_filters; native SDK Z16 retained alongside processed comparison'
            report['temporal_history_confounding'] = 'not used by geometry input; processed comparison retains original per-frame history'
        writer.write('cross_view_report.json', self.legacy.json_bytes(report))
        writer.write('manifest.json', self.legacy.json_bytes({'files': writer.files.copy()}))
        print('原始位姿直接投影报告：'+str(folder/'cross_view_report.json'), flush=True)

    def command(self, text):
        try:
            tokens = shlex.split(text.strip())
            lower = [v.lower() for v in tokens]
            if not tokens:
                return True
            if lower[0] in ('quit', 'q', 'exit'):
                return False
            if lower == ['preview']:
                self.preview()
            elif lower[0] == 'roi' and len(tokens) in (2, 6):
                self.set_roi(lower[1], [int(v) for v in tokens[2:]] if len(tokens) == 6 else None)
            elif (lower[0] == 'capture' and len(tokens) in (3, 5) and lower[2] == 'stationary'
                  and (len(tokens) == 3 or lower[3] == 'after')):
                label = lower[1] if lower[1] in ('repeat', 'return') else tokens[1].upper()
                if len(tokens) == 5:
                    self.capture(label, text.strip(), delay_sec=int(tokens[4]))
                else:
                    self.capture(label, text.strip())
            elif lower == ['status']:
                print(self.legacy.json_bytes({'live': self.c.status(), 'rois': self.rois,
                                               'required_upstream_depth': self.c.upstream.status() if getattr(self.c, 'upstream', None) is not None else None,
                                               'same_pose_status': self.repeat_result['status'] if self.repeat_result else 'not_captured',
                                               'position_diagnostics': {name: {'status': row['same_pose_status'],
                                                                             'alerts': row.get('same_pose_alerts', []),
                                                                             'folder': row['folder']}
                                                                        for name, row in self.positions.items()},
                                               'session_resume': self.resume_evidence,
                                               'A_capture_ready': bool(self.repeat_result and self.repeat_result['status'] == 'no_obvious_same_pose_anomaly'),
                                               'B_capture_ready': bool(self.repeat_result and self.repeat_result['status'] == 'no_obvious_same_pose_anomaly'
                                                                       and self.positions.get('A', {}).get('same_pose_status') == 'no_obvious_same_pose_anomaly')}).decode())
            elif lower[0] == 'resume' and len(tokens) == 2:
                self.resume_scene(tokens[1])
            elif lower == ['inspect']:
                self.stage1()
            elif lower == ['compare']:
                self.compare()
            elif lower == ['new']:
                self.c.scene = self.c.new_name()
                self.rois.clear(); self.positions.clear(); self.repeat_result = None; self.roi_shape = None
                self.resume_evidence = None
                print('新场景：'+self.c.scene+'；未清空或改变相机驱动滤波历史。')
            else:
                print('分阶段指令：preview / roi table / roi object / capture repeat stationary / status / quit。\n'
                      '恢复已保存场景：resume 场景编号（会重新校验文件、参数和同姿态结果）。\n'
                      '同姿态无明显异常后才可 capture A stationary、capture B stationary；compare 仅离线诊断。\n'
                      '可加 after 5：例如 capture A stationary after 5，固定倒计时后保留连续帧，Ctrl+C 可取消倒计时。\n'
                      'stationary 明确表示你已确认机械臂和物体停稳；空行和单独 A/B 不采集。')
        except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
            print('诊断停止在当前阶段：'+str(exc), flush=True)
        return True


def main(legacy):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--staged', action='store_true', help='staged workflow (now the default)')
    parser.add_argument('--inspect', action='store_true', help='stage1 only; no real images saved')
    parser.add_argument('--preview', action='store_true', help='show ROI preview before terminal commands')
    add_depth_source_arguments(parser)
    scene_group = parser.add_mutually_exclusive_group()
    scene_group.add_argument('--scene')
    scene_group.add_argument('--resume-scene', help='verify and recover a saved scene without recapturing or changing old files')
    parser.add_argument('--frames', type=int, default=10)
    parser.add_argument('--output-root', type=Path, default=legacy.DEFAULT_ROOT)
    parser.add_argument('--log-root', type=Path, help='existing mounted runtime log directory; stage1 reports use its audit subdirectory')
    parser.add_argument('--rgb-topic')
    parser.add_argument('--depth-topic')
    parser.add_argument('--depth-info-topic', default='/supervisor/camera/depth/camera_info')
    parser.add_argument('--base-frame', default='base_link')
    args = parser.parse_args()
    if not 2 <= args.frames <= 30:
        parser.error('frames must be 2..30, fixed for all positions in a session')
    if args.preview and not os.environ.get('DISPLAY'):
        parser.error('preview needs DISPLAY; terminal roi commands accept pixel rectangles')
    # Fixed acquisition budgets. They cannot be relaxed through CLI to make
    # a failing diagnostic appear to pass.
    args.sync_slop_sec, args.joint_slop_sec = .03, .05
    args.max_age_sec, args.wait_sec = .75, 4.
    store = legacy.Store(args.output_root); store.check()
    logs = args.log_root.expanduser().resolve() if args.log_root is not None else HERE/'logs'
    if not logs.parent.is_dir():
        parser.error('log parent is unavailable; no filesystem fallback')
    logs.mkdir(exist_ok=True)
    os.environ['ROS_LOG_DIR'] = str(logs)
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    socket.setdefaulttimeout(4)
    import rospy
    rospy.init_node('standalone_rgbd_staged_diagnostic', anonymous=True, disable_rosout=True)
    collector = collector_class(legacy)(args)
    session = Session(legacy, collector)
    try:
        if args.resume_scene:
            try:
                session.resume_scene(args.resume_scene)
            except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
                raise SystemExit('恢复未完成，未采集或改写旧数据：'+str(exc))
        if args.inspect:
            time.sleep(2)
            session.stage1()
            return
        print('只订阅现有数据，不移动、不运行抓取模型。\n目录：{}\n场景：{}\n'
              '先 preview 用 T/O 框选，再确认停稳后输入 capture repeat stationary，保存 {} 组连续数据。'.format(
                  store.root, collector.scene, args.frames), flush=True)
        if args.require_upstream_depth:
            print('本次必须保存 SDK 原生 Z16 和同帧滤波前深度；接口未就绪时不开始采集。\n'+str(collector.upstream.status()), flush=True)
        if args.preview:
            time.sleep(.5)
            session.preview()
        while not rospy.is_shutdown():
            try:
                command = input('RGB-D diagnostic> ')
            except EOFError:
                break
            if not session.command(command):
                break
    finally:
        rospy.signal_shutdown('diagnostic collector closed')
