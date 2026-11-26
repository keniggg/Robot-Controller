"""Offline synthetic fixtures only. No ROS node, publishers or hardware access."""
import ast
from collections import deque
import copy
import importlib.util
import io
import json
import os
from pathlib import Path
import struct
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import genpy
import numpy as np
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import TransformStamped


SOURCE = Path(__file__).resolve().parents[1] / 'dual_view_rgbd_capture.py'
spec = importlib.util.spec_from_file_location('standalone_rgbd', SOURCE)
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


def stamp():
    return genpy.Time(*divmod(time.time_ns(), 10**9))


def image(encoding='16UC1', width=2, height=2, step=4, data=None, big=0):
    msg = Image()
    msg.header.stamp, msg.header.frame_id = stamp(), 'camera_link'
    msg.encoding, msg.width, msg.height = encoding, width, height
    msg.step, msg.is_bigendian = step, big
    msg.data = bytes(step*height) if data is None else data
    msg._connection_header = {'callerid': '/supervisor_camera'}
    return msg


class Fixture(unittest.TestCase):
    def setUp(self):
        base = os.environ.get('RGBD_TEST_ROOT')
        self.temp = tempfile.TemporaryDirectory(prefix='synthetic_only_', dir=base)
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()


class ImageTests(Fixture):
    def test_uint16_padding_and_ros_roundtrip(self):
        raw = struct.pack('<HHH', 0, 65535, 4321) + b'XY' + struct.pack('<HHH', 1, 10000, 9) + b'ZZ'
        msg = image(width=3, step=8, data=raw)
        expected = np.array([[0, 65535, 4321], [1, 10000, 9]], dtype='<u2')
        np.testing.assert_array_equal(capture.image_array(msg), expected)
        writer, issues = capture.Writer(self.root), []
        row = writer.image('depth', (1.0, 123, msg), '/depth', issues)
        restored = Image().deserialize((self.root/'depth.rosmsg').read_bytes())
        self.assertEqual(restored.data, msg.data)
        self.assertEqual(restored.step, 8)
        np.testing.assert_array_equal(np.load(self.root/row['array']), expected)
        self.assertEqual(issues, [])

    def test_big_endian_uint16(self):
        raw = struct.pack('>HHHH', 1, 65535, 32769, 12345)
        msg = image(data=raw, big=1)
        array = capture.image_array(msg)
        self.assertEqual(array.dtype.str, '>u2')
        self.assertEqual(array.tobytes(), raw)
        writer = capture.Writer(self.root)
        writer.image('depth', (0., 1, msg), '/depth', [])
        self.assertEqual(np.load(self.root/'depth.npy').tobytes(), raw)

    def test_float32_nan_payload_and_infinity_unchanged(self):
        raw = struct.pack('<IIII', 0x7fc01234, 0x7f800000, 0, 0x3f800001)
        msg = image(encoding='32FC1', step=8, data=raw)
        capture.Writer(self.root).image('depth', (0., 1, msg), '/depth', [])
        self.assertEqual(np.load(self.root/'depth.npy').tobytes(), raw)

    def test_float64_precision(self):
        raw = struct.pack('<dddd', 1.0000000000000002, -1e100, 1e-200, 0.)
        self.assertEqual(capture.image_array(image('64FC1', step=16, data=raw)).tobytes(), raw)

    def test_unknown_encoding_still_preserves_serialized_observation(self):
        msg, issues = image('custom_depth'), []
        row = capture.Writer(self.root).image('depth', (0., 1, msg), '/depth', issues)
        self.assertTrue((self.root/row['serialized']).is_file())
        self.assertNotIn('array', row)
        self.assertIn('depth_array_unavailable', issues[0])

    def test_invalid_payload_rejected(self):
        for msg in (image(data=b'bad'), image(step=1), image(width=0)):
            with self.assertRaises(ValueError):
                capture.image_array(msg)


class AssociationTests(unittest.TestCase):
    def test_post_command_requirement_and_stale_header_rejection(self):
        msg = image()
        now = msg.header.stamp.to_nsec()
        self.assertIsNone(capture.select_pair([(1., now, msg)], [(1., now, msg)],
                                              2., now-100, 3., now+100, 10**9, 1000))
        msg.header.stamp = genpy.Time(1)
        self.assertIsNone(capture.select_pair([(3., now, msg)], [(3., now, msg)],
                                              2., now-100, 3., now, 10**9, 1000))

    def test_pair_tolerance_and_missing_clock(self):
        rgb, depth = image(), image()
        now = ns = rgb.header.stamp.to_nsec()
        depth.header.stamp = genpy.Time(*divmod(now+5_000_000, 10**9))
        pair = capture.select_pair([(3., now, rgb)], [(3., now, depth)],
                                   2., now-1, 3., now+6_000_000, 10**9, 30_000_000)
        self.assertIsNotNone(pair)
        self.assertEqual(abs(capture.ns(pair[0][2])-capture.ns(pair[1][2])), 5_000_000)
        rgb.header.stamp = depth.header.stamp = genpy.Time()
        pair = capture.select_pair([(3., now, rgb)], [(3., now, depth)],
                                   2., now-1, 3., now+1, 10**9, 30_000_000)
        self.assertIsNotNone(pair)  # Allowed raw observations, with missing clocks.
        self.assertFalse(capture.ns(pair[0][2]))

    def test_geometry_signature_ignores_dynamic_filter_telemetry_but_not_generation(self):
        cfg = {'width': 20, 'runtime_profile': {'geometry_activation_stamp_ns': '10',
                                              'stationary_temporal': {'value': 1}}}
        other = copy.deepcopy(cfg)
        other['runtime_profile']['stationary_temporal']['value'] = 2
        self.assertEqual(capture.geometry_signature(cfg), capture.geometry_signature(other))
        other['runtime_profile']['geometry_activation_stamp_ns'] = '11'
        self.assertNotEqual(capture.geometry_signature(cfg), capture.geometry_signature(other))


class StoreTests(Fixture):
    def test_views_are_exclusive_and_scenes_independent(self):
        store = capture.Store(self.root)
        a = store.reserve('scene_1', 'view_A')
        (a/'old').write_text('must survive')
        with self.assertRaises(FileExistsError):
            store.reserve('scene_1', 'view_A')
        self.assertEqual((a/'old').read_text(), 'must survive')
        self.assertTrue(store.reserve('scene_1', 'view_B').is_dir())
        self.assertTrue(store.reserve('scene_2', 'view_A').is_dir())

    def test_path_traversal_and_symlink_refused(self):
        store = capture.Store(self.root)
        for name in ('../other', '.', '/tmp', 'a/b'):
            with self.assertRaises(ValueError):
                store.reserve(name, 'view_A')
        (self.root/'linked').symlink_to(self.root, target_is_directory=True)
        with self.assertRaises(ValueError):
            store.reserve('linked', 'view_A')

    def test_writer_verifies_sha_and_refuses_overwrite(self):
        writer = capture.Writer(self.root)
        writer.write('sample', b'bytes')
        self.assertEqual(writer.files['sample']['sha256'], capture.digest(b'bytes'))
        with self.assertRaises(FileExistsError):
            writer.write('sample', b'different')

    def test_filesystem_identity_guard(self):
        store = capture.Store(self.root)
        store.device = -123
        with self.assertRaises(RuntimeError):
            store.check()


class CaptureTests(Fixture):
    def collector(self):
        obj = object.__new__(capture.Collector)
        obj.store = capture.Store(self.root)
        obj.scene, obj.lock = 'scene_synthetic', threading.Lock()
        obj.saved_views = 0
        obj.args = SimpleNamespace(wait_sec=.5, max_age_sec=.75, sync_slop_sec=.03, joint_slop_sec=.05)
        obj.ros = SimpleNamespace(Time=SimpleNamespace(now=stamp), is_shutdown=lambda: False,
                                  get_param=lambda key, default: default)
        obj.topics = {'rgb': '/rgb', 'depth': '/depth', 'rgb_info': '/info',
                      'depth_info': '/depth_info', 'joints': '/alicia_d/accepted_joint_states'}
        obj.buffers = {key: deque(maxlen=8) for key in ('rgb', 'depth', 'rgb_info', 'depth_info', 'joints')}
        obj.static_tf, obj.dynamic_tf = {}, deque()
        snapshot = {'camera': {}, 'handeye': {}, 'calibration': {'path': None, 'sha256': None},
                    'robot_description_sha256': capture.digest(b''), 'publishers': {},
                    '_calibration_bytes': None, '_model': ''}
        obj.snapshot = lambda: copy.deepcopy(snapshot)
        obj.lookup = lambda *a, **kw: (None, {'available': False, 'reason': 'synthetic missing TF'})
        return obj

    def producer(self, obj, stop):
        while not stop.is_set():
            rgb = image('bgr8', step=6, data=bytes(12))
            depth = image()
            depth.header.stamp = rgb.header.stamp
            for key, msg in (('rgb', rgb), ('depth', depth)):
                obj.receive(msg, key)
            stop.wait(.01)

    def test_save_incomplete_views_and_manifest_readback(self):
        obj = self.collector()
        stop = threading.Event()
        thread = threading.Thread(target=self.producer, args=(obj, stop))
        thread.start()
        try:
            for view in ('view_A', 'view_B'):
                folder = obj.save(view)
                metadata = json.loads((folder/'metadata.json').read_text())
                manifest = json.loads((folder/'manifest.json').read_text())
                self.assertFalse(metadata['quality']['registration_verified'])
                self.assertIsNone(metadata['joint_state'])
                self.assertEqual(metadata['quality']['object_mask'], 'not_generated')
                self.assertFalse(metadata['camera_to_base_transforms']['rgb']['available'])
                self.assertEqual(metadata['synchronization']['rgb_depth_skew_ns'], 0)
                self.assertGreaterEqual(metadata['images']['rgb']['stamp_ns'], metadata['trigger']['ros_ns'])
                for name, row in manifest['files'].items():
                    self.assertEqual(capture.digest((folder/name).read_bytes()), row['sha256'], name)
            old = (self.root/obj.scene/'view_A'/'depth.rosmsg').read_bytes()
            with self.assertRaises(FileExistsError):
                obj.save('view_A')
            self.assertEqual(old, (self.root/obj.scene/'view_A'/'depth.rosmsg').read_bytes())
        finally:
            stop.set()
            thread.join()

    def test_no_images_does_not_create_scene(self):
        obj = self.collector()
        obj.args.wait_sec = .025
        with self.assertRaises(RuntimeError):
            obj.save('view_A')
        self.assertFalse((self.root/obj.scene).exists())

    def test_runtime_geometry_binding_scale_and_mismatched_frames(self):
        obj = self.collector()
        rgb, depth = image('bgr8', step=6), image()
        depth.header.stamp = rgb.header.stamp
        pair = ((1., 1, rgb), (1., 1, depth))
        intrinsic = dict(width=2, height=2, fx=100., fy=101., cx=.5, cy=.6)
        cfg = dict(width=2, height=2, frame_id='camera_link', color_topic='/rgb', depth_topic='/depth',
                   depth_scale=.0001, simulate=False,
                   runtime_profile=dict(geometry_intrinsics=intrinsic, geometry_activation_stamp_ns='1',
                                        alignment=dict(enabled=True, target_stream='color'),
                                        depth_scale_m_per_unit=.0001, depth_scale_source='sdk_depth_sensor',
                                        source='realsense_active_profile'))
        before = dict(camera=cfg, publishers={'/rgb': ['/supervisor_camera'], '/depth': ['/supervisor_camera']})
        issues = []
        result = obj.geometry(pair, before, before, issues)
        self.assertTrue(result['bound_to_saved_images'])
        self.assertTrue(result['depth_scale_confirmed'])
        self.assertTrue(result['rgb_and_depth_share_reported_intrinsics'])
        self.assertEqual(issues, [])
        depth.header.frame_id = 'different_frame'
        issues = []
        self.assertFalse(obj.geometry(pair, before, before, issues)['bound_to_saved_images'])
        self.assertIn('rgb_depth_alignment_unconfirmed', issues)
        depth.header.frame_id = 'camera_link'
        after = copy.deepcopy(before)
        after['camera']['runtime_profile']['geometry_activation_stamp_ns'] = '2'
        issues = []
        self.assertFalse(obj.geometry(pair, before, after, issues)['bound_to_saved_images'])
        self.assertIn('camera_geometry_changed_during_capture', issues)
        after = copy.deepcopy(before)
        after['camera']['depth_scale'] = .001
        self.assertFalse(obj.geometry(pair, after, after, [])['depth_scale_confirmed'])

    def test_tf_direction_uses_requested_source_time_and_rejects_invalid_transform(self):
        obj = self.collector()
        obj.args.base_frame = 'base_link'
        obj.ros.Duration = lambda seconds: seconds
        requested = genpy.Time(123, 456)
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = 'base_link', 'camera_link'
        msg.header.stamp = requested
        msg.transform.translation.x = 10.
        msg.transform.translation.y = 20.
        msg.transform.translation.z = 30.
        msg.transform.rotation.z = msg.transform.rotation.w = 2**-.5
        obj.tf = SimpleNamespace(lookup_transform=Mock(return_value=msg))
        transform, record = capture.Collector.lookup(obj, 'camera_link', requested)
        obj.tf.lookup_transform.assert_called_once_with('base_link', 'camera_link', requested, .25)
        np.testing.assert_allclose(np.asarray(record['T_target_from_source']) @ [1, 0, 0, 1],
                                   [10, 21, 30, 1], atol=1e-12)
        msg.transform.translation.x = float('nan')
        transform, record = capture.Collector.lookup(obj, 'camera_link', requested)
        self.assertIsNone(transform)
        self.assertFalse(record['available'])
        obj.tf.lookup_transform.reset_mock()
        transform, record = capture.Collector.lookup(obj, 'camera_link', genpy.Time())
        obj.tf.lookup_transform.assert_not_called()
        self.assertFalse(record['available'])

    def test_only_explicit_save_commands_invoke_save(self):
        obj = self.collector()
        obj.save = Mock()
        for command in ('', 'a', 'A', 'B', 'save', 'save C', 'new', 'quit'):
            obj.command(command)
        obj.save.assert_not_called()
        obj.command('save A')
        obj.command('save B')
        self.assertEqual([call.args for call in obj.save.call_args_list], [('view_A',), ('view_B',)])

    def test_no_control_or_device_api_in_standalone_source(self):
        tree = ast.parse(SOURCE.read_text())
        forbidden = {'Publisher', 'ServiceProxy', 'set_param', 'delete_param', 'send_goal',
                     'sendTransform', 'system', 'Popen', 'pipeline', 'start_camera'}
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                self.assertNotIn(node.func.attr, forbidden)
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                modules = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or '']
                self.assertFalse(any('alicia_flexible_grasp' in m or 'pyrealsense' in m for m in modules))


if __name__ == '__main__':
    unittest.main()
