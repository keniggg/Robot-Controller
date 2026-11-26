"""Recover R2's sealed exact numerical input. No node, socket, or device I/O."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  NUMEXPR_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import socket
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
R = B / 'grasp_records/20261103T093538.728111Z_5d0e988cd88d459287fa0a851ce3971b'
A = R / 'keyframes_audits/217eb7d44b2293816a6b08a833973e2674936519e59336133b0e804a601d429b.json'
parser = argparse.ArgumentParser()
parser.add_argument('--name', default='fk_search_replay_source_r2')
parser.add_argument('--record', choices=['attempt2', 'attempt1'], default='attempt2')
args = parser.parse_args()
assert Path(args.name).name == args.name and args.name.startswith('fk_search_replay_source_')
O = B / 'maintenance/r27_observation_planning_20261102/attempt2_observation_failure' / args.name
expected_manifest_sha = '5b8c219195491a6beb4d31b1970d289b48a1ae46c84329d593229f79c42276ba'
if args.record == 'attempt1':
    R = B / 'grasp_records/20261103T071544.996136Z_43e3869f5f654e71aadc84817e74c7c0'
    A = R / 'keyframes_audits/6f340f77435b77bc63023545b1d5e9c94653bb9a407f422d84f4c4bd8c292050.json'
    expected_manifest_sha = '0cd04a007eb2db0fc4df95488fbb55119a5167f03b7a4f10971da137ca8d0e3a'
CONFIG = B / 'ros_log/full_latest_r26_manual_20261102_r1/startup_configuration.json'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select
storage = select('ssd')
storage_binding = storage.validate(O)

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

assert not O.exists()
assert sha(A) == A.stem
assert sha(R / 'manifest.json') == expected_manifest_sha
assert sha(CONFIG) == '31ce0425fdd8d76d6bddab7f20f96349161538ebdb24bd119ead17c35d4623e6'
manifest = json.loads((R / 'manifest.json').read_text())
assert manifest['state'] == 'complete' and manifest['recorder_closed'] is True
bag_info = next(x for x in manifest['files'] if x['path'] == 'keyframes.bag')
bag_path = R / 'keyframes.bag'
bag_before = bag_path.stat()
assert bag_before.st_size == bag_info['size_bytes']

class OfflineSocket(socket.socket):
    def __new__(cls, *args, **kwargs):
        raise RuntimeError('No socket, ROS node, or device I/O in frozen-source recovery')

socket.socket = OfflineSocket
sys.path[:0] = [str(W / 'src/alicia_grasp_modes/src'),
               str(W / 'src/alicia_flexible_grasp_supervisor/src'),
               '/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
import rosbag
import rospy
import tf2_py
from tf.transformations import quaternion_matrix
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection
from alicia_grasp_modes.silhouette_observation_view_source import array_fingerprint

def matrix(transform, normalize=True):
    r, q = transform.transform.translation, transform.transform.rotation
    v = np.array([q.x, q.y, q.z, q.w])
    if normalize:
        v /= np.linalg.norm(v)
    m = quaternion_matrix(v)
    m[:3, 3] = [r.x, r.y, r.z]
    return m

def image(message):
    dtype = {'16UC1': '<u2', 'mono8': 'u1', 'bgr8': 'u1'}[message.encoding]
    channels = 3 if message.encoding == 'bgr8' else 1
    shape = ((message.height, message.width, channels) if channels > 1
             else (message.height, message.width))
    return np.frombuffer(message.data, dtype=dtype).reshape(shape).copy()

started = time.monotonic()
audit = json.loads(A.read_text())
stamp = audit['snapshot_stamp_ns']
failure = audit.get('observation_failure_diagnostics')
original = (failure['source']['captured_audit'] if failure
            else audit['selected']['observation_source_audit'])
search = (failure['joint_space_fk_search']['audit'] if failure
          else audit['selected']['observation_view']['proposal_search'])
depth_topic = '/supervisor/camera/depth/image_raw'
mask_topic = '/perception/object_mask'
status_topic = '/perception/unknown/detector_status'
metadata_topic = '/grasp_record/camera_runtime_metadata'
messages, statuses, metadata, static, dynamic = {}, [], [], [], []
with rosbag.Bag(str(bag_path), 'r') as bag:
    for topic, msg, received in bag.read_messages(topics=['/tf_static']):
        static.extend(msg.transforms)
    for topic, msg, received in bag.read_messages(
            topics=[depth_topic, mask_topic, status_topic, metadata_topic, '/tf'],
            start_time=rospy.Time.from_sec(stamp / 1e9 - 2),
            end_time=rospy.Time.from_sec(stamp / 1e9 + 5)):
        if topic in (depth_topic, mask_topic) and msg.header.stamp.to_nsec() == stamp:
            if topic in messages:
                assert bytes(messages[topic].data) == bytes(msg.data)
            messages[topic] = msg
        elif topic == status_topic:
            row = json.loads(msg.data)
            if row.get('source_stamp_ns') == stamp and row.get('state') == 'ready':
                statuses.append(row)
        elif topic == metadata_topic:
            row = json.loads(msg.data)
            if row.get('status') == 'available':
                metadata.append(row)
        elif topic == '/tf':
            dynamic.extend(msg.transforms)
assert len(messages) == 2 and statuses and metadata, (list(messages), len(statuses), len(metadata))
raw, mask = image(messages[depth_topic]), image(messages[mask_topic])
buffer = tf2_py.BufferCore(rospy.Duration(20.))
for transform in static:
    buffer.set_transform_static(transform, 'sealed_offline')
for transform in sorted(dynamic, key=lambda t: t.header.stamp.to_nsec()):
    buffer.set_transform(transform, 'sealed_offline')
source_time = rospy.Time(stamp // 10**9, stamp % 10**9)
mount = matrix(buffer.lookup_transform_core('tool0', 'camera_link', source_time))
base_camera = matrix(buffer.lookup_transform_core('base_link', 'camera_link', source_time), normalize=False)
C = np.eye(4)
C[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
optical = base_camera @ C
camera = original['camera_parameters']
geometry = audit['replay_geometry']
ys, xs = np.nonzero((raw > 0) & (mask == 0))
z = raw[ys, xs].astype(float) * camera['depth_scale']
points = np.column_stack(((xs - camera['cx']) * z / camera['fx'],
                          (ys - camera['cy']) * z / camera['fy'], z))
points = points @ optical[:3, :3].T + optical[:3, 3]
normal = np.asarray(geometry['support_normal_base'])
offset = geometry['support_offset_m']
support = points[np.abs(points @ normal + offset) <= original['support_distance_tolerance_m']]
center = np.asarray(geometry['obb_center_base_m'])
rotation, size = np.asarray(geometry['R_base_obb']), np.asarray(geometry['obb_size_xyz_m'])
corners = center + (np.asarray(list(itertools.product((-.5, .5), repeat=3))) * size) @ rotation.T
reference = optical @ C.T @ np.linalg.inv(mount)
arrival_options = []
for status in statuses:
    for item in metadata:
        candidate = capture_arrival_projection(status, audit['grasp_mode_selection'], stamp, item['parameters'])
        if candidate['audit'] == original['arrival_projection']:
            arrival_options.append(candidate)
assert arrival_options, 'No exact arrival source/camera metadata match'
arrival = arrival_options[0]
arrays = dict(raw_depth=raw, raw_mask=mask, points_base=support, corners_base=corners,
              center_base=center, tool_from_camera=mount, base_from_camera=base_camera,
              base_from_optical=optical, base_from_tool=reference,
              prism_base=arrival['prism_base'], rgb_valid=arrival['rgb_valid'],
              invalid_integral=arrival['invalid_integral'])
checks = {}
for key, field in [('raw_depth', 'raw_depth_sha256'), ('raw_mask', 'raw_mask_sha256'),
                   ('points_base', 'support_points_sha256'), ('corners_base', 'conservative_target_corners_sha256'),
                   ('tool_from_camera', 'tool_camera_sha256'), ('base_from_optical', 'base_optical_sha256'),
                   ('base_from_tool', 'frozen_tool_reference_sha256')]:
    actual = array_fingerprint(arrays[key])
    checks[field] = dict(original=original[field], actual=actual, exact=actual == original[field])
for field in ('footprint_sha256', 'support_plane_sha256', 'prism_sha256', 'rgb_valid_sha256',
              'invalid_integral_sha256', 'camera_signature'):
    actual = arrival['audit'][field]
    checks[field] = dict(original=original['arrival_projection'][field], actual=actual,
                         exact=actual == original['arrival_projection'][field])
model = W / '.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
assert sha(model) == search['model_sha256']
parameters = json.loads(CONFIG.read_text())['parameters']
prefix = '/grasp_6d/remote/gripper_geometry/'
gripper = dict(max_inner_gap_m=parameters[prefix + 'max_inner_gap_m'],
               jaw_clearance_each_side_m=parameters[prefix + 'width_safety_margin_per_side_m'],
               finger_size_xyz_m=parameters[prefix + 'finger_box_xyz_m'],
               palm_size_xyz_m=parameters[prefix + 'palm_box_xyz_m'],
               support_clearance_m=parameters.get(prefix + 'support_clearance_m', .003))
source = dict(binding=(failure['source']['captured_binding'] if failure
                       else audit['selected']['observation_source_binding']), camera=camera,
              geometry={k: geometry[k] for k in ('support_normal_base', 'support_offset_m',
                                                'R_base_obb', 'obb_size_xyz_m')},
              view_limits=original['view_limits'])
endpoint_errors = next(row['endpoint_checks']['arrival_error_box_visibility']['goal_error_bounds_rad']
    for row in search['directions'] if 'arrival_error_box_visibility' in row.get('endpoint_checks', {}))
bag_after = bag_path.stat()
assert (bag_before.st_size, bag_before.st_mtime_ns, bag_before.st_ino) == (
        bag_after.st_size, bag_after.st_mtime_ns, bag_after.st_ino)
assert not rospy.core.is_initialized()
metadata_result = dict(schema=1, kind='sealed_actual_frozen_fk_source', record_label=args.record,
    storage_binding=storage_binding,
    source_audit_path=str(A), source_audit_sha256=sha(A), source_audit=original,
    source=source, arrival_audit=arrival['audit'], checks=checks,
    all_array_hashes_exact=all(v['exact'] for v in checks.values()),
    arrival_audit_exact=arrival['audit'] == original['arrival_projection'],
    original_search_audit=search, current_joint_positions=search['current_joint_positions'],
    gaps=audit['observe_return']['measured_missing_sides'],
    joint_error_bounds_rad=search['joint_error_bounds_rad'], endpoint_error_bounds_rad=endpoint_errors,
    gripper=gripper, opening_width_m=min(gripper['max_inner_gap_m'], parameters['/gripper/open_position_m']),
    depth_uncertainty_m=search['endpoint_acceptance_uncertainty_m'],
    side_depth_uncertainty_m=search['optical_side_uncertainty_m'],
    predicted_gain_target_m=search['predicted_gain_target_m'],
    effective_gain_target_m=search['effective_gain_target_m'],
    model_path=str(model), model_sha256=sha(model), configuration_path=str(CONFIG),
    configuration_sha256=sha(CONFIG), bag_path=str(bag_path), sealed_bag_sha256=bag_info['sha256'],
    bag_hash_recomputed_by_this_script=False, bag_stat=[bag_after.st_size, bag_after.st_mtime_ns, bag_after.st_ino],
    manifest_sha256=sha(R / 'manifest.json'), exact_support_point_count=len(support),
    indexed_read_window_sec=[stamp / 1e9 - 2, stamp / 1e9 + 5],
    exact_stamp_ns=stamp, elapsed_sec=time.monotonic() - started,
    source_recovery_script_sha256=sha(__file__), numpy_version=np.__version__, numpy_path=np.__file__,
    python_no_user_site=os.environ.get('PYTHONNOUSERSITE'),
    ROS_initialized=False, execution_authority=False,
    current_freshness_restored=False, source_clock_or_input_freshness_authority=False,
    reconstruction_boundary='Raw arrays from sealed bag; TF-derived arrays and arrival prism reconstructed by original functions, then compared byte-for-byte by original hashes; no inferred replacement arrays.')
storage.validate(O, expected=storage_binding)
O.mkdir(exist_ok=False)
np.savez_compressed(O / 'source.npz', **arrays)
metadata_result['source_npz_sha256'] = sha(O / 'source.npz')
(O / 'source.json').write_text(json.dumps(metadata_result, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
print(json.dumps(dict(output=str(O), checks=checks, exact=metadata_result['all_array_hashes_exact'],
    arrival_exact=metadata_result['arrival_audit_exact'], support_points=len(support),
    source_json_sha256=sha(O / 'source.json'), source_npz_sha256=metadata_result['source_npz_sha256'],
    elapsed_sec=metadata_result['elapsed_sec']), ensure_ascii=False, indent=2))
