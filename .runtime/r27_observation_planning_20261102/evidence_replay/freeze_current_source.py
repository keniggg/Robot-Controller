"""Recover an exact sealed RGB-D input using indexed bag reads; no ROS I/O."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import sys, json, hashlib, itertools, socket, time, argparse
from pathlib import Path
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
parser=argparse.ArgumentParser();parser.add_argument('--label',choices=['current_first','previous_first','previous_accepted'],default='current_first');args=parser.parse_args()
comparison=json.loads((B/'maintenance/r26_restart_20261102/observation_failure_comparison_r1/comparison.json').read_text())
item=next(r for r in comparison['comparisons'] if r['label']==args.label)
A=Path(item['audit']['path']);R=A.parents[1]
O=B/'maintenance/r27_observation_planning_20261102/evidence_compare'/('current_source_exact_r3' if args.label=='current_first' else args.label+'_source_exact_r1')
sys.path[:0] = [str(W/'src/alicia_grasp_modes/src'), str(W/'src/alicia_flexible_grasp_supervisor/src'), '/opt/ros/noetic/lib/python3/dist-packages']
class OfflineSocket(socket.socket):
    def __new__(cls, *a, **k):
        raise RuntimeError('No sockets in source reconstruction')
socket.socket = OfflineSocket
import numpy as np
import rosbag, rospy, tf2_py
from tf.transformations import quaternion_matrix
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection
from alicia_grasp_modes.silhouette_observation_view_source import array_fingerprint
from alicia_grasp_modes.silhouette_observation_order import transform_fingerprint

def matrix(t, normalize=True):
    r, q = t.transform.translation, t.transform.rotation
    v = np.array([q.x, q.y, q.z, q.w])
    if normalize: v /= np.linalg.norm(v)
    m = quaternion_matrix(v); m[:3, 3] = [r.x, r.y, r.z]
    return m

def image(msg):
    dtype = {'16UC1': '<u2', 'mono8': 'u1', 'bgr8': 'u1'}[msg.encoding]
    channels = 3 if msg.encoding == 'bgr8' else 1
    shape = (msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width)
    return np.frombuffer(msg.data, dtype=dtype).reshape(shape).copy()

def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()

audit = json.loads(A.read_text()); stamp = audit['snapshot_stamp_ns']
failure=audit.get('observation_failure_diagnostics')
original=(failure['source']['captured_audit'] if failure else audit['selected']['observation_source_audit'])
search=(failure['joint_space_fk_search']['audit'] if failure else audit['selected']['observation_view']['proposal_search'])
assert sha(A) == A.stem
manifest = json.loads((R/'manifest.json').read_text())
assert manifest['state'] == 'complete' and manifest['recorder_closed']
depth_topic = '/supervisor/camera/depth/image_raw'
mask_topic = '/perception/object_mask'
status_topic = '/perception/unknown/detector_status'
metadata_topic = '/grasp_record/camera_runtime_metadata'
messages, statuses, metadata, static, dynamic = {}, [], [], [], []
started = time.monotonic()
with rosbag.Bag(str(R/'keyframes.bag'), 'r') as bag:
    for topic, msg, received in bag.read_messages(topics=['/tf_static']): static.extend(msg.transforms)
    for topic, msg, received in bag.read_messages(topics=[depth_topic, mask_topic, status_topic, metadata_topic, '/tf'],
            start_time=rospy.Time.from_sec(stamp/1e9-2), end_time=rospy.Time.from_sec(stamp/1e9+5)):
        if topic in [depth_topic, mask_topic] and msg.header.stamp.to_nsec() == stamp:
            messages[topic] = msg
        elif topic == status_topic:
            row = json.loads(msg.data)
            if row.get('source_stamp_ns') == stamp and row.get('state') == 'ready': statuses.append(row)
        elif topic == metadata_topic:
            row = json.loads(msg.data)
            if row.get('status') == 'available': metadata.append(row)
        elif topic == '/tf': dynamic.extend(msg.transforms)
assert len(messages) == 2 and statuses and metadata, (list(messages), len(statuses), len(metadata))
raw, mask = image(messages[depth_topic]), image(messages[mask_topic])
buffer = tf2_py.BufferCore(rospy.Duration(20.))
for t in static: buffer.set_transform_static(t, 'sealed_offline')
for t in sorted(dynamic, key=lambda t: t.header.stamp.to_nsec()): buffer.set_transform(t, 'sealed_offline')
rt = rospy.Time(stamp//10**9, stamp%10**9)
mount = matrix(buffer.lookup_transform_core('tool0', 'camera_link', rt))
base_camera = matrix(buffer.lookup_transform_core('base_link', 'camera_link', rt), normalize=False)
C = np.eye(4); C[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]
optical = base_camera @ C
camera = original['camera_parameters']; geometry = audit['replay_geometry']
ys,xs = np.nonzero((raw>0)&(mask==0)); z=raw[ys,xs].astype(float)*camera['depth_scale']
p = np.column_stack(((xs-camera['cx'])*z/camera['fx'], (ys-camera['cy'])*z/camera['fy'], z))
points = p@optical[:3,:3].T+optical[:3,3]
normal=np.asarray(geometry['support_normal_base']); offset=geometry['support_offset_m']
support=points[np.abs(points@normal+offset)<=.002]
center=np.asarray(geometry['obb_center_base_m']); rotation=np.asarray(geometry['R_base_obb']); size=np.asarray(geometry['obb_size_xyz_m'])
corners=center+(np.asarray(list(itertools.product((-.5,.5),repeat=3)))*size)@rotation.T
reference=optical@C.T@np.linalg.inv(mount)
full_camera=metadata[0]['parameters']
selection=audit['grasp_mode_selection']
arrival=capture_arrival_projection(statuses[0], selection, stamp, full_camera)
arrays=dict(raw_depth=raw,raw_mask=mask,points_base=support,corners_base=corners,center_base=center,
            tool_from_camera=mount,base_from_camera=base_camera,base_from_optical=optical,base_from_tool=reference,
            prism_base=arrival['prism_base'],rgb_valid=arrival['rgb_valid'],invalid_integral=arrival['invalid_integral'])
checks={}
for key, field in [('raw_depth','raw_depth_sha256'),('raw_mask','raw_mask_sha256'),('points_base','support_points_sha256'),
                   ('corners_base','conservative_target_corners_sha256'),('tool_from_camera','tool_camera_sha256'),
                   ('base_from_optical','base_optical_sha256'),('base_from_tool','frozen_tool_reference_sha256')]:
    actual=array_fingerprint(arrays[key]); checks[field]=dict(original=original[field],actual=actual,exact=actual==original[field])
for field in ['footprint_sha256','support_plane_sha256','prism_sha256','rgb_valid_sha256','invalid_integral_sha256','camera_signature']:
    actual=arrival['audit'][field]; checks[field]=dict(original=original['arrival_projection'][field],actual=actual,exact=actual==original['arrival_projection'][field])
model=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
model_sha=sha(model)
assert model_sha == search['model_sha256'], model_sha
source=dict(binding=(failure['source']['captured_binding'] if failure else audit['selected']['observation_source_binding']),camera=camera,
    geometry={k:geometry[k] for k in ['support_normal_base','support_offset_m','R_base_obb','obb_size_xyz_m']},
    view_limits=original['view_limits'])
endpoint_errors=next((d['endpoint_checks']['arrival_error_box_visibility']['goal_error_bounds_rad']
    for d in search['directions'] if d.get('endpoint_checks',{}).get('arrival_error_box_visibility')),None)
if endpoint_errors is None:
    if audit.get('selected'):
        endpoint_errors=audit['selected']['observation_view']['proposal']['endpoint_checks']['arrival_error_box_visibility']['goal_error_bounds_rad']
    else:
        known=json.loads((B/'maintenance/r27_observation_planning_20261102/evidence_compare/previous_accepted_source_exact_r1/source.json').read_text())
        endpoint_errors=known['endpoint_error_bounds_rad']
meta=dict(schema=1,scope='exact_sealed_source_endpoint_diagnostic_only',source=source,arrival_audit=arrival['audit'],
    source_audit=original,source_audit_path=str(A),source_audit_sha256=sha(A),model_path=str(model),model_sha256=model_sha,
    current_joint_positions=search['current_joint_positions'],gaps=audit['observe_return']['measured_missing_sides'],
    joint_error_bounds_rad=search['joint_error_bounds_rad'],endpoint_error_bounds_rad=endpoint_errors,
    opening_width_m=.05,original_search_audit=search,checks=checks,arrival_audit_exact=arrival['audit']==original['arrival_projection'],
    all_array_hashes_exact=all(c['exact'] for c in checks.values()),bag_path=str(R/'keyframes.bag'),
    bag_stat=[(R/'keyframes.bag').stat().st_size,(R/'keyframes.bag').stat().st_mtime_ns],
    indexed_read_window_sec=[stamp/1e9-2,stamp/1e9+5],elapsed_sec=time.monotonic()-started,
    ROS_initialized=rospy.core.is_initialized(),execution_authority=False)
O.mkdir(parents=True,exist_ok=False)
np.savez_compressed(O/'source.npz',**arrays)
meta['source_npz_sha256']=sha(O/'source.npz')
(O/'source.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False)+'\n')
print(json.dumps(dict(output=str(O),all_exact=meta['all_array_hashes_exact'],arrival_exact=meta['arrival_audit_exact'],checks=checks,elapsed_sec=meta['elapsed_sec']),indent=2))
