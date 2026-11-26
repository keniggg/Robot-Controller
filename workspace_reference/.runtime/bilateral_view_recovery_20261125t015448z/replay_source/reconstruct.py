"""Reconstruct request 730 from sealed files only; no ROS initialization/network.

This does not run an optimizer, qualify motion, or replace any original audit.
"""
import hashlib
import json
import socket
import sys
from pathlib import Path
from types import SimpleNamespace as NS

def prohibit(*args, **kwargs):
    raise RuntimeError('offline reconstruction forbids network connections')
socket.socket.connect = prohibit
socket.socket.connect_ex = prohibit

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path[:0] = [str(W/'src/alicia_grasp_modes/src'),
               str(W/'src/alicia_flexible_grasp_supervisor/src'),
               str(W/'devel/lib/python3/dist-packages'),
               '/opt/ros/noetic/lib/python3/dist-packages', str(W/'tools')]
import cv2
import numpy as np
import rosbag
import rospy
import tf2_py
import yaml
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_flexible_grasp.robot.observation_arrival_reserve import observation_goal_error_bounds
from alicia_grasp_modes.silhouette_observation_view_source import measured_view_source
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection
from experiment_storage import select

BASE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
RID = '20261124T124118.317562Z_061f2a584bee447da09385055809b3ee'
RECORD = BASE/'grasp_records'/RID
AUDIT_SHA = '835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d'
OUT = BASE/'maintenance/bilateral_view_recovery_20261125t015448z/replay_source'
CONTROL = BASE/'maintenance/manual_reference_cleanup_fix_20261124t123254066042z_7ec188/unchanged_control_parameters.json'
MODEL = W/'.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf'

def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda: f.read(1024*1024), b''): h.update(chunk)
    return h.hexdigest()

def plain(x):
    if isinstance(x, dict): return {k: plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)): return [plain(v) for v in x]
    if isinstance(x, np.ndarray): return x.tolist()
    if isinstance(x, np.generic): return x.item()
    return x

def save(name, data):
    with (OUT/name).open('x', encoding='utf-8') as f:
        json.dump(plain(data), f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')

def image_array(m):
    dt, channels = {'bgr8': ('u1', 3), '16UC1': ('<u2', 1), 'mono8': ('u1', 1)}[m.encoding]
    a = np.frombuffer(m.data, dtype=dt).reshape(m.height, m.step//np.dtype(dt).itemsize)
    a = a[:, :m.width*channels]
    return a.reshape(m.height, m.width, channels) if channels > 1 else a

storage = select('ssd', path=OUT)
identity = storage.validate(OUT, subtree=storage.maintenance_root)
OUT.mkdir(exist_ok=False)
report = {'physical_steps': 0, 'network_connections': 0, 'ros_initialized': False,
          'optimizer_executed': False, 'storage': identity, 'checks': []}

def check(name, actual, expected):
    ok = actual == expected
    report['checks'].append(dict(name=name, passed=ok, actual=actual, expected=expected))
    return ok

try:
    ap = RECORD/'keyframes_audits'/f'{AUDIT_SHA}.json'
    check('audit_sha256', sha(ap), AUDIT_SHA)
    audit = json.loads(ap.read_text())
    manifest = json.loads((RECORD/'manifest.json').read_text())
    expected_bag = next(r['sha256'] for r in manifest['files'] if r['path']=='keyframes.bag')
    check('sealed_bag_sha256', sha(RECORD/'keyframes.bag'), expected_bag)
    captured = audit['observation_failure_diagnostics']['source']['captured_audit']
    search = audit['observation_failure_diagnostics']['joint_space_fk_search']['audit']
    ns = audit['snapshot_stamp_ns']
    stamp = rospy.Time(ns//10**9, ns%10**9)
    topics = ['/tf', '/tf_static', '/supervisor/camera/color/image_raw',
              '/supervisor/camera/depth/image_raw', '/perception/object_mask',
              '/perception/object', '/perception/unknown/detector_status',
              '/grasp_record/camera_runtime_metadata', '/joint_states']
    found, static, dynamic, metadata, qs = {}, [], [], [], []
    with rosbag.Bag(str(RECORD/'keyframes.bag'), 'r') as bag:
        for topic, msg, logtime in bag.read_messages(topics=topics,
                start_time=stamp-rospy.Duration(4), end_time=stamp+rospy.Duration(4)):
            if topic == '/tf': dynamic.extend(msg.transforms)
            elif topic == '/tf_static': static.extend(msg.transforms)
            elif topic.endswith('runtime_metadata'): metadata.append(json.loads(msg.data))
            elif topic.endswith('detector_status'):
                d = json.loads(msg.data)
                if d.get('source_stamp_ns') == ns and d.get('state') == 'ready': found[topic] = d
            elif topic == '/joint_states':
                if abs(msg.header.stamp.to_nsec()-ns) < 1_000_000_000:
                    q = dict(zip(msg.name, msg.position)); qs.append([q[f'Joint{i}'] for i in range(1,7)])
            elif msg.header.stamp.to_nsec() == ns: found[topic] = msg
        if not static:
            static = [x for _, m, _ in bag.read_messages(topics=['/tf_static']) for x in m.transforms]
    if set(found) != set(topics[2:7]): raise ValueError('missing exact input: '+str(set(topics[2:7])-set(found)))
    if not metadata: raise ValueError('missing recorded camera runtime metadata')
    check('stationary_q_matches_search', bool(qs and np.allclose(qs, search['current_joint_positions'], rtol=0, atol=1e-12)), True)
    buf = tf2_py.BufferCore(rospy.Duration(30))
    for t in static: buf.set_transform_static(t, 'sealed-file-reconstruction')
    for t in sorted(dynamic, key=lambda t:t.header.stamp.to_nsec()): buf.set_transform(t, 'sealed-file-reconstruction')
    def matrix(a, b, normalize=False):
        t = buf.lookup_transform_core(a,b,stamp).transform
        q = np.array([getattr(t.rotation,k) for k in 'xyzw'])
        if normalize:
            q = q / np.linalg.norm(q)
            if q[3] < 0: q = -q
        v = quaternion_matrix([float(x) for x in q]); v[:3,3] = [getattr(t.translation,k) for k in 'xyz']
        return v
    mount = matrix('tool0','camera_link', normalize=True)
    camera_tf = matrix('base_link','camera_link')
    axis = np.eye(4); axis[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]
    optical = camera_tf.dot(axis)
    rgb, depth, mask = [image_array(found[t]) for t in topics[2:5]]
    geo = audit['replay_geometry']
    geometry = NS(ok=True, center_base=np.array(geo['obb_center_base_m']),
                  axes_base=np.array(geo['R_base_obb']), size_xyz_m=np.array(geo['obb_size_xyz_m']),
                  support_normal_base=np.array(geo['support_normal_base']), support_offset_m=geo['support_offset_m'])
    target = TargetTrackIdentity(captured['target_epoch'],captured['target_track_id'])
    sample = NS(stamp_ns=ns, target_identity=target, target_epoch=target.epoch,
        frame_id=found[topics[2]].header.frame_id, object_msg=found[topics[5]],
        color_bgr=rgb, depth_raw=depth, object_mask=mask)
    snap = NS(stamp_ns=ns, stamp_sec=stamp.to_sec(),
        sample_stamp_ns=tuple(audit['pipeline_funnel']['snapshot_evidence']['source_stamp_ns']),
        target_identity=target, target_epoch=target.epoch, frame_id=sample.frame_id, color_bgr=rgb)
    ticket = NS(payload=(snap,), snapshot_stamp_sec=snap.stamp_sec,
        request_id=audit['request_id'], generation=captured['generation'], target_epoch=target.epoch)
    prepared = NS(snapshot=snap, ticket=ticket, geometry=geometry, pose_estimator=NS(_T_base_optical=optical))
    camera = metadata[0]['parameters']
    for meta in metadata:
        check('camera_scalar_parameters', {k:meta['parameters'][k] for k in captured['camera_parameters']}, captured['camera_parameters'])
    source = measured_view_source(sample, prepared, NS(**captured['camera_parameters']), mount)
    arrival = capture_arrival_projection(found[topics[6]], audit['grasp_mode_selection'], ns, camera)
    for k,v in source['audit'].items(): check('source.'+k, v, captured.get(k))
    for k,v in arrival['audit'].items(): check('arrival.'+k, v, captured['arrival_projection'].get(k))
    source['audit']['arrival_projection'] = arrival['audit']
    source['audit']['view_limits'] = captured['view_limits']
    source['arrival_projection'] = {'audit':arrival['audit']}
    source['view_limits'] = captured['view_limits']
    source['geometry'] = geo
    array_keys = ['points_base','corners_base','base_from_tool','tool_from_camera','center_base']
    arrays = {k:np.asarray(source.pop(k)) for k in array_keys}
    arrays.update({k:arrival[k] for k in ('prism_base','rgb_valid','invalid_integral')})
    arrays.update(rgb_bgr=rgb, depth_raw=depth, object_mask=mask, base_from_camera=camera_tf,
                  base_from_optical=optical, archived_object_points_base=np.array(geo['object_points_base_m']))
    controls = json.loads(CONTROL.read_text())
    endpoint = observation_goal_error_bounds(controls['/alicia_controller']['constraints'], [f'Joint{i}' for i in range(1,7)])
    config_path = W/'src/alicia_flexible_grasp_supervisor/config/grasp_params.yaml'
    config = yaml.safe_load(config_path.read_text())
    gripper = config['grasp_6d']['remote']['gripper_geometry']
    check('model_sha256',sha(MODEL),search['model_sha256'])
    handeye_path = Path(controls['/handeye']['calibration_file'])
    provenance_paths = [ap, RECORD/'manifest.json', CONTROL, MODEL, handeye_path, config_path, Path(__file__).resolve()]
    for mod in ('silhouette_observation_view_source.py','observation_arrival_projection.py','silhouette_observation_order.py'):
        provenance_paths.append(W/'src/alicia_grasp_modes/src/alicia_grasp_modes'/mod)
    inputs = dict(record=str(RECORD), request_id=730, snapshot_stamp_ns=ns, source=source,
        model_path=str(MODEL), model_sha256=search['model_sha256'], gripper=gripper,
        gripper_configuration_basis='current frozen configuration file, not independently read from a live ROS node',
        endpoint_bounds_basis='same control epoch archived unchanged_control_parameters.json; original helper',
        raw_inputs='exact same-stamp sealed RGB-D, mask, object, ready receipt, TF',
        object_point_scope='request730 frozen collision geometry union; not identical to request716 gap fused surface',
        solver_args=dict(current_joint_positions=search['current_joint_positions'],
            opening_width_m=min(gripper['max_inner_gap_m'],config['gripper']['open_position_m']),
            gaps=audit['observe_return']['measured_missing_sides'],
            depth_uncertainty_m=search['endpoint_acceptance_uncertainty_m'],
            side_depth_uncertainty_m=search['optical_side_uncertainty_m'],
            joint_error_bounds_rad=search['joint_error_bounds_rad'], endpoint_error_bounds_rad=endpoint,
            predicted_gain_target_m=search['predicted_gain_target_m'], max_seconds=search['max_seconds'],
            max_directions=search['max_qualified_directions'], proposal_image_reserve_px=search['proposal_image_reserve_px']),
        arrays_sha256={k:hashlib.sha256(np.ascontiguousarray(v).tobytes()).hexdigest() for k,v in arrays.items()},
        source_files_sha256={str(p):sha(p) for p in provenance_paths})
    np.savez_compressed(OUT/'inputs.npz', **arrays)
    save('inputs.json', inputs)
    save('detector_status.json', found[topics[6]])
    save('camera_runtime_metadata.json',metadata)
    save('original_source_audit.json',captured)
    if not cv2.imwrite(str(OUT/'rgb_original.png'), rgb): raise RuntimeError('RGB PNG write failed')
    if not cv2.imwrite(str(OUT/'depth_raw_uint16.png'), depth): raise RuntimeError('depth PNG write failed')
    # Clearly labeled fixed physical-range diagnostic visualization; source
    # depth bits remain separately preserved above and in inputs.npz.
    z=depth.astype(float)*camera['depth_scale']
    display=np.round(np.clip((z-.07)/(.5-.07),0,1)*255).astype(np.uint8)
    display=cv2.applyColorMap(255-display,cv2.COLORMAP_TURBO); display[depth==0]=0
    if not cv2.imwrite(str(OUT/'depth_visual_0p07_to_0p50m.png'),display): raise RuntimeError('depth display failed')
    check('saved_rgb_pixel_roundtrip',bool(np.array_equal(cv2.imread(str(OUT/'rgb_original.png')),rgb)),True)
    check('saved_depth_pixel_roundtrip',bool(np.array_equal(cv2.imread(str(OUT/'depth_raw_uint16.png'),cv2.IMREAD_UNCHANGED),depth)),True)
    check('rospy_not_initialized',rospy.core.is_initialized(),False)
    report['all_checks_passed']=all(r['passed'] for r in report['checks'])
    report['files_sha256']={p.name:sha(p) for p in OUT.iterdir() if p.is_file()}
    report['limitations']=['No optimization, MoveIt, live ROS, physics, device commands or qualification executed.',
        'The archived measured gaps remain request716-bound; request730 source is separately reconstructed.',
        'Current gripper file is captured as configuration provenance; historical runtime equality still needs its receipt.']
except Exception as exc:
    report['failure']=type(exc).__name__+': '+str(exc)
    report['all_checks_passed']=False
    raise
finally:
    save('reconstruction_report.json',report)
    print(json.dumps({'output':str(OUT),'all_checks_passed':report.get('all_checks_passed'),
        'failure':report.get('failure'),'mismatch_names':[r['name'] for r in report['checks'] if not r['passed']]}))
