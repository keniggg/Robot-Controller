"""Reproject the same archived optical planes under paired model controls."""
from bisect import bisect_left
import hashlib
import json
from pathlib import Path
import socket
import sys

import numpy as np
import rosbag
import rospy
import tf2_py
import yaml
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk


def offline(*_args, **_kwargs):
    raise AssertionError('offline comparison cannot connect')


socket.socket.connect = offline
socket.socket.connect_ex = offline
record, prior, output = (Path(p) for p in sys.argv[1:])
work = Path.cwd()
maintenance = record.parent.parent/'maintenance'
switch = maintenance/'handeye_pair_deployment_20261124_a01'
model_dir = work/'.runtime/candidate_models/current_assembly_20261124_a01'
receipt = json.loads((switch/'DEPLOYMENT_COMPLETED.json').read_text())
old = json.loads((switch/'parameters.before.json').read_text())
urdf = {'new': (model_dir/'current_assembly_effective78.urdf').read_text(),
        'old': old['/robot_description']}
cfg_file = model_dir/'current_assembly_effective78_eye_on_hand.yaml'
sha = lambda data: hashlib.sha256(data).hexdigest()
assert sha(urdf['new'].encode()) == receipt['model_sha256']
assert sha(cfg_file.read_bytes()) == receipt['handeye_sha256']
new_eye = yaml.safe_load((model_dir/'handeye_config.yaml').read_text())['handeye']
tool_camera_cfg = {'new': new_eye, 'old': old['/handeye']}


def pose(translation, xyzw):
    a = quaternion_matrix(xyzw)
    a[:3, 3] = translation
    return a


tool_camera = {key: pose(cfg['translation_xyz'], cfg['rotation_xyzw'])
               for key, cfg in tool_camera_cfg.items()}
optical = np.eye(4)
optical[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
names = tuple(f'Joint{i}' for i in range(1, 7))
models = {key: SerialUrdfFk(xml, names) for key, xml in urdf.items()}
frozen = json.loads(prior.read_text())
selected = [row for row in frozen['rows']
            if row['outer_radius_m'] == .080 and row['azimuth_rad'][0] == 0.
            and row['azimuth_rad'][1] == 2*np.pi]
assert len(selected) == 35
audit = json.loads(next(record.glob('keyframes_audits/c89a121*.json')).read_text())
source = audit['lineage'][0]['observation_source_audit']['arrival_projection']
anchor = np.asarray(json.loads(source['reference_binding'])['anchor_position_base'])
joint_rows = {'/joint_states': {}, '/alicia_d/accepted_joint_states': {}}
buf = tf2_py.BufferCore(rospy.Duration(160))
with rosbag.Bag(str(record/'keyframes.bag')) as bag:
    for topic, message, _ in bag.read_messages(topics=['/tf_static', '/tf', *joint_rows]):
        if topic in joint_rows:
            by_name = dict(zip(message.name, message.position))
            if all(n in by_name for n in names):
                joint_rows[topic][message.header.stamp.to_nsec()] = np.array([by_name[n] for n in names])
        else:
            for tf in message.transforms:
                write = buf.set_transform_static if topic.endswith('_static') else buf.set_transform
                write(tf, 'archived tf')
stamps = {topic: sorted(qs) for topic, qs in joint_rows.items()}


def archived_tf(ns):
    t = rospy.Time(ns//10**9, ns%10**9)
    v = buf.lookup_transform_core('base_link', 'camera_link', t).transform
    return pose([getattr(v.translation, k) for k in 'xyz'],
                [getattr(v.rotation, k) for k in 'xyzw']) @ optical


def join_joints(topic, ns):
    t = stamps[topic]
    i = bisect_left(t, ns)
    if t[i] == ns:
        return joint_rows[topic][ns], 0
    a, b = t[i-1], t[i]
    q0, q1 = joint_rows[topic][a], joint_rows[topic][b]
    return q0 + (q1-q0)*(ns-a)/(b-a), b-a


def z_at(coeffs):
    return (-coeffs[3] - coeffs[:2] @ anchor[:2])/coeffs[2]


def angle(a, b):
    return np.degrees(np.arccos(np.clip(a[:3]@b[:3], -1., 1.)))


combinations = [(r, h) for r in urdf for h in tool_camera]
rows = []
for row in selected:
    ns = row['stamp_ns']
    q, dt = join_joints('/joint_states', ns)
    measured, measured_dt = join_joints('/alicia_d/accepted_joint_states', ns)
    assert dt <= 200_000_000 and measured_dt <= 300_000_000
    A = archived_tf(ns)
    reconstructed = models['new'](q) @ tool_camera['new'] @ optical
    tf_delta = float(np.max(np.abs(A-reconstructed)))
    # Freeze the fitted optical points and pose interpolation, so that only
    # the substituted model components can change the results below.
    assert tf_delta < 1e-6, (ns, tf_delta)
    base_plane = np.asarray(row['fitted_plane'])
    camera_plane = A.T @ base_plane
    alternatives = {}
    for robot, eye in combinations:
        B = models[robot](q) @ tool_camera[eye] @ optical
        transformed = np.linalg.solve(B.T, camera_plane)
        alternatives[robot+'URDF_'+eye+'Eye'] = transformed.tolist()
    rows.append(dict(view=row['view'], stamp_ns=ns, joints_rad=q.tolist(),
        max_encoder_difference_rad=float(np.max(np.abs(q-measured))),
        encoder_bracket_ns=measured_dt, model_tf_element_error=tf_delta,
        camera_plane=camera_plane.tolist(), reprojected=alternatives))
assert all(r['max_encoder_difference_rad'] < .002 for r in rows)
count = lambda a: [float(x) for x in np.percentile(a, [0, 50, 100])]
summary = {}
for label in rows[0]['reprojected']:
    first = np.asarray([r['reprojected'][label] for r in rows if r['view']=='initial'])
    second = np.asarray([r['reprojected'][label] for r in rows if r['view']=='reached'])
    summary[label] = dict(angle_deg=count([angle(a,b) for a in first for b in second]),
        centre_height_change_mm=count([1000*(z_at(b)-z_at(a)) for a in first for b in second]))
result = dict(record=str(record), camera_plane_replay_sha256=sha(prior.read_bytes()),
    model_sha256={key:sha(xml.encode()) for key,xml in urdf.items()},
    tool_camera_config=tool_camera_cfg, metadata='35 frozen optical fits, compare all 10x25 pairs',
    anchor_base_m=anchor.tolist(), comparisons=summary, rows=rows)
with output.open('x') as f:
    json.dump(result,f,ensure_ascii=False,indent=2)
print(json.dumps(summary,indent=2))
