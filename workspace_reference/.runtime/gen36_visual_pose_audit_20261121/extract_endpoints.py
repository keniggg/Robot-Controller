"""Read two closed ROS bags; never connect to ROS or a device."""
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import rosbag

ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = ROOT / 'maintenance'
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def rawsha(a):
    return hashlib.sha256(a.tobytes()).hexdigest()

out = Path(sys.argv[1])
assert out.is_dir()
a_path = M/'gen36_a04_offline_model_comparison_20261121/rgb_motion.json'
b_path = M/'gen36_bare_table_auto_f04c6038_20261122/identity.json'
g_path = M/'gen36_bare_table_auto_f04c6038_20261122/geometry.json'
a, b, g = [json.loads(p.read_bytes()) for p in (a_path, b_path, g_path)]
f = b['rgb_flow']
cases = {
    'black_mat': dict(bag=str(ROOT/'grasp_records/20261121T093626.920061Z_67170f3b08d94c0aaef86c54e89baf5a/keyframes.bag'),
        stamps=[a['start_ns'], a['end_ns']], uv0=a['source_xy_px'], uv1=a['target_xy_px'],
        inside=a['inside_initial_target'], cycle_px=a['roundtrip_displacement_px'],
        q=[a['endpoint_joint_feedback'][str(t)]['q_rad'] for t in [a['start_ns'], a['end_ns']]],
        expected_rgb=[a['source_bgr_sha256'][str(t)] for t in [a['start_ns'], a['end_ns']]],
        source=str(a_path), source_sha256=sha(a_path)),
    'bare_table': dict(bag=str(Path(g['record'])/'keyframes.bag'),
        stamps=[f['initial_t'], f['end_t']], uv0=f['start_pixel'], uv1=f['end_pixel'],
        inside=f['in_initial_mask'], cycle_px=f['cycle_error_px'],
        q=[g['anchor_feedback_rad'], g['actual_stationary']['accepted_positions_rad']],
        expected_rgb=[None, g['rows'][0]['rgb_sha256']],
        source=str(b_path), source_sha256=sha(b_path))}
for label, d in cases.items():
    frames, meta = {}, []
    with rosbag.Bag(d['bag'], 'r') as bag:
        topics = ['/experiment/observation_rgbd/color', '/experiment/observation_rgbd/depth',
                  '/supervisor/camera/color/image_raw', '/supervisor/camera/depth/image_raw',
                  '/grasp_record/camera_runtime_metadata']
        for topic, msg, received in bag.read_messages(topics=topics):
            if topic.endswith('metadata'):
                row = json.loads(msg.data)
                if row.get('status') == 'available':
                    meta.append(row['parameters'])
                continue
            t = msg.header.stamp.to_nsec()
            if t not in d['stamps']:
                continue
            index = d['stamps'].index(t)
            assert msg.header.frame_id == 'camera_link'
            raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            is_rgb = '/color' in topic
            if is_rgb:
                assert msg.encoding == 'bgr8'
                pixels = raw[:, :3*msg.width].reshape(msg.height, msg.width, 3)
            else:
                assert msg.encoding == '16UC1' and not msg.is_bigendian
                pixels = raw[:, :2*msg.width].copy().view(np.uint16)
            key = ('rgb' if is_rgb else 'depth') + str(index)
            if key in frames:
                np.testing.assert_array_equal(frames[key], pixels)
            frames[key] = pixels.copy()
    assert set(frames) == {'rgb0', 'rgb1', 'depth0', 'depth1'}
    assert meta
    fields = ('fx', 'fy', 'cx', 'cy', 'depth_scale')
    assert all([m[k] for k in fields] == [meta[0][k] for k in fields] for m in meta)
    d['intrinsics'] = [meta[0][k] for k in fields[:4]]
    d['depth_scale'] = meta[0]['depth_scale']
    d['camera_runtime_metadata'] = meta[0]
    d['pixel_hashes'] = {k: rawsha(v) for k, v in frames.items()}
    for index, expected in enumerate(d.pop('expected_rgb')):
        assert expected is None or d['pixel_hashes']['rgb'+str(index)] == expected
    d['bag_sha256'] = sha(Path(d['bag']))
    if label == 'bare_table':
        assert d['bag_sha256'] == g['bag_sha256']
    with (out/(label+'.npz')).open('xb') as h:
        np.savez_compressed(h, **frames)
    for i in range(2):
        assert cv2.imwrite(str(out/(label+'_rgb'+str(i)+'.png')), frames['rgb'+str(i)])
    with (out/(label+'.json')).open('x') as h:
        json.dump(d, h, indent=2, allow_nan=False)
    print(label, d['stamps'], d['intrinsics'], len(d['uv0']), flush=True)
