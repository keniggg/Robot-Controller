"""Fit fixed-board observations strictly offline inside the observed RGB domain."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import rosbag

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
TRACKER = ROOT / '.runtime/gen36_visual_pose_audit_20261121/charuco_tracker_pixel_center_candidate.py'
SDK_DIR = ROOT / '.worktrees/protocol-v3-upgrade/.runtime/realsense-2.56.5'
sys.path.insert(0, str(SDK_DIR))

import analyze as compare

spec = importlib.util.spec_from_file_location('tracker_offline', TRACKER)
tracker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tracker)

EPOCH = '/alicia_d/control_reference_epoch'
JOINT_NAMES = [f'Joint{i}' for i in range(1, 7)]


def observed_rectangle(mask):
    """Largest all-observed axis-aligned rectangle, independent of detections."""
    heights = np.zeros(mask.shape[1], dtype=int)
    best_area, best = 0, None
    for y, row in enumerate(mask):
        heights = np.where(row, heights + 1, 0)
        stack = []
        for x, height in enumerate([*heights, 0]):
            start = x
            while stack and height < stack[-1][1]:
                start, old_height = stack.pop()
                area = (x - start) * old_height
                if area > best_area:
                    best_area = area
                    best = (start, y - old_height + 1, x, y + 1)
            if not stack or height > stack[-1][1]:
                stack.append((start, height))
    if best is None:
        raise ValueError('camera has no observed rectangle')
    return tuple(map(int, best))


def decode(message, dtype, channels):
    data = np.frombuffer(message.data, dtype=dtype).reshape(message.height, -1)
    data = data[:, :message.width * channels]
    if channels > 1:
        return data.reshape(message.height, message.width, channels)
    return data


def get_still_joints(messages, ns, expected):
    near = [(m.header.stamp.to_nsec(), np.array(
        [m.position[m.name.index(n)] for n in JOINT_NAMES]))
        for m in messages if m.header.frame_id == 'sdk_measured'
        and abs(m.header.stamp.to_nsec() - ns) <= 550_000_000]
    near.sort(key=lambda item: item[0])
    times = [t for t, _ in near]
    if (len(near) < 7 or times[0] > ns - 250_000_000 or times[-1] < ns + 250_000_000
            or max(np.diff(times)) > 250_000_000):
        return None
    q = np.array([angles for _, angles in near])
    if np.max(np.ptp(q, axis=0)) > np.radians(.15):
        return None
    t, angles = min(near, key=lambda row: abs(row[0] - ns))
    if abs(t - ns) > 150_000_000 or not np.array_equal(angles, expected):
        return None
    return t, angles


def read_captures(paths):
    rgb, depth, quality, joints, epochs = {}, {}, {}, [], set()
    for path in paths:
        with rosbag.Bag(str(path)) as bag:
            for topic, m, _ in bag.read_messages(topics=[
                    compare.RGB, compare.DEP, compare.QUAL, compare.JOINT, EPOCH]):
                if topic == compare.RGB:
                    rgb[m.header.stamp.to_nsec()] = m
                elif topic == compare.DEP:
                    depth[m.header.stamp.to_nsec()] = m
                elif topic == compare.QUAL:
                    q = json.loads(m.data)
                    quality[int(q['source_stamp_ns'])] = q
                elif topic == compare.JOINT:
                    joints.append(m)
                else:
                    epochs.add(m.stamp.to_nsec())
    unique = {m.header.stamp.to_nsec(): m for m in joints}
    return rgb, depth, quality, list(unique.values()), epochs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('station1', type=Path)
    parser.add_argument('station2', type=Path)
    parser.add_argument('extra_bag', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    assert not args.output.exists()
    identity, fk, eye = compare.models()
    station1, signature, evidence1 = compare.station(args.station1, identity, fk, eye)
    obs_path = args.station2 / 'board_observations.json'
    obs = compare.load(obs_path)
    reference = np.array(obs['last_joint_positions_rad'])
    rgb, dep, quality, joints, epochs = read_captures([args.station2/'evidence.bag', args.extra_bag])
    assert epochs == {obs['epoch_ns']}
    candidates = sorted(rgb.keys() & dep.keys() & quality.keys())
    assert candidates
    original_stamp = min(candidates)
    original = quality[original_stamp]
    model = tracker.RuntimeColorModel(original['camera_model'])
    assert model.fingerprint == original['camera_model_fingerprint'] == signature[2]
    assert obs['model_sha256'] == identity['model_sha256']
    profile = obs['camera_runtime_profile']
    assert int(profile['geometry_activation_stamp_ns']) == signature[1]
    assert profile['device']['serial_number'] == signature[0]
    assert profile['alignment'] == {'enabled': True, 'target_stream': 'color'}
    k = profile['geometry_intrinsics']
    assert k == model.evidence['color_intrinsics'] and k['model'] == 'none' and not any(k['coeffs'])
    K = np.array([[k['fx'], 0, k['cx']], [0, k['fy'], k['cy']], [0., 0., 1.]])
    valid = model.rgb_valid
    rectangle = observed_rectangle(valid)
    x0, y0, x1, y1 = rectangle
    assert valid[y0:y1, x0:x1].all()
    cv2.setNumThreads(1)
    d = tracker.CharucoTracker.__new__(tracker.CharucoTracker)
    d.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    d.board = cv2.aruco.CharucoBoard((12, 9), .015, .01125, d.dictionary)
    d.board.setLegacyPattern(True)
    d.detection_roi_padding_px = 45.
    samples, rejected = [], []
    for ns in candidates:
        q, rgb_msg, depth_msg = quality[ns], rgb[ns], dep[ns]
        state = get_still_joints(joints, ns, reference)
        if state is None:
            rejected.append([ns, 'stationary SDK bracket not established'])
            continue
        assert q['camera_model_fingerprint'] == model.fingerprint
        assert q['camera_frame'] == rgb_msg.header.frame_id == depth_msg.header.frame_id == 'camera_link'
        assert (q['board_size'], q['dictionary_id'], q['square_length_m'], q['marker_length_m']) == (
            [12, 9], 'DICT_5X5_100', .015, .01125)
        assert (rgb_msg.height, rgb_msg.width) == (depth_msg.height, depth_msg.width) == valid.shape
        assert depth_msg.encoding == '16UC1' and not depth_msg.is_bigendian
        rgb_image = decode(rgb_msg, np.uint8, 3)
        if rgb_msg.encoding == 'rgb8':
            rgb_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        else:
            assert rgb_msg.encoding == 'bgr8'
        d.detection_roi, d.detection_scale = rectangle, 3.
        corners, ids = d.detect_charuco_board(rgb_image)
        if ids is None or len(ids) < 35:
            rejected.append([ns, 'too few corners in fully observed crop'])
            continue
        marker_points = np.concatenate([
            np.asarray(points).reshape(-1, 2) for points in [*d.last_marker_corners, corners]
        ])
        edges = [marker_points[:, 0].min() - x0, marker_points[:, 1].min() - y0,
                 x1 - 1 - marker_points[:, 0].max(), y1 - 1 - marker_points[:, 1].max()]
        if min(edges) < 20.:
            rejected.append([ns, 'corners not at least 20px inside observed crop'])
            continue
        model.validate_rgb_points(marker_points)
        points, pixels = d._board_points(corners, ids)
        rvec, tvec, rms = model.solve(points, pixels)
        if rms > 1.5:
            rejected.append([ns, 'reprojection RMS exceeds 1.5 px'])
            continue
        center_pose = np.eye(4)
        center_pose[:3, :3] = cv2.Rodrigues(rvec)[0]
        center_pose[:3, 3] = tvec.ravel()
        C = compare.OPT @ center_pose
        depth = decode(depth_msg, '<u2', 1)
        pl = compare.depth_plane(depth, float(profile['depth_scale_m_per_unit']), K, C, (.18, .135))
        original_roi = q['detection_roi']
        ax0, ay0, ax1, ay1 = original_roi
        samples.append(dict(stamp_ns=ns, feedback_stamp_ns=state[0], q_rad=state[1].tolist(),
            source_sha256=dict(rgb=hashlib.sha256(rgb_msg.data).hexdigest(),
                               depth=hashlib.sha256(depth_msg.data).hexdigest()),
            online_error=q['camera_model_error'], online_corners=q['charuco_count'],
            online_roi=original_roi, online_roi_unobserved_pixels=int((~valid[ay0:ay1, ax0:ax1]).sum()),
            offline_corners=len(ids), offline_edge_px=float(min(edges)), offline_rms_px=float(rms),
            B=fk(state[1])@eye, C=C, plane=pl))
    assert samples, rejected
    chosen = [samples[i] for i in np.linspace(0, len(samples)-1, min(8, len(samples))).astype(int)]
    metrics = [compare.pair(a, b) for a in station1 for b in chosen]
    result = dict(
        interpretation='Offline fully observed crop. Official station2 pose gate remained rejected.',
        artifacts=dict(station1=evidence1, station2_observations=str(obs_path),
            station2_bag=str(args.station2/'evidence.bag'), station2_extra_bag=str(args.extra_bag),
            tracker_path=str(TRACKER), tracker_sha256=compare.sha(TRACKER),
            sdk_path=model.backend_sdk_module, sdk_sha256=compare.sha(Path(model.backend_sdk_module))),
        camera_signature=signature, model_identity=identity, cv2_version=cv2.__version__,
        verified_original_failure=dict(stamp_ns=original_stamp, error=original['camera_model_error'],
                                      pose_ok=original['pose_ok'], corners=original['charuco_count']),
        measured_joint_change_deg=np.degrees(reference - np.array(station1[-1]['q_rad'])).tolist(),
        observed_crop=rectangle, source_candidate_count=len(candidates), diagnostics_count=len(samples),
        rejected=rejected, chosen=chosen, metrics=metrics,
        summary={key:compare.stats([m[key] for m in metrics]) for key in metrics[0]})
    with args.output.open('x') as stream:
        json.dump(result, stream, default=lambda a: a.tolist(), allow_nan=False, indent=2)
    print(json.dumps({k: result[k] for k in (
        'observed_crop','source_candidate_count','diagnostics_count','measured_joint_change_deg',
        'verified_original_failure','summary')}, indent=2))


if __name__ == '__main__':
    main()
