"""Keep an append-only audit of existing manual easy_handeye samples."""
from collections import deque
import hashlib
import json
from pathlib import Path
import sys
import threading
import time

import rospy
from easy_handeye_msgs.srv import TakeSample
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

NAMESPACE = '/d405_cc200_recalib_20260809_eye_on_hand'
BASE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
JOINTS = tuple(f'Joint{i}' for i in range(1, 7))
QUALITY_FIELDS = (
    'source_stamp_ns', 'pose_ok', 'charuco_count', 'marker_count',
    'edge_clearance_px', 'reprojection_rms_px', 'camera_frame',
    'board_frame', 'camera_model_fingerprint', 'camera_model_error',
    'camera_model_change_latched', 'board_size', 'dictionary_id',
    'square_length_m', 'marker_length_m',
)


def transform(value):
    t, q = value.translation, value.rotation
    return {'xyz_m': [t.x, t.y, t.z], 'xyzw': [q.x, q.y, q.z, q.w]}


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def save(path, record):
    with path.open('x') as stream:
        json.dump(record, stream, indent=2, allow_nan=False)
        stream.write('\n')


def main():
    out = Path(sys.argv[1]).resolve()
    if out.parent != BASE or not out.is_dir():
        raise ValueError('expected existing calibration directory on SSD')
    rospy.init_node('handeye_manual_sample_archive', anonymous=True, disable_rosout=True)
    handeye = rospy.get_param('/handeye')
    profile = rospy.get_param('/camera/runtime_profile')
    model = rospy.get_param('/robot_description')
    calibration = Path(handeye['calibration_file']).resolve().read_bytes()
    baseline = {
        'namespace': NAMESPACE,
        'tf_frames': {key: rospy.get_param(f'{NAMESPACE}/{key}') for key in (
            'robot_base_frame', 'robot_effector_frame', 'tracking_base_frame',
            'tracking_marker_frame', 'freehand_robot_movement', 'eye_on_hand')},
        'robot_description_sha256': sha(model.encode()),
        'handeye_file_path': handeye['calibration_file'],
        'handeye_file_sha256': sha(calibration),
        'tool_from_camera_xyz_m': handeye['translation_xyz'],
        'tool_from_camera_xyzw': handeye['rotation_xyzw'],
        'camera_serial': profile['device']['serial_number'],
        'camera_geometry_activation_stamp_ns': profile['geometry_activation_stamp_ns'],
        'camera_intrinsics': profile['geometry_intrinsics'],
        'evaluation': 'Select and freeze different-pose holdouts before fitting; keep repeated visits to a pose together.',
        'observation_only': True,
    }
    save(out/'audit_baseline.json', baseline)
    lock = threading.Lock()
    rings = {key: deque(maxlen=500) for key in ('quality', 'sdk_measured', 'board_tf')}

    def append(key, value):
        with lock:
            rings[key].append((time.time_ns(), value))

    def quality(msg):
        try:
            payload = json.loads(msg.data)
            append('quality', {key: payload.get(key) for key in QUALITY_FIELDS})
        except (TypeError, ValueError):
            pass

    def feedback(msg):
        if msg.header.frame_id == 'sdk_measured' and all(n in msg.name for n in JOINTS):
            append('sdk_measured', dict(stamp_ns=msg.header.stamp.to_nsec(),
                q_rad=[msg.position[msg.name.index(n)] for n in JOINTS]))

    def tf(msg):
        for item in msg.transforms:
            if item.header.frame_id == 'camera_link' and item.child_frame_id == 'charuco_board':
                append('board_tf', dict(stamp_ns=item.header.stamp.to_nsec(), **transform(item.transform)))

    subs = [
        rospy.Subscriber('/charuco/quality', String, quality, queue_size=12),
        rospy.Subscriber('/alicia_d/accepted_joint_states', JointState, feedback, queue_size=12),
        rospy.Subscriber('/tf', TFMessage, tf, queue_size=30),
    ]
    service = NAMESPACE + '/get_sample_list'
    rospy.wait_for_service(service, timeout=8)
    read = rospy.ServiceProxy(service, TakeSample)
    old = None
    revision = 0
    while not rospy.is_shutdown():
        try:
            listing = read().samples
            heard_ns = time.time_ns()
            if len(listing.hand_world_samples) != len(listing.camera_marker_samples):
                raise ValueError('sampler returned mismatched pairs')
            rows = [dict(index=i, T_base_tool=transform(robot), T_camera_board=transform(board))
                    for i, (robot, board) in enumerate(zip(
                        listing.hand_world_samples, listing.camera_marker_samples), 1)]
            if rows != old:
                time.sleep(.5)
                with lock:
                    recent = {key: [dict(receive_wall_ns=ns, **value) for ns, value in ring
                                    if ns >= heard_ns-5_000_000_000] for key, ring in rings.items()}
                save(out/f'samples_{revision:04d}.json', dict(
                    poll_completed_wall_ns=heard_ns, samples=rows, nearby_telemetry=recent))
                print(f'revision {revision}: {len(rows)} paired samples', flush=True)
                old = rows
                revision += 1
        except (rospy.ServiceException, ValueError) as exc:
            print(f'readback failed: {exc}', flush=True)
        time.sleep(.65)
    for sub in subs:
        sub.unregister()


if __name__ == '__main__':
    main()
