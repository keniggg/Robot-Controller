from concurrent.futures import ThreadPoolExecutor
import datetime
import base64
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rosbag
import rosgraph
import rospy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import tf2_ros
from tf.transformations import quaternion_matrix

work = Path.cwd()
sys.path[:0] = [str(work/'tools'), str(work/'.runtime')]
from experiment_storage import select
import verify_active_remote_readiness_20261020 as remote
from alicia_flexible_grasp.robot.observation_view_gateway import _camera_configuration_contract

session = Path(sys.argv[1])
out = session / ('fixed_board_passive_' + datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
storage = select('ssd', path=out)
storage_identity = storage.validate(out)
out.mkdir()
rospy.init_node('gen36_fixed_board_readonly_station', anonymous=True, disable_signals=True)

def dump(path, data):
    (out/path).write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+'\n')

def fetch_health():
    track_node = {'master_uri':'http://localhost:11311', 'node_name':'/remote_grasp6d_node'}
    before = remote.observe(track_node)
    endpoint = remote.valid_url(before['parameters'][remote.URL])+'/health'
    result = remote.fetch(endpoint, before['proxy_environment'])
    encoded = result.pop('body_base64', None)
    summary = {
        'probe':result,
        'active_client':remote.public_observation(before),
        'same_node_and_startup_session':False,
        'health_protocol_matches':False,
    }
    after = remote.observe(track_node)
    previous = json.loads((session/'startup_observation.json').read_text())
    summary['same_node_and_startup_session'] = (
        before['node_identity']==after['node_identity']
        and before['parameters']==after['parameters']
        and before['node_identity']['pid']==previous['processes']['/remote_grasp6d_node']['pid']
        and before['parameters'][remote.URL]==previous['parameters'][remote.URL]
        and ('export GRASP6D_URL='+before['parameters'][remote.URL]) in (
            work/'.runtime/start_full_latest_gen36_20261016.sh').read_text().splitlines()
    )
    if encoded and result.get('body_complete') and result.get('http_status')==200:
        raw = base64.b64decode(encoded, validate=True)
        payload = remote.strict_json(raw)
        backend = payload.get('grasp_backend',payload)
        contract = work/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/remote_grasp6d_client.py'
        expected_fields = remote.client_contract({'path':str(contract),'sha256':hashlib.sha256(contract.read_bytes()).hexdigest()})
        summary['health_response_sha256'] = hashlib.sha256(raw).hexdigest()
        summary['advertised'] = {key:backend.get(key) for key in ('ok','backend','protocol_version','loaded','torch_cuda_available','candidate_fields')}
        try:
            summary['validated_protocol'] = remote.validate_health(payload, {
                '_client_contract':expected_fields,
                'parameters':before['parameters'],
                'allowed_backends':['graspnet_baseline'],
            })
            summary['health_protocol_matches'] = True
        except remote.NotReady as exc:
            summary['protocol_check'] = {'code':exc.code,'detail':str(exc)}
    return summary

topics = {
    'rgb':'/supervisor/camera/color/image_raw', 'depth':'/supervisor/camera/depth/image_raw',
    'quality':'/charuco/quality', 'joint':'/alicia_d/accepted_joint_states',
    'tf':'/tf', 'static':'/tf_static',
}
start_ns = rospy.Time.now().to_nsec()
mutex = threading.Lock()
samples = {name:{} for name in ('rgb','depth','quality','joint')}
tf_messages = []
board = {}
static = []
names = ['Joint'+str(i) for i in range(1,7)]
seen = {}

def update(msg, name):
    receipt = rospy.Time.now()
    with mutex:
        if name=='tf':
            tf_messages.append((receipt,msg))
            for tr in msg.transforms:
                if tr.header.frame_id=='camera_link' and tr.child_frame_id=='charuco_board':
                    board[tr.header.stamp.to_nsec()] = tr
            return
        if name=='static':
            static.append((receipt,msg))
            return
        value = json.loads(msg.data) if name=='quality' else None
        ns = value.get('source_stamp_ns') if value else msg.header.stamp.to_nsec()
        if ns is not None and ns >= start_ns:
            samples[name][ns] = (receipt,msg,value)
            seen[name] = msg._connection_header.get('callerid')

tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(15))
tf_listener = tf2_ros.TransformListener(tf_buffer)
with ThreadPoolExecutor(max_workers=1) as executor:
    pending = executor.submit(fetch_health)
    config = {name:rospy.get_param(name) for name in ('/camera','/handeye','/robot_description')}
    subscribers = [rospy.Subscriber(topics[name], cls, update, name, queue_size=20, buff_size=2**23)
                   for name, cls in [('rgb',Image),('depth',Image),('quality',String),('joint',JointState),('tf',TFMessage),('static',TFMessage)]]
    time.sleep(7.0)
    for sub in subscribers:
        sub.unregister()
    try:
        health = pending.result()
    except Exception as exc:
        health = {'error_type':type(exc).__name__,'error':str(exc)}
dump('wsl_health.json',health)
after_config = {key:rospy.get_param(key) for key in config}
camera = config['/camera']
after_camera = after_config['/camera']
changed = [key for key in ('/handeye','/robot_description') if after_config[key] != config[key]]
if _camera_configuration_contract(camera)!=_camera_configuration_contract(after_camera):
    changed.append('/camera')
dump('camera.json',camera)
dump('camera_end.json',after_camera)
dump('camera_configuration_contract.json',_camera_configuration_contract(camera))
dump('handeye.json',config['/handeye'])
(out/'robot_description.urdf').write_text(config['/robot_description'])
def matrix(tr):
    t = tr.translation
    q = tr.rotation
    result = quaternion_matrix([q.x,q.y,q.z,q.w])
    result[:3,3] = (t.x,t.y,t.z)
    return result

samples = {label:dict(values) for label,values in samples.items()}
joint_ns = sorted(samples['joint'])
def joints(stamp):
    msg = samples['joint'][stamp][1]
    by_name = dict(zip(msg.name,msg.position))
    return np.array([by_name[name] for name in names])
rows = []
matches = sorted(set(samples['rgb']) & set(samples['depth']) & set(samples['quality']) & board.keys())
quality_fingerprints = {samples['quality'][ns][2].get('camera_model_fingerprint') for ns in matches}
depth_activation = int(camera['runtime_profile']['geometry_activation_stamp_ns'])
counts = {}
for ns in matches:
    q = samples['quality'][ns][2]
    tr = board[ns]
    times = [t for t in joint_ns if ns-500_000_000<=t<=ns+500_000_000]
    failure = None
    if changed:
        failure = 'configuration_changed'
    elif len(quality_fingerprints)!=1 or ns<=depth_activation:
        failure = 'mixed_geometry_generation'
    elif (q.get('board_size')!=[12,9] or q.get('dictionary_id')!='DICT_5X5_100'
          or q.get('intrinsics_source')!='realsense_runtime' or q.get('square_length_m')!=.015
          or q.get('marker_length_m')!=.01125 or not q.get('camera_model_fingerprint')
          or q.get('camera_model_error') or q.get('camera_model_change_latched')):
        failure = 'board_or_camera_identity'
    elif (not q.get('pose_ok') or q.get('charuco_count',0)<35
          or not 0<=float(q['reprojection_rms_px'])<=1.5 or q['edge_clearance_px']<20):
        failure = 'image_quality'
    elif (len(times)<7 or times[-1]-times[0]<700_000_000
          or len([t for t in times if t<=ns])==0 or len([t for t in times if t>=ns])==0):
        failure = 'feedback_coverage'
    else:
        lo,hi = max(t for t in times if t<=ns), min(t for t in times if t>=ns)
        angles = np.array([joints(t) for t in times])
        spans = np.ptp(angles,axis=0)
        if hi-lo>200_000_000 or np.max(spans)>math.radians(.15):
            failure = 'feedback_motion_or_gap'
    if failure:
        counts[failure] = counts.get(failure,0)+1
        continue
    try:
        t_base_camera = tf_buffer.lookup_transform('base_link','camera_link',rospy.Time(*divmod(ns,10**9))).transform
    except tf2_ros.TransformException:
        counts['base_camera_tf_unavailable'] = counts.get('base_camera_tf_unavailable',0)+1
        continue
    t_cam_board = matrix(tr.transform)
    t_base_camera = matrix(t_base_camera)
    rows.append(dict(stamp_ns=ns, bracketing_joint_stamps=[lo,hi], q_rad=joints(min((lo,hi),key=lambda stamp:abs(stamp-ns))).tolist(),
                     q_window_span_deg=np.degrees(spans).tolist(), quality=q, T_camera_board=t_cam_board.tolist(),
                     T_base_camera=t_base_camera.tolist(), T_base_board=(t_base_camera@t_cam_board).tolist()))
selected = [rows[i] for i in np.linspace(0,len(rows)-1,min(24,len(rows)),dtype=int)] if rows else []
bag_path = out/'station.bag'
bag_rows = []
for kind in ('tf','static'):
    bag_rows.extend((time_stamp,topics[kind],msg) for time_stamp,msg in (tf_messages if kind=='tf' else static))
for receipt,msg,_ in samples['joint'].values():
    bag_rows.append((receipt,topics['joint'],msg))
for row in selected:
    for kind in ('rgb','depth','quality'):
        receipt,msg,_ = samples[kind][row['stamp_ns']]
        bag_rows.append((receipt,topics[kind],msg))
with rosbag.Bag(str(bag_path),'w',compression='lz4') as file:
    for receipt,topic,msg in sorted(bag_rows,key=lambda r:r[0].to_nsec()):
        file.write(topic,msg,receipt)
with rosbag.Bag(str(bag_path)) as file:
    bag_counts = {topic:data.message_count for topic,data in file.get_type_and_topic_info().topics.items()}
    if any(bag_counts.get(topics[kind],0)!=len(selected) for kind in ('rgb','depth','quality')):
        raise RuntimeError('Bag read-back counts differ')
example = selected[len(selected)//2] if selected else None
if example:
    rgb = CvBridge().imgmsg_to_cv2(samples['rgb'][example['stamp_ns']][1],'bgr8')
    if not cv2.imwrite(str(out/'representative_rgb.png'),rgb):
        raise RuntimeError('Could not save reference image')
if example is None and samples['rgb']:
    key=sorted(samples['rgb'])[len(samples['rgb'])//2]
    cv2.imwrite(str(out/'unqualified_rgb.png'),CvBridge().imgmsg_to_cv2(samples['rgb'][key][1],'bgr8'))
    dump('unqualified_rgb_stamp.json',dict(source_stamp_ns=key,qualified=False))
dump('station_frames.json',rows)
def extent(column):
    a=[row['quality'][column] for row in rows]
    return dict(min=min(a),median=statistics.median(a),max=max(a)) if a else None
if rows:
    positions = np.array([np.asarray(row['T_base_board'])[:3,3] for row in rows])
    scatter = np.linalg.norm(positions-np.median(positions,axis=0),axis=1)*1000
else:
    scatter = None
result = dict(storage=storage_identity, sample_counts={k:len(v) for k,v in samples.items()},
              same_stamp_rgbd=len(set(samples['rgb']) & set(samples['depth'])), exact_board_rgbd_tf=len(matches),
              accepted=len(rows), rejected=counts, archived=len(selected), bag_topics=bag_counts, publishers=seen,
              corners=extent('charuco_count'), reprojection_rms_px=extent('reprojection_rms_px'),
              edge_px=extent('edge_clearance_px'), max_position_deviation_mm=float(np.max(scatter)) if rows else None,
              representative_stamp_ns=example['stamp_ns'] if example else None,
              representative_joint_deg=np.degrees(example['q_rad']).tolist() if example else None,
              representative_depth_mm=1000*example['T_camera_board'][0][3] if example else None,
              joint_peak_to_peak_deg=np.degrees(np.ptp([joints(t) for t in joint_ns],axis=0)).tolist() if joint_ns else None,
              config_changed=changed, wsl_health=health)
dump('station_summary.json',result)
(out/'capture_source.py').write_bytes(Path(__file__).read_bytes())
checksums = [(hashlib.sha256(path.read_bytes()).hexdigest(), path.name)
             for path in sorted(out.iterdir()) if path.is_file()]
sums = out/'SHA256SUMS'
sums.write_text(''.join(f'{h}  {name}\n' for h,name in checksums))
assert all(hashlib.sha256((out/name).read_bytes()).hexdigest()==h for h,name in checksums)
print(str(out),flush=True)
print(json.dumps({key:value for key,value in result.items() if key not in ('storage','bag_topics','wsl_health')},ensure_ascii=False),flush=True)
print(json.dumps(health,ensure_ascii=False),flush=True)
