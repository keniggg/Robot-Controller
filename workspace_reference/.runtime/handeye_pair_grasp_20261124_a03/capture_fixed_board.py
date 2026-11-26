"""Read-only stationary board evidence using the currently deployed model."""
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rosbag
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Header, String
from tf.transformations import quaternion_matrix

from alicia_flexible_grasp.robot.stationary_following import accepted_stationary_window


out=Path(sys.argv[1]).resolve()
root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert out.parent==root
assert subprocess.check_output(['findmnt','-n','-T',str(root),'-o','UUID']).decode().strip()=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
out.mkdir()
os.environ['ROS_LOG_DIR']=str(out/'ros')
rospy.init_node('fault_pose_board_readback',anonymous=True,disable_signals=True)
description=rospy.get_param('/robot_description')
handeye=rospy.get_param('/handeye')
digest=hashlib.sha256(description.encode()).hexdigest()
assert digest=='636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342'
assert hashlib.sha256(Path(handeye['calibration_file']).read_bytes()).hexdigest()=='daef70c87b25bc0f116b019973c4a45b53be26f67298b70ffd4b1b8be798f9a8'
camera=rospy.get_param('/camera/runtime_profile')
buf=tf2_ros.Buffer(cache_time=rospy.Duration(20))
listener=tf2_ros.TransformListener(buf)
lock=threading.Lock()
data=defaultdict(list)
topics={'rgb':('/supervisor/camera/color/image_raw',Image),
        'depth':('/supervisor/camera/depth/image_raw',Image),
        'quality':('/charuco/quality',String),
        'joints':('/alicia_d/accepted_joint_states',JointState),
        'epoch':('/alicia_d/control_reference_epoch',Header),
        'actuation':('/alicia_d/actuation_status',String)}


def receive(msg,key):
    now=time.time_ns()
    with lock:
        if len(data[key])<200:
            data[key].append((now,msg))


def matrix(parent,child,stamp):
    t=buf.lookup_transform(parent,child,stamp).transform
    T=quaternion_matrix([t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w])
    T[:3,3]=[t.translation.x,t.translation.y,t.translation.z]
    return T


subs=[rospy.Subscriber(topic,t,receive,callback_args=k,queue_size=10,buff_size=2**23)
      for k,(topic,t) in topics.items()]
time.sleep(6)
for sub in subs:
    sub.unregister()
frames={k:{m.header.stamp.to_nsec():m for _,m in data[k]} for k in ('rgb','depth')}
pair=sorted(frames['rgb'].keys() & frames['depth'].keys())
quality={int(v['source_stamp_ns']):(t,v,m) for t,m in data['quality'] for v in [json.loads(m.data)]
         if v.get('source_stamp_ns')}
epoch_stamps={m.stamp.to_nsec() for _,m in data['epoch']}
epoch=next(iter(epoch_stamps)) if len(epoch_stamps)==1 else 0
joints=[m for _,m in data['joints']]
accepted=[]
rejected=[]
for ns in pair:
    if ns not in quality or not joints or not epoch:
        continue
    when,q,m=quality[ns]
    if not (q.get('pose_ok') and q.get('charuco_count',0)>=35 and q.get('edge_clearance_px',0)>=20
            and 0<=q.get('reprojection_rms_px',100)<=1.5):
        rejected.append({'stamp_ns':ns,'reason':'image quality','charuco_count':q.get('charuco_count'),
                         'edge_clearance_px':q.get('edge_clearance_px')})
        continue
    try:
        st=accepted_stationary_window([msg for t,msg in data['joints'] if t<=when],
            now_sec=when*1e-9,epoch_ns=epoch,after_ns=max(epoch,joints[0].header.stamp.to_nsec()),
            duration_sec=.8,position_epsilon_rad=np.radians(.15),minimum_samples=6,
            maximum_age_sec=.3,maximum_gap_sec=.25)
        if abs(ns-st['accepted_stamp_ns'])>150_000_000:
            raise ValueError('board capture does not align with recent accepted feedback')
        stamp=frames['rgb'][ns].header.stamp
        C=matrix('camera_link','charuco_board',stamp)
        B=matrix('base_link','camera_link',stamp)
        accepted.append(dict(stamp_ns=ns,stationary=st,
            q_rad=st['accepted_positions_rad'][:6],quality=q,
            T_camera_board=C.tolist(),T_base_camera=B.tolist(),T_base_board=(B@C).tolist()))
    except (ValueError,tf2_ros.TransformException) as e:
        rejected.append(dict(stamp_ns=ns,reason=str(e)))
chosen=[accepted[i] for i in np.linspace(0,len(accepted)-1,min(8,len(accepted))).astype(int)]
result=dict(rows=chosen,eligible_count=len(accepted),rejected=rejected,paired_frames=len(pair),
            quality_frames=len(quality),epoch_ns=epoch,model_sha256=digest,handeye=handeye,
            camera_runtime_profile=camera,actuation_states=sorted({m.data for _,m in data['actuation']}))
if joints:
    result['last_joint_positions_rad']=[joints[-1].position[joints[-1].name.index(f'Joint{i}')] for i in range(1,7)]
with (out/'board_observations.json').open('x') as stream:
    json.dump(result,stream,indent=2)
sample_stamps=[r['stamp_ns'] for r in chosen]
if not sample_stamps and pair:
    sample_stamps=[pair[-1]]
with rosbag.Bag(str(out/'evidence.bag'),'w',compression=rosbag.Compression.LZ4) as bag:
    for ns in sample_stamps:
        stamp=frames['rgb'][ns].header.stamp
        for k in ('rgb','depth'):
            bag.write(topics[k][0],frames[k][ns],stamp)
        if ns in quality:
            bag.write(topics['quality'][0],quality[ns][2],stamp)
    for k in ('joints','epoch','actuation'):
        for t,m in data[k]:
            bag.write(topics[k][0],m,rospy.Time(*divmod(t,10**9)))
if sample_stamps:
    cv2.imwrite(str(out/'board_rgb.png'),CvBridge().imgmsg_to_cv2(frames['rgb'][sample_stamps[-1]],'bgr8'))
print(out,'qualified',len(accepted),'source frames',len(pair),'last q degrees',
      np.rad2deg(result.get('last_joint_positions_rad',[])).round(2).tolist(),flush=True)
