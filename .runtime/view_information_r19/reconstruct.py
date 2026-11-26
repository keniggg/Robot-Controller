#!/usr/bin/env python3
"""Reconstruct only the sealed initial observation source; no ROS I/O."""
import hashlib
import itertools
import json
import os
from pathlib import Path
import socket
blocked=[]
class NoSocket(socket.socket):
    def __new__(cls,*a,**kw):
        blocked.append('socket');raise RuntimeError('offline sockets prohibited')
socket.socket=NoSocket
import numpy as np
import rosbag, rospy, tf2_py
from tf.transformations import quaternion_matrix
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection
ROOT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
REC=ROOT/'grasp_records/20261027T063621.347872Z_643671ef9ebf4ad1863a74450508153a'
OUT=ROOT/'maintenance/planning_view_repair_20261027T071214Z/view_geometry'
AUD=REC/'keyframes_audits/09c622303a73d4623c1692ac2573b908e93d25f44ff6a0b90617ccfcc708c43c.json'
a=json.loads(AUD.read_bytes());ca=a['selected']['observation_source_audit'];ns=a['snapshot_stamp_ns']
def timestamp(value):return rospy.Time(value//10**9,value%10**9)
stamp=timestamp(ns);buf=tf2_py.BufferCore(rospy.Duration(300.));found={};status=None;meta=None
bagpath=REC/'keyframes.bag';before=bagpath.stat()
with rosbag.Bag(str(bagpath)) as bag:
    topics={k:dict(msg_type=v.msg_type,count=v.message_count) for k,v in bag.get_type_and_topic_info().topics.items()}
    (OUT/'bag_topics.json').write_text(json.dumps(topics,indent=2)+'\n')
    print('topics ready',flush=True)
    for topic,msg,t in bag.read_messages(topics=['/supervisor/camera/depth/image_raw','/perception/object_mask',
            '/perception/unknown/detector_status'],start_time=timestamp(ns-1000000000),end_time=timestamp(ns+6000000000)):
        if topic.endswith('detector_status'):
            value=json.loads(msg.data)
            if value.get('source_stamp_ns')==ns and value.get('state')=='ready':status=value
        elif msg.header.stamp.to_nsec()==ns:
            dtype=np.uint16 if msg.encoding=='16UC1' else np.uint8
            raw=np.frombuffer(msg.data,dtype=dtype).reshape(msg.height,msg.step//np.dtype(dtype).itemsize)
            found['depth_raw' if 'depth' in topic else 'raw_mask']=raw[:,:msg.width].copy()
    for topic,msg,t in bag.read_messages(topics=['/grasp_record/camera_runtime_metadata']):
        meta=json.loads(msg.data)['parameters'];break
    for topic,msg,t in bag.read_messages(topics=['/tf'],start_time=timestamp(ns-2000000000),end_time=timestamp(ns+2000000000)):
        for tr in msg.transforms:buf.set_transform(tr,'sealed_r18')
    for topic,msg,t in bag.read_messages(topics=['/tf_static']):
        for tr in msg.transforms:buf.set_transform_static(tr,'sealed_r18')
assert bagpath.stat()==before and not blocked
print('found',list(found),'status',status is not None,'metadata',meta is not None,flush=True)
assert set(found)=={'depth_raw','raw_mask'} and status is not None and meta is not None
def transform(parent,child):
    tr=buf.lookup_transform_core(parent,child,stamp).transform;q=tr.rotation
    out=quaternion_matrix([q.x,q.y,q.z,q.w]);out[:3,3]=[tr.translation.x,tr.translation.y,tr.translation.z];return out
basecam=transform('base_link','camera_link');mount=transform('tool0','camera_link')
C=np.eye(4);C[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]];optical=basecam@C
g=a['replay_geometry'];k=ca['camera_parameters'];normal=np.array(g['support_normal_base']);offset=g['support_offset_m']
center=np.array(g['obb_center_base_m']);axes=np.array(g['R_base_obb']);size=np.array(g['obb_size_xyz_m'])
raw,mask=found['depth_raw'],found['raw_mask'];ys,xs=np.nonzero((raw>0)&(mask==0));z=raw[ys,xs].astype(float)*k['depth_scale']
points=np.column_stack(((xs-k['cx'])*z/k['fx'],(ys-k['cy'])*z/k['fy'],z))@optical[:3,:3].T+optical[:3,3]
points=points[np.abs(points@normal+offset)<=ca['support_distance_tolerance_m']]
corners=center+(np.array(list(itertools.product((-.5,.5),repeat=3)))*size)@axes.T
tool=optical@C.T@np.linalg.inv(mount)
arrays=dict(found,points_base=points,corners_base=corners,center_base=center,tool_from_camera=mount,
    base_from_camera=basecam,base_from_tool=tool)
def sha(value):return hashlib.sha256(np.ascontiguousarray(value).tobytes()).hexdigest()
checks={key:dict(expected=ca[key],actual=sha(v),exact=ca[key]==sha(v)) for key,v in [
    ('raw_depth_sha256',raw),('raw_mask_sha256',mask),('tool_camera_sha256',mount),('base_optical_sha256',optical),
    ('support_points_sha256',points),('conservative_target_corners_sha256',corners),('frozen_tool_reference_sha256',tool)]}
arrival=capture_arrival_projection(status,a['grasp_mode_selection'],ns,meta)
arrays.update({key:arrival[key] for key in ('prism_base','rgb_valid','invalid_integral')})
checks['arrival_audit']=dict(exact=arrival['audit']==ca['arrival_projection'])
np.savez_compressed(str(OUT/'source.npz'),**arrays)
source=dict(binding=a['selected']['observation_source_binding'],audit=ca,camera=k,geometry=g,view_limits=ca['view_limits'])
search=a['selected']['observation_view']['proposal_search']
result=dict(source=source,source_hash_checks=checks,source_npz_sha256=hashlib.sha256((OUT/'source.npz').read_bytes()).hexdigest(),
    arrival_audit=arrival['audit'],gaps=a['observe_return']['measured_missing_sides'],search=search,
    current_joint_positions=search['current_joint_positions'],joint_error_bounds_rad=search['joint_error_bounds_rad'],
    snapshot_stamp_ns=ns,source_audit_path=str(AUD),source_audit_sha256=AUD.stem,opening_width_m=.0498,
    socket_attempts=blocked,ros_initialized=rospy.core.is_initialized(),bag_stat_unchanged=True,
    exact_source=all(row['exact'] for row in checks.values()))
(OUT/'source.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
print(json.dumps(dict(checks=checks,exact_source=result['exact_source']),indent=2),flush=True)
