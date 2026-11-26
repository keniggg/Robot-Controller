"""Exact matching RGB-D/TF from sealed two-station bag, no ROS API."""
from pathlib import Path
import json
import socket
from collections import defaultdict
import hashlib
import cv2
import numpy as np
import rosbag
import rospy
import tf2_py
from cv_bridge import CvBridge
from tf.transformations import quaternion_matrix

def prohibited(*args,**kwargs): raise AssertionError('offline only')
socket.socket.connect=socket.socket.connect_ex=prohibited
here=Path(__file__).resolve().parent
root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records')
path=root/'20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162/keyframes.bag'
topics=['/tf_static','/tf','/grasp_record/camera_runtime_metadata','/supervisor/camera/color/image_raw','/supervisor/camera/depth/image_raw','/perception/object_mask']
points=[1795504136.,1795504138.,1795504140.,1795504209.,1795504214.,1795504220.]
frames=defaultdict(dict);meta=[];buf=tf2_py.BufferCore(rospy.Duration(200)); bridge=CvBridge()
with rosbag.Bag(str(path)) as b:
 for topic,m,t in b.read_messages(topics=topics):
  if topic in topics[:2]:
   for msg in m.transforms:
    (buf.set_transform_static if topic==topics[0] else buf.set_transform)(msg,'archive')
  elif topic==topics[2]:
   v=json.loads(m.data)
   if v.get('status')=='available':meta.append((t.to_nsec(),v['parameters']))
  elif min(abs(m.header.stamp.to_sec()-p) for p in points)<.7:
   frames[m.header.stamp.to_nsec()][topic]=(t.to_nsec(),m)
opt=np.eye(4);opt[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]; rows=[]
for i,t in enumerate(points):
 ts,entries=min(((ts,v) for ts,v in frames.items() if len(v)==3),key=lambda x:abs(x[0]-1e9*t))
 assert abs(ts/1e9-t)<.7
 receipt,col=entries[topics[3]]; _,dep=entries[topics[4]];_,mask=entries[topics[5]]
 params=next(m for n,m in reversed(meta) if n<receipt)
 st=col.header.stamp
 tf=buf.lookup_transform_core('base_link','camera_link',st).transform
 T=quaternion_matrix([getattr(tf.rotation,k) for k in 'xyzw']);T[:3,3]=[getattr(tf.translation,k) for k in 'xyz']
 assert col.header.frame_id==dep.header.frame_id and st==dep.header.stamp
 for suffix,msg,encoding in [('color',col,'bgr8'),('depth',dep,'passthrough'),('mask',mask,'passthrough')]:
  assert cv2.imwrite(str(here/f'{i}_{suffix}.png'),bridge.imgmsg_to_cv2(msg,encoding))
 profile=params['runtime_profile']
 rows.append(dict(i=i,stamp_ns=ts,T_base_optical=(T@opt).tolist(),shape=[col.height,col.width],frame_id=col.header.frame_id,
  fx=params['fx'],fy=params['fy'],cx=params['cx'],cy=params['cy'],depth_scale=params['depth_scale'],
  runtime_profile=profile,meta_sha=hashlib.sha256(json.dumps(profile,sort_keys=True).encode()).hexdigest()))
(here/'frames.json').write_text(json.dumps(rows,indent=2)+'\n')
print([(r['i'],r['stamp_ns'],r['meta_sha']) for r in rows])
