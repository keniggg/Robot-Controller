"""Reconstruct request 21's measured geometry from the sealed rosbag. No master or hardware."""
import hashlib
import json
import socket
from pathlib import Path
from types import SimpleNamespace as NS

def prohibit(*a,**k):
    raise RuntimeError('offline replay prohibits network connections')
socket.socket.connect=prohibit
socket.socket.connect_ex=prohibit

from fixture import W, HERE, plain
import numpy as np
import rospy, rosbag, tf2_py, yaml
from cv_bridge import CvBridge
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_grasp_modes.silhouette_observation_view_source import measured_view_source
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection

root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
rid='20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4'
record=root/'grasp_records'/rid
archive=root/'maintenance'/('handeye_pair_grasp_'+rid)
hash_bytes=lambda x:hashlib.sha256(x).hexdigest()
audit_file=archive/'observation_request_208_audit.json'
assert hash_bytes(audit_file.read_bytes())=='83f9e105a3ea4810ab2170a87a0f6bb9a37097c3cd4cdf80b17899a4e99e8ca4'
audit208=json.loads(audit_file.read_text())
diag=audit208['observation_failure_diagnostics']
search=diag['joint_space_fk_search']['audit']
base_source=diag['source']['captured_audit']
metrics=json.loads((archive/'remote_grasp6d_node-5.log.excerpt.json').read_text())['records']
metrics=[json.loads(r['line'].split('pipeline metrics: ',1)[1]) for r in metrics if 'pipeline metrics: ' in r['line']]
m,=[m for m in metrics if m['request_id']==21 and m['event']=='request_completed']
ns=m['snapshot_evidence']['snapshot_stamp_ns']
stamp=rospy.Time(ns//10**9,ns%10**9)
topics=['/tf','/tf_static','/supervisor/camera/color/image_raw','/supervisor/camera/depth/image_raw','/perception/object_mask','/perception/object','/perception/unknown/detector_status','/grasp_6d/object_geometry','/grasp_record/camera_runtime_metadata','/joint_states']
statics=[]; dynamics=[]; inputs={}; metas=[]; qs=[]
with rosbag.Bag(str(record/'keyframes.bag')) as bag:
    # Actual recording time, relative to the exact image stamp in this bag.
    for topic,msg,logtime in bag.read_messages(topics=topics,start_time=stamp-rospy.Duration(6),end_time=stamp+rospy.Duration(7)):
        if topic=='/tf_static':statics.extend(msg.transforms)
        elif topic=='/tf':dynamics.extend(msg.transforms)
        elif topic.endswith('runtime_metadata'):metas.append(json.loads(msg.data)['parameters'])
        elif topic.endswith('detector_status'):
            v=json.loads(msg.data)
            if v.get('source_stamp_ns')==ns and v.get('state')=='ready':inputs[topic]=v
        elif topic=='/joint_states':
            if abs(msg.header.stamp.to_nsec()-ns)<1_000_000_000:
                q=dict(zip(msg.name,msg.position))
                qs.append([q['Joint%d'%i] for i in range(1,7)])
        elif msg.header.stamp.to_nsec()==ns:inputs[topic]=msg
    if not statics:
        statics=[x for _,m,_ in bag.read_messages(topics=['/tf_static']) for x in m.transforms]
assert len(inputs)==6,inputs.keys()
assert qs and np.allclose(qs,search['current_joint_positions'],rtol=0,atol=1e-12)
buf=tf2_py.BufferCore(rospy.Duration(30))
for t in statics:buf.set_transform_static(t,'offline-recording')
for t in sorted(dynamics,key=lambda t:t.header.stamp.to_nsec()):buf.set_transform(t,'offline-recording')
def T(a,b):
    t=buf.lookup_transform_core(a,b,stamp).transform
    x=quaternion_matrix([getattr(t.rotation,k) for k in 'xyzw'])
    x[:3,3]=[getattr(t.translation,k) for k in 'xyz']
    return x
mount=T('tool0','camera_link')
camera_tf=T('base_link','camera_link')
axis=np.eye(4);axis[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
bridge=CvBridge()
color=bridge.imgmsg_to_cv2(inputs[topics[2]],'bgr8')
depth=bridge.imgmsg_to_cv2(inputs[topics[3]],'passthrough')
mask=bridge.imgmsg_to_cv2(inputs[topics[4]],'passthrough')
obj=inputs[topics[5]]
geometry_msg=inputs[topics[7]]
vector=lambda v:np.array([v.x,v.y,v.z])
orientation=geometry_msg.pose_base.orientation
geometry=NS(ok=geometry_msg.valid,center_base=vector(geometry_msg.pose_base.position),
            axes_base=quaternion_matrix([getattr(orientation,k) for k in 'xyzw'])[:3,:3],
            size_xyz_m=vector(geometry_msg.size_xyz_m), support_normal_base=vector(geometry_msg.support_normal_base),
            support_offset_m=geometry_msg.support_offset_m)
ident=TargetTrackIdentity(m['target_epoch'],geometry_msg.target_track_id)
sample=NS(stamp_ns=ns,target_identity=ident,target_epoch=ident.epoch,frame_id=inputs[topics[2]].header.frame_id,
          object_msg=obj,color_bgr=color,depth_raw=depth,object_mask=mask)
snap=NS(stamp_ns=ns,stamp_sec=stamp.to_sec(),sample_stamp_ns=tuple(m['snapshot_evidence']['source_stamp_ns']),
        target_identity=ident,target_epoch=ident.epoch,frame_id=inputs[topics[2]].header.frame_id,color_bgr=color)
ticket=NS(payload=(snap,),snapshot_stamp_sec=snap.stamp_sec,request_id=21,generation=m['generation'],target_epoch=ident.epoch)
camera=metas[0]
for meta in metas:
    assert all(meta[k]==v for k,v in base_source['camera_parameters'].items())
prepared=NS(snapshot=snap,ticket=ticket,geometry=geometry,pose_estimator=NS(_T_base_optical=camera_tf@axis))
source=measured_view_source(sample,prepared,NS(**base_source['camera_parameters']),mount)
arrival=capture_arrival_projection(inputs[topics[6]],audit208['grasp_mode_selection'],ns,camera)
for k in ('anchor_source_stamp_ns','prism_sha256','footprint_sha256','rgb_valid_sha256','invalid_integral_sha256','camera_signature','reference_binding'):
    assert arrival['audit'][k]==base_source['arrival_projection'][k],k
assert source['audit']['tool_camera_sha256']==base_source['tool_camera_sha256']
source['geometry']=dict(obb_center_base_m=geometry.center_base,obb_size_xyz_m=geometry.size_xyz_m,R_base_obb=geometry.axes_base,support_normal_base=geometry.support_normal_base,support_offset_m=geometry.support_offset_m)
source['view_limits']=base_source['view_limits']
source['arrival_projection']={'audit':arrival['audit']}
arrays={k:np.array(source.pop(k)) for k in ['points_base','corners_base','center_base','base_from_tool','tool_from_camera']}
arrays.update({k:arrival[k] for k in ('prism_base','rgb_valid','invalid_integral')})
config=yaml.safe_load((W/'src/alicia_flexible_grasp_supervisor/config/grasp_params.yaml').read_text())
gripper=config['grasp_6d']['remote']['gripper_geometry']
opening_width=min(gripper['max_inner_gap_m'],config['gripper']['open_position_m'])
goal_bounds=next(r['endpoint_checks']['arrival_error_box_visibility']['goal_error_bounds_rad'] for r in search['directions'] if 'arrival_error_box_visibility' in r.get('endpoint_checks',{}))
meta=dict(request_id=21,record_id=rid,snapshot_stamp_ns=ns,geometry_source='same-stamp ObjectGeometry message; OBB reconstructed from serialized pose quaternion',
          raw_source='recorded request-21 RGB, depth, mask, object, ready receipt, TF and joint samples',
          partial_binding='Original request 21 audit bytes were overwritten. Same generation request 208 provides retained initial measured gaps, search configuration and limits; no exact equality claim for request 21 raw audit hash.',
          source=source, model_path=str(W/'.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf'),model_sha256=search['model_sha256'],gripper=gripper,
          solver_args=dict(current_joint_positions=qs[0],opening_width_m=opening_width,gaps=audit208['observe_return']['measured_missing_sides'],depth_uncertainty_m=search['endpoint_acceptance_uncertainty_m'],
                           side_depth_uncertainty_m=search['optical_side_uncertainty_m'],joint_error_bounds_rad=search['joint_error_bounds_rad'],endpoint_error_bounds_rad=goal_bounds,
                           predicted_gain_target_m=search['predicted_gain_target_m'],max_seconds=search['max_seconds'],max_directions=search['max_qualified_directions'],proposal_image_reserve_px=search['proposal_image_reserve_px']),
          arrays_sha256={k:hash_bytes(np.ascontiguousarray(v).tobytes()) for k,v in arrays.items()})
assert not rospy.core.is_initialized()
np.savez_compressed(HERE/'inputs.npz',**arrays)
(HERE/'inputs.json').write_text(json.dumps(plain(meta),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print('source',source['binding'],'actual support points',len(arrays['points_base']))
