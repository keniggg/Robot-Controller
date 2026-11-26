"""Archived RGB-D, SDK and TF replay. Does not initialize a ROS node."""
from bisect import bisect_left
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import re
import socket
import sys
import time
from types import SimpleNamespace

import cv2

import numpy as np
import rosbag
import rospy
import tf2_py
import yaml
from alicia_flexible_grasp.vision.rgbd_rectification import rectification_rgb_valid_mask
from alicia_grasp_modes.observation_appearance import FrozenObservationAppearance
from alicia_grasp_modes.observation_arrival_confirmation import ObservationArrivalConfirmation
from alicia_grasp_modes.observation_measured_face import FrozenMeasuredFaceSource, MeasuredFaceUnavailable, freeze_measured_face
from alicia_grasp_modes.rgb_observation_handoff import _appearance
from alicia_grasp_modes.tabletop import segment_with_support_fallback
from tf.transformations import quaternion_matrix

from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from alicia_grasp_modes.tabletop import (
    Config, _fit_support_ring_sequence, _normalized_plane, _project_pixels,
    _support_quadrants, _validate_support_plane_update, project_base_to_pixel,
)


def offline(*_args, **_kwargs):
    raise RuntimeError('network disabled for archive replay')


socket.socket.connect = offline
socket.socket.connect_ex = offline
record, switch, out = (Path(p) for p in sys.argv[1:])
sha = lambda b: hashlib.sha256(b).hexdigest()
manifest = json.loads((record/'recorder_outcome.json').read_text())
assert manifest['bag_closed']
receipt = json.loads((switch/'DEPLOYMENT_COMPLETED.json').read_text())
model_dir = switch/'deployed_sources/current_assembly_20261124_a01'
urdf = (model_dir/'current_assembly_effective78.urdf').read_text()
assert sha(urdf.encode()) == receipt['model_sha256']
eye_file = model_dir/'current_assembly_effective78_eye_on_hand.yaml'
assert sha(eye_file.read_bytes()) == receipt['handeye_sha256']
before = json.loads((switch/'parameters.before.json').read_text())
latest_eye = yaml.safe_load((model_dir/'handeye_config.yaml').read_text())['handeye']
names=tuple('Joint%d' % i for i in range(1,7))
fk={'new':SerialUrdfFk(urdf,names),'previous':SerialUrdfFk(before['/robot_description'],names)}


def pose(xyz, xyzw):
    matrix=quaternion_matrix(xyzw)
    matrix[:3,3]=xyz
    return matrix


eye={k:pose(v['translation_xyz'],v['rotation_xyzw'])
     for k,v in (('new',latest_eye),('previous',before['/handeye']))}
candidate = Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye_pair_grasp_20261124_a03/manual_gui_30_analysis/handeye_30_candidate.yaml')
candidate_data=candidate.read_bytes()
assert sha(candidate_data)=='684bb794650fd5aef72c6568feca4ee92cb4d020abe6d1fa3568d6ece2be921c'
candidate_pose=yaml.safe_load(candidate_data)['transformation']
eye['manual_30']=pose([candidate_pose[k] for k in ('x','y','z')], [candidate_pose[k] for k in ('qx','qy','qz','qw')])
buffer=tf2_py.BufferCore(rospy.Duration(160))
joints={}
accepted={}
depth={}
rgb={}
masks={}
objects={}
metadata=[]
source_status=[]
acks=[]
requests=[]

topic_names=(
    '/tf_static','/tf','/joint_states','/alicia_d/accepted_joint_states',
    '/supervisor/camera/depth/image_raw','/experiment/observation_rgbd/depth',
    '/grasp_record/camera_runtime_metadata','/perception/unknown/detector_status',
    '/supervisor/camera/color/image_raw','/experiment/observation_rgbd/color',
    '/perception/object_mask','/perception/object',
    '/grasp_mode/observe_return_measurement_request','/grasp_mode/observe_return_measurement_ack',
)
with rosbag.Bag(str(record/'keyframes.bag')) as bag:
    for topic,msg,rec in bag.read_messages(topics=topic_names):
        if topic in ('/tf','/tf_static'):
            setter=buffer.set_transform_static if topic=='/tf_static' else buffer.set_transform
            for t in msg.transforms:
                setter(t,'sealed record')
        elif topic in ('/joint_states','/alicia_d/accepted_joint_states'):
            indexed=dict(zip(msg.name,msg.position))
            if all(n in indexed for n in names):
                target=joints if topic=='/joint_states' else accepted
                target[msg.header.stamp.to_nsec()]=np.asarray([indexed[n] for n in names])
        elif topic in ('/supervisor/camera/color/image_raw','/experiment/observation_rgbd/color'):
            ns=msg.header.stamp.to_nsec()
            assert msg.encoding in ('rgb8','bgr8')
            img=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
            rgb[ns]=img if msg.encoding=='bgr8' else cv2.cvtColor(img,cv2.COLOR_RGB2BGR)
        elif topic=='/perception/object_mask':
            assert msg.encoding=='mono8'
            masks[msg.header.stamp.to_nsec()]=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width]
        elif topic=='/perception/object':
            pt=msg.pose_base.pose.position
            objects[msg.header.stamp.to_nsec()]=np.asarray([pt.x,pt.y,pt.z])
        elif topic.endswith('/depth') or topic.endswith('depth/image_raw'):
            ns=msg.header.stamp.to_nsec()
            assert msg.encoding=='16UC1' and not msg.is_bigendian
            image=np.frombuffer(msg.data,'<u2').reshape(msg.height,msg.step//2)[:,:msg.width]
            if ns in depth:
                assert np.array_equal(depth[ns][1],image)
            else:
                depth[ns]=(rec.to_nsec(),image)
        else:
            d=json.loads(msg.data)
            if topic.endswith('camera_runtime_metadata') and d['status']=='available':
                metadata.append((rec.to_nsec(),d['parameters']))
            elif topic.endswith('measurement_request'): requests.append(d)
            elif topic.endswith('measurement_ack'):acks.append(d)
            elif topic.endswith('detector_status') and d.get('generation')==5:
                source_status.append((rec.to_nsec(),d))

request=next(r for r in requests if r['state']=='requalifying')
start=request['arrival_stamp_ns']
deadline=request['capture_deadline_ns']
all_rows=[s for ns,s in source_status if start<=ns<=deadline and s.get('detail')=='observation_measurement_pending']
assert all_rows
anchor=np.asarray(all_rows[0]['anchor_position_base'])
reference=np.asarray(all_rows[0]['reference_support_plane_base'])
footprint=np.asarray(all_rows[0]['reference_support_footprint_base'])
policy=all_rows[0]['support_plane_consistency_policy']
cfg=Config(**policy)
assert all(np.array_equal(s['reference_support_plane_base'],reference) for s in all_rows)
assert all(np.array_equal(s['anchor_position_base'],anchor) for s in all_rows)
q_stamps={id(a):sorted(a) for a in (joints,accepted)}


def join(values, stamp):
    ts=q_stamps[id(values)]
    i=bisect_left(ts,stamp)
    if i<len(ts) and ts[i]==stamp:
        return values[stamp],0
    if not 0<i<len(ts):
        raise ValueError('joint interpolation not bracketed')
    a,b=ts[i-1:i+1]
    if b-a>200_000_000:
        raise ValueError('joint bracket exceeds 200 ms')
    return values[a]+(values[b]-values[a])*(stamp-a)/(b-a),b-a


def tf_at(stamp):
    t=rospy.Time(stamp//10**9,stamp%10**9)
    m=buffer.lookup_transform_core('base_link','camera_link',t).transform
    return pose([getattr(m.translation,k) for k in 'xyz'],
                [getattr(m.rotation,k) for k in 'xyzw'])


def angle(a,b):
    return float(np.degrees(np.arccos(np.clip(abs(float(a[:3]@b[:3])),-1,1))))


def plane_difference(current, prior, fp, point):
    if current[:3] @ prior[:3] < 0:
        current=-current
    delta=current-prior
    return dict(angle_deg=angle(current,prior),
                local_max_mm=1000*max(abs(float(delta[:3]@point+delta[3])),
                                            float(np.max(np.abs(fp@delta[:3]+delta[3])))))


anchor_ns=all_rows[0]['anchor_source_stamp_ns']
origin_tf=tf_at(anchor_ns)
origin_q,_=join(joints,anchor_ns)
assert np.max(np.abs(fk['new'](origin_q)@eye['new']-origin_tf)) < 1e-6
camera_reference=origin_tf.T@reference
recorded_angles=[]
per_frame=[]
unavailable=[]
for s in all_rows:
    ns=s['source_stamp_ns']
    reason=s['observation_measurement']['reason']
    logged=float(re.search(r'([0-9.]+) >',reason).group(1))
    recorded_angles.append(logged)
    if ns not in depth:
        unavailable.append(dict(source_stamp_ns=ns,reason='exact depth not recorded'))
        continue
    try:
        rt,units=depth[ns]
        camera=next(m for t,m in reversed(metadata) if t<=rt)
        intrinsics=[camera[k] for k in ('fx','fy','cx','cy')]
        assert camera['runtime_profile']['mode_depth_preset']['preset']=='high_accuracy'
        z=units.astype(np.float32)*camera['depth_scale']
        T=tf_at(ns)
        q,bracket=join(joints,ns)
        q_meas,meas_bracket=join(accepted,ns)
        tf_error=float(np.max(np.abs(fk['new'](q)@eye['new']-T)))
        assert tf_error<1e-6
        center=project_base_to_pixel(anchor,T,intrinsics)
        v,u=np.indices(z.shape)
        scale=min(z.shape[1]/640.,z.shape[0]/480.)
        radius=np.hypot(u-center[0],v-center[1])
        valid=np.isfinite(z)&(z>=cfg.depth_min_m)&(z<=cfg.depth_max_m)
        A,ratio,residual,count,ring,cloud,outer=_fit_support_ring_sequence(z,intrinsics,valid,radius,scale,cfg)
        within=np.abs(cloud@A[:3]+A[3])<=cfg.support_threshold_m
        quadrants=_support_quadrants(within,u[ring],v[ring],center)
        assert quadrants>=3
        current=_normalized_plane(np.linalg.solve(T.T,A))
        stats=plane_difference(current,reference,footprint,anchor)
        assert abs(stats['angle_deg']-logged)<1e-5,(ns,stats['angle_deg'],logged)
        counterfactual={}
        for rk in fk:
            for ek in eye:
                U=fk[rk](origin_q)@eye[ek]
                V=fk[rk](q)@eye[ek]
                alt_reference=_normalized_plane(np.linalg.solve(U.T,camera_reference))
                alt_current=_normalized_plane(np.linalg.solve(V.T,A))
                du=U@np.linalg.inv(origin_tf)
                alt_footprint=footprint@du[:3,:3].T+du[:3,3]
                alt_anchor=du[:3,:3]@anchor+du[:3,3]
                alt=plane_difference(alt_current,alt_reference,alt_footprint,alt_anchor)
                try:
                    _validate_support_plane_update(alt_reference,alt_current,alt_anchor,cfg,alt_footprint)
                except ValueError as exc:
                    alt['rejection']=str(exc)
                else:
                    alt['rejection']=None
                counterfactual[rk+'_urdf_'+ek+'_eye']=alt
        per_frame.append(dict(source_stamp_ns=ns,logged_angle_deg=logged,replayed=stats,plane_camera=A.tolist(),
            plane_base=current.tolist(),fit_residual_mm=1000*residual,fit_inlier_ratio=ratio,
            quadrants=quadrants,outer_px=outer,recorded_tf_minus_matching_fk_max_element=tf_error,
            joint_state_bracket_ns=bracket,accepted_bracket_ns=meas_bracket,
            published_vs_accepted_angle_delta_rad=float(np.max(np.abs(q-q_meas))),counterfactual=counterfactual))
    except (ValueError,tf2_py.TransformException) as exc:
        unavailable.append(dict(source_stamp_ns=ns,reason=str(exc)))

assert per_frame, 'no exact replay frame'
fq=lambda samples: np.percentile(samples,[0,50,100]).tolist()
summary={}
for name in per_frame[0]['counterfactual']:
    results=[r['counterfactual'][name] for r in per_frame]
    summary[name]=dict(angle_deg_min_p50_max=fq([r['angle_deg'] for r in results]),
        local_mm_min_p50_max=fq([r['local_max_mm'] for r in results]),
        passed_original_plane_gate=sum(r['rejection'] is None for r in results),count=len(results))
result=dict(record=str(record),source_model_sha256=receipt['model_sha256'],handeye_sha256=receipt['handeye_sha256'],candidate_30_sha256=sha(candidate_data),
   original_policy=policy,raw_window_ns=[start,deadline],logged_frames=len(all_rows),
   logged_angles_min_p50_max=fq(recorded_angles),anchor_source_stamp_ns=anchor_ns,archived_reference_plane=reference.tolist(),
   archived_reference_plane_camera=camera_reference.tolist(),matched_frame_count=len(per_frame),
   fixed_plane_fit_residual_mm_min_p50_max=fq([r['fit_residual_mm'] for r in per_frame]),
   missing=unavailable,counterfactuals=summary,rows=per_frame,
   caveat='Registry and TF are internally verified. Counterfactuals freeze observed plane points. Independent external pose truth and all non-plane gates are absent.')
cv2.setNumThreads(1)
pre_motion_ns=1795520046680985689
assert pre_motion_ns in rgb and pre_motion_ns in masks and pre_motion_ns in objects and pre_motion_ns in depth
image=rgb[pre_motion_ns]; mask=masks[pre_motion_ns]
source_rt, raw_source_depth=depth[pre_motion_ns]
source_camera=next(m for t,m in reversed(metadata) if t<=source_rt)
source_K=[source_camera[k] for k in ('fx','fy','cx','cy')]
valid_mask=rectification_rgb_valid_mask(source_camera,mask.shape)
if valid_mask is None:
    valid_mask=np.ones(mask.shape,bool)
histogram,contour=_appearance(image,np.ascontiguousarray(mask))
he=eye['manual_30']
candidate_origin=fk['new'](origin_q)@he
delta_ref=candidate_origin@np.linalg.inv(origin_tf)
at_pre_motion=fk['new'](join(joints,pre_motion_ns)[0])@he
delta_last=at_pre_motion@np.linalg.inv(tf_at(pre_motion_ns))
ref=_normalized_plane(np.linalg.solve(candidate_origin.T,camera_reference))
def move_point(matrix, point):
    return point @ matrix[:3,:3].T + matrix[:3,3]
replayed_anchor=SimpleNamespace(position_base=move_point(delta_ref,anchor),
    extent_m=np.asarray(all_rows[0]['anchor_extent_m']),support_footprint_base=move_point(delta_ref,footprint),
    metrics={'median_height_m':all_rows[0]['reference_object_height_m']})
replayed_last=SimpleNamespace(position_base=move_point(delta_last,objects[pre_motion_ns]))
minimum_quality=.5
confirmation=ObservationArrivalConfirmation(cfg,replayed_anchor,replayed_last,ref,
    histogram,contour,minimum_quality)
raw=FrozenMeasuredFaceSource(raw_source_depth,'16UC1',source_camera['depth_scale'],source_K,
    at_pre_motion,ref,cfg,pre_motion_ns,'offline-file-record',sha(image.tobytes()),sha(mask.tobytes()))
face_reason=None
try:
    face=freeze_measured_face(raw,image,mask,valid_mask,check_current=lambda:None,deadline_monotonic=time.monotonic()+10,clock=time.monotonic)
except MeasuredFaceUnavailable as exc:
    face=None
    face_reason=str(exc)
confirmation.appearance_reference=FrozenObservationAppearance(image,mask,valid_mask,pre_motion_ns,histogram,contour,measured_face=face)
candidate_rows=[]
for row in per_frame:
    ns=row['source_stamp_ns']
    if ns not in rgb:
        candidate_rows.append(dict(source_stamp_ns=ns,result='not_recorded_rgb'))
        continue
    rt,units=depth[ns]
    camera=next(m for t,m in reversed(metadata) if t<=rt)
    transform=fk['new'](join(joints,ns)[0])@he
    K=[camera[k] for k in ('fx','fy','cx','cy')]
    z=units.astype(np.float32)*camera['depth_scale']
    rgb_valid=rectification_rgb_valid_mask(camera,z.shape)
    entry=dict(source_stamp_ns=ns)
    try:
        scene=segment_with_support_fallback(z,K,transform,cfg,anchor=replayed_anchor,
            last=replayed_last,reference_plane_base=ref,prefer_current_support=True)
        entry['passed_resegmentation']=True
        yes,measured,staged,diagnostics=confirmation.observe(scene,rgb[ns],z,K,transform,ns,
            appearance_deadline_monotonic=time.monotonic()+10,appearance_check_current=lambda:None,
            **({} if rgb_valid is None else {'rgb_valid':rgb_valid}))
        entry.update(qualified=yes,result=diagnostics['reason'],stamps=diagnostics['source_stamps_ns'])
    except (ValueError,cv2.error) as exc:
        confirmation.clear(preserve_appearance=True)
        entry.update(qualified=False,result=str(exc))
    candidate_rows.append(entry)
    if entry.get('qualified'):
        break
result['manual30_arrival_function_replay']=dict(source_reference_ns=pre_motion_ns,measured_face_attached=face is not None,
    measured_face_unavailable_reason=face_reason,rows=candidate_rows,
    caveat='Uses archived RGB, projected coordinates and original pure functions, with fixed pre-motion reference reconstructed from archived snapshot. No original ROS deadlines, message ACK or planning replay.')
out.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps(result['manual30_arrival_function_replay'],indent=2))
print(json.dumps({k:result[k] for k in ('logged_frames','logged_angles_min_p50_max','matched_frame_count','fixed_plane_fit_residual_mm_min_p50_max','counterfactuals')},indent=2))
