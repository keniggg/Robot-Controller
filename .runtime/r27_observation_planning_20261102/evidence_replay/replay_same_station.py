"""Replay sealed same-station RGB-D windows and unchanged registration, offline."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import sys, json, socket, hashlib, time, argparse
from pathlib import Path
from types import SimpleNamespace as NS
from dataclasses import asdict, replace
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
R=B/'grasp_records/20261103T025529.161826Z_54359984afd84f80bec797100fda061a'
E=B/'maintenance/r27_observation_planning_20261102/evidence_compare'
L=B/'ros_log/full_latest_r26_manual_20261102_r1'
parser=argparse.ArgumentParser();parser.add_argument('--name',required=True);parser.add_argument('--requests',default='1,2,50,100,200,310,400');args=parser.parse_args()
assert Path(args.name).name==args.name and args.name not in ('.','..')
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
storage=select('ssd');storage_binding=storage.validate(E/args.name)
class OfflineSocket(socket.socket):
    def __new__(cls,*a,**kw):raise RuntimeError('Offline sealed bag analysis forbids sockets')
socket.socket=OfflineSocket
sys.path[:0]=[str(W/'src/alicia_grasp_modes/src'),str(W/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
import rosbag,rospy,tf2_py
def forbidden(*args,**kwargs):raise RuntimeError('Offline bag replay forbids ROS runtime I/O')
for runtime_api in ('init_node','get_param','get_param_cached','set_param','Publisher','Subscriber','Service','ServiceProxy','wait_for_service'):
    setattr(rospy,runtime_api,forbidden)
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.vision.rgbd_snapshot import RgbdSample,fuse_stable_samples
from alicia_flexible_grasp.vision.object_geometry import estimate_object_geometry
from alicia_flexible_grasp.vision.fused_scene_geometry import enclose_registered_surface
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity,observation_from_snapshot
from alicia_flexible_grasp.vision.multiview_surface import SurfaceView,fused_surface_from_view,append_registered_view,RegistrationConfig
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import TabletopGeometryConfig,generate_tabletop_proposals
from alicia_grasp_modes.observe_return_visual import measured_bilateral_view_gaps
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ah(a):return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
def plain(x):
    if isinstance(x,dict):return {str(k):plain(v) for k,v in x.items()}
    if isinstance(x,(tuple,list)):return [plain(v) for v in x]
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    return x
def mat(t):
    v=t.transform;q=v.rotation;m=quaternion_matrix([q.x,q.y,q.z,q.w]);m[:3,3]=[v.translation.x,v.translation.y,v.translation.z];return m
def image(m):
    channels=3 if m.encoding=='bgr8' else 1
    shape=(m.height,m.width,channels) if channels==3 else (m.height,m.width)
    return np.frombuffer(m.data,dtype='<u2' if m.encoding=='16UC1' else 'u1').reshape(shape).copy()
def geometry(a):
    g=a['replay_geometry'];return NS(center_base=np.array(g['obb_center_base_m']),axes_base=np.array(g['R_base_obb']),size_xyz_m=np.array(g['obb_size_xyz_m']),support_normal_base=np.array(g['support_normal_base']),support_offset_m=g['support_offset_m'],object_points_base=np.array(g['object_points_base_m']))
def view(g,stamp,edge=60):return SurfaceView(identity,stamp,g.object_points_base,g.support_normal_base,g.support_offset_m,edge)
params=json.loads((L/'startup_configuration.json').read_text())['parameters']
cfg={k[len('/grasp_6d/remote/'):]:v for k,v in params.items() if k.startswith('/grasp_6d/remote/')}
initial_path=R/'keyframes_audits/33691ba8a5e0c2eec84f69fb5d1c4f238fc4d0bd9361770f93320680059b38f6.json'
initial=json.loads(initial_path.read_text());initial_g=geometry(initial)
exact=json.loads((E/'current_source_exact_r3/source.json').read_text())
identity=TargetTrackIdentity(4,'g1-t4');initial_stamp=initial['snapshot_stamp_ns']
origin=np.array(exact['gaps'][0]['initial_camera_origin_base_m'])
gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
tc=TabletopGeometryConfig(max_inner_gap_m=.05,angle_step_deg=5.,angle_dedup_deg=1.,jaw_clearance_each_side_m=.002,opening_fit_clearance_each_side_m=.0005,width_projection_trim_fraction=.01,min_contact_band_points=6,contact_band_fraction=.12,max_candidates=32)
for key in ['angle_step_deg','angle_dedup_deg','jaw_clearance_each_side_m','width_projection_trim_fraction','min_contact_band_points','contact_band_fraction','max_candidates']:
    assert getattr(tc,key)==cfg['tabletop_geometry_candidates/'+key]
assert list(tc.approach_tilt_degrees)==cfg['tabletop_geometry_candidates/approach_tilt_degrees']
for key in ['max_inner_gap_m','opening_fit_clearance_each_side_m']:
    assert getattr(tc,key)==cfg['gripper_geometry/'+key]
rc=RegistrationConfig(**{k[len('multiview/'):]:v for k,v in cfg.items() if k.startswith('multiview/')})
reference=view(initial_g,initial_stamp);saved=fused_surface_from_view(reference,voxel_size_m=.0015)
def measure(g,surface):
    gen=generate_tabletop_proposals(surface.points_base,g.center_base,g.axes_base,g.size_xyz_m,-g.support_offset_m*g.support_normal_base,g.support_normal_base,tc,fused_surface=surface,finger_geometry=gripper)
    diagnostic=dict(tabletop_geometry=dict(plan_phase='CONTACT_EXECUTION_PLAN',contact_execution_gate_deferred=False,surface_evidence_rejections=gen.surface_evidence_rejections,required_contact_patch_overlap_m=.002))
    gaps=measured_bilateral_view_gaps(diagnostic,g,tc,surface,gripper,origin)
    return dict(proposal_count=len(gen.proposals),actual_proposal_rejections=gen.surface_evidence_rejections,gaps=gaps,surface_point_count=len(surface.points_base),surface_points_sha256=ah(surface.points_base),source_view_stamps_ns=surface.view_stamps_ns)
requested=[int(v) for v in args.requests.split(',')];windows={}
log=L/'core_ros/b9a5baae-d730-11f1-b8b2-974b9ef16d82/remote_grasp6d_node-12.log'
for line in log.read_text().splitlines():
    if 'remote 6D pipeline metrics: ' not in line:continue
    row=json.loads(line.split('remote 6D pipeline metrics: ',1)[1]);rid=row.get('request_id')
    if rid in requested and row.get('snapshot_evidence',{}).get('source_stamp_ns'):windows[rid]=row
assert set(requested)==set(windows),(requested,windows.keys())
O=E/args.name;storage.validate(O,expected=storage_binding);O.mkdir(exist_ok=False)
result=dict(schema=1,scope='offline_same_station_measured_surface_diagnostic',execution_authority=False,initial_audit_path=str(initial_path),initial_audit_sha256=sha(initial_path),source_log_path=str(log),source_log_sha256_at_read=sha(log),parameters_sha256=sha(L/'startup_configuration.json'),registration_config=asdict(rc),tabletop_config=asdict(tc),initial_measurement=measure(initial_g,saved),rows=[],limitations=['Only offline evidence reconstruction. No ROS initialization, services, hardware or motion.', 'The contact proposal diagnostics are the unchanged generator output; no claim of completed contact path planning.', 'Identity comes from sealed request metadata; it does not grant a current live identity.', 'Previous axes are fixed to initial admitted axes; initial/known-source point hashes establish calibration.'])
result['storage_binding']=storage_binding
assert len(result['initial_measurement']['gaps'])==len(exact['gaps'])
for got,old in zip(result['initial_measurement']['gaps'],exact['gaps']):
    for field in ['angle_deg','positive_measured_height_m','negative_measured_height_m','positive_measured_points','negative_measured_points']:assert got[field]==old[field],field
result['initial_gaps_exact']=True
dep='/supervisor/camera/depth/image_raw';col='/supervisor/camera/color/image_raw';mask='/perception/object_mask';obj='/perception/object';joint='/alicia_d/accepted_joint_states';metadata='/grasp_record/camera_runtime_metadata'
C=np.eye(4);C[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
started=time.monotonic()
with rosbag.Bag(str(R/'keyframes.bag'),'r') as bag:
    static=[]
    for _,m,_ in bag.read_messages(topics=['/tf_static']):static.extend(m.transforms)
    for rid,metric in sorted(windows.items()):
        stamps=metric['snapshot_evidence']['source_stamp_ns'];stamp=stamps[-1];frames={s:{} for s in stamps};dynamic=[];joints=[];metas=[];captured_geometry=[]
        for topic,m,t in bag.read_messages(topics=[dep,col,mask,obj,joint,metadata,'/tf','/grasp_6d/object_geometry'],start_time=rospy.Time.from_sec(stamps[0]/1e9-1),end_time=rospy.Time.from_sec(stamp/1e9+3)):
            if topic in (dep,col,mask,obj) and m.header.stamp.to_nsec() in frames:frames[m.header.stamp.to_nsec()][topic]=m
            elif topic=='/tf':dynamic.extend(m.transforms)
            elif topic==joint:joints.append(m)
            elif topic==metadata:
                md=json.loads(m.data)
                if md.get('status')=='available':metas.append(md)
            elif topic=='/grasp_6d/object_geometry' and m.header.stamp.to_nsec()==stamp:captured_geometry.append(m)
        assert all(set(f)=={dep,col,mask,obj} for f in frames.values()),(rid,{s:list(f) for s,f in frames.items()})
        assert metas and joints
        buffer=tf2_py.BufferCore(rospy.Duration(20.))
        for t in static:buffer.set_transform_static(t,'offline_sealed')
        for t in sorted(dynamic,key=lambda v:v.header.stamp.to_nsec()):buffer.set_transform(t,'offline_sealed')
        camera=metas[0]['parameters'];K=NS(**{k:camera[k] for k in ['fx','fy','cx','cy','width','height','depth_scale']})
        samples=[]
        for s in stamps:
            f=frames[s];om=f[obj];q=min(joints,key=lambda j:abs(j.header.stamp.to_nsec()-s))
            samples.append(RgbdSample(image(f[col]),image(f[dep]),image(f[mask]),(om.bbox_x,om.bbox_y,om.bbox_width,om.bbox_height),om,s/1e9,f[dep].header.frame_id,np.asarray(q.position),s,4,identity))
        sk=dict(require_mask=True,min_mask_iou=cfg['planning_mask_min_iou'],max_centroid_shift_px=cfg['planning_mask_max_centroid_shift_px'],max_joint_delta_rad=cfg['planning_max_joint_delta_rad'],erosion_px=cfg['mask_erosion_px'],depth_scale=K.depth_scale,depth_min_m=params['/perception/depth_min_m'],depth_max_m=params['/perception/depth_max_m'],mad_scale=cfg['depth_mad_scale'],mad_absolute_floor_m=cfg['depth_mad_absolute_floor_m'],internal_hole_max_area_px=0)
        snapshot=fuse_stable_samples(samples,**sk)
        row=dict(request_id=rid,source_stamps_ns=stamps,source_metric=metric,snapshot_ok=snapshot.ok,snapshot_failure=snapshot.failure_code,snapshot_quality=asdict(snapshot.quality),snapshot_arguments=sk,camera_parameters=camera)
        if not snapshot.ok:result['rows'].append(row);continue
        T=mat(buffer.lookup_transform_core('base_link','camera_link',rospy.Time(stamp//10**9,stamp%10**9)))@C
        gk=dict(support_bbox_expand_ratio=.30,support_distance_threshold_m=cfg['target_cloud_support_plane_inlier_distance_m'],voxel_size_m=cfg['target_cloud_voxel_size_m'],min_support_points=200,min_object_points=cfg['target_cloud_min_points'],min_size_m=.005,max_size_m=.600,max_height_m=.500,previous_axes_base=initial_g.axes_base,outlier_neighbors=cfg['target_cloud_outlier_neighbors'],outlier_std_ratio=cfg['target_cloud_outlier_std_ratio'],support_minimum_span_m=.1132)
        g=estimate_object_geometry(snapshot.depth_raw,snapshot.target_depth_raw,snapshot.object_mask,snapshot.bbox,K,K.depth_scale,T,snapshot.source_mode,**gk)
        row.update(geometry_ok=g.ok,geometry_failure=g.failure_code)
        if not g.ok:result['rows'].append(row);continue
        row['geometry']=dict(center_base=g.center_base,axes_base=g.axes_base,size_xyz_m=g.size_xyz_m,support_normal_base=g.support_normal_base,support_offset_m=g.support_offset_m,support_inlier_ratio=g.support_inlier_ratio,source_mode=g.source_mode,object_point_count=len(g.object_points_base),object_points_sha256=ah(g.object_points_base))
        if captured_geometry:
            mg=captured_geometry[-1]
            row['captured_geometry_comparison']=dict(object_count=mg.object_point_count,object_count_exact=len(g.object_points_base)==mg.object_point_count,center_delta_m=np.linalg.norm(g.center_base-np.array([mg.pose_base.position.x,mg.pose_base.position.y,mg.pose_base.position.z])),size_delta_m=g.size_xyz_m-np.array([mg.size_xyz_m.x,mg.size_xyz_m.y,mg.size_xyz_m.z]))
        if rid in (1,2):
            ap=initial_path if rid==1 else R/'keyframes_audits/4005ad71f9b7111101335df752eab042d521bc74ff087e9e5755ccde7405839e.json'
            known=json.loads(ap.read_text())['replay_geometry'];row['known_audit_comparison']=dict(object_count=known['object_points_count'],point_sha_exact=ah(g.object_points_base)==known['object_points_sha256'],center_delta_m=np.linalg.norm(g.center_base-np.array(known['obb_center_base_m'])),size_delta_m=g.size_xyz_m-np.array(known['obb_size_xyz_m']))
        observation=observation_from_snapshot(snapshot,g,T)
        moving=view(g,stamp,observation.edge_clearance_px)
        raw_surface=fused_surface_from_view(moving,voxel_size_m=.0015);row['raw_measurement']=measure(g,raw_surface)
        if stamp>initial_stamp:
            reg,fused=append_registered_view(saved,reference,moving,config=rc,voxel_size_m=.0015)
            row['registration']=asdict(reg)
            if reg.ok:
                inverse=np.linalg.inv(reg.transform_base)
                snapshot_surface=replace(fused,points_base=np.asarray(fused.points_base).dot(inverse[:3,:3].T)+inverse[:3,3])
                row['registered_measurement']=measure(g,snapshot_surface)
                row['registered_provenance_counts']={str(i):int(np.count_nonzero(fused.view_indices==i)) for i in range(len(fused.view_stamps_ns))}
                row['registered_surfaces_sha256']=dict(reference_frame=ah(fused.points_base),snapshot_frame=ah(snapshot_surface.points_base))
                enclosed,enclosure_audit=enclose_registered_surface(g,snapshot_surface,expected_identity=identity,max_size_m=.6,max_height_m=.5)
                row['enclosure_audit']=enclosure_audit
                row['enclosed_geometry']=dict(center_base=enclosed.center_base,axes_base=enclosed.axes_base,size_xyz_m=enclosed.size_xyz_m,support_normal_base=enclosed.support_normal_base,support_offset_m=enclosed.support_offset_m,support_inlier_ratio=enclosed.support_inlier_ratio,source_mode=enclosed.source_mode,object_point_count=len(enclosed.object_points_base),object_points_sha256=ah(enclosed.object_points_base))
                row['enclosed_registered_measurement']=measure(enclosed,snapshot_surface)
                storage.validate(O,expected=storage_binding)
                np.savez_compressed(O/('request_%d_registered.npz'%rid),points_base=snapshot_surface.points_base,reference_points_base=fused.points_base,view_indices=fused.view_indices,enclosed_object_points_base=enclosed.object_points_base)
                row['registered_arrays_path']=str(O/('request_%d_registered.npz'%rid));row['registered_arrays_sha256']=sha(row['registered_arrays_path']);row['view_sources']=fused.view_sources
        storage.validate(O,expected=storage_binding)
        np.savez_compressed(O/('request_%d.npz'%rid),object_points_base=g.object_points_base,T_base_optical=T,depth_raw=snapshot.depth_raw,target_depth_raw=snapshot.target_depth_raw,object_mask=snapshot.object_mask,raw_depth=image(frames[stamp][dep]),raw_mask=image(frames[stamp][mask]),color=image(frames[stamp][col]),joint_positions=samples[-1].joint_positions)
        row['arrays_path']=str(O/('request_%d.npz'%rid));row['arrays_sha256']=sha(row['arrays_path'])
        result['rows'].append(row)
        (O/('request_%d.json'%rid)).write_text(json.dumps(plain(row),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        print(json.dumps(plain(dict(request=rid,geometry=row['geometry'],known=row.get('known_audit_comparison'),registration_ok=row.get('registration',{}).get('ok'),raw_spans=[(d['angle_deg'],d['positive_measured_height_m']*1000) for d in row['raw_measurement']['gaps']],registered_spans=[(d['angle_deg'],d['positive_measured_height_m']*1000) for d in row.get('registered_measurement',{}).get('gaps',[])]))),flush=True)
result['elapsed_sec']=time.monotonic()-started;result['rospy_initialized']=rospy.core.is_initialized()
storage.validate(O,expected=storage_binding)
(O/'result.json').write_text(json.dumps(plain(result),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps(dict(result=str(O/'result.json'),sha256=sha(O/'result.json'),elapsed_sec=result['elapsed_sec'])),flush=True)
