"""Build a sealed later-frame endpoint diagnostic from real indexed inputs."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
import sys,json,hashlib,socket,itertools,argparse,copy
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
E=B/'maintenance/r27_observation_planning_20261102/evidence_compare'
parser=argparse.ArgumentParser();parser.add_argument('--request',type=int,required=True);parser.add_argument('--name',required=True);parser.add_argument('--gaps',choices=['registered','original','raw'],default='registered');parser.add_argument('--replay-dir',default='same_station_registered_r3');parser.add_argument('--enclosed',action='store_true');parser.add_argument('--prior-gaps-source');args=parser.parse_args()
assert Path(args.name).name==args.name and args.name not in ('.','..')
sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
storage=select('ssd');storage_binding=storage.validate(E/args.name)
class OfflineSocket(socket.socket):
    def __new__(cls,*a,**kw):raise RuntimeError('No network in sealed input reconstruction')
socket.socket=OfflineSocket
sys.path[:0]=[str(W/'src/alicia_grasp_modes/src'),str(W/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
import rosbag,rospy,tf2_py
def forbidden(*args,**kwargs):raise RuntimeError('Offline bag replay forbids ROS runtime I/O')
for runtime_api in ('init_node','get_param','get_param_cached','set_param','Publisher','Subscriber','Service','ServiceProxy','wait_for_service'):
    setattr(rospy,runtime_api,forbidden)
from tf.transformations import quaternion_matrix
from alicia_grasp_modes.observation_arrival_projection import capture_arrival_projection
from alicia_grasp_modes.silhouette_observation_view_source import array_fingerprint
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def matrix(t,normalize=False):
    q=t.transform.rotation;v=np.array([q.x,q.y,q.z,q.w]);v=v/np.linalg.norm(v) if normalize else v
    m=quaternion_matrix(v);p=t.transform.translation;m[:3,3]=[p.x,p.y,p.z];return m
def image(m):return np.frombuffer(m.data,dtype='<u2' if m.encoding=='16UC1' else 'u1').reshape(m.height,m.width).copy()
base=json.loads((E/'current_source_exact_r3/source.json').read_text())
rp=E/args.replay_dir/('request_%d.json'%args.request);row=json.loads(rp.read_text())
assert sha(row['arrays_path'])==row['arrays_sha256']
with np.load(row['arrays_path']) as d:data={k:d[k].copy() for k in d.files}
assert row['registration']['ok'] is True
stamp=row['source_stamps_ns'][-1];g=row['enclosed_geometry' if args.enclosed else 'geometry'];static=[];dynamic=[];status=[];metadata=[];raws={};joints=[]
dep='/supervisor/camera/depth/image_raw';mask='/perception/object_mask'
with rosbag.Bag(base['bag_path']) as bag:
    for _,m,_ in bag.read_messages(topics=['/tf_static']):static.extend(m.transforms)
    for topic,m,_ in bag.read_messages(topics=['/tf','/perception/unknown/detector_status','/grasp_record/camera_runtime_metadata','/alicia_d/accepted_joint_states',dep,mask],start_time=rospy.Time.from_sec(stamp/1e9-2),end_time=rospy.Time.from_sec(stamp/1e9+3)):
        if topic=='/tf':dynamic.extend(m.transforms)
        elif topic in (dep,mask) and m.header.stamp.to_nsec()==stamp:raws[topic]=image(m)
        elif topic=='/alicia_d/accepted_joint_states':joints.append(m)
        elif topic=='/perception/unknown/detector_status':
            r=json.loads(m.data)
            if r.get('source_stamp_ns')==stamp and r.get('state')=='ready':status.append(r)
        elif topic=='/grasp_record/camera_runtime_metadata':
            r=json.loads(m.data)
            if r.get('status')=='available':metadata.append(r)
assert status and metadata and len(raws)==2 and joints
j=min(joints,key=lambda j:abs(j.header.stamp.to_nsec()-stamp));by_name=dict(zip(j.name,j.position));arm_positions=[by_name['Joint%d'%i] for i in range(1,7)]
assert list(j.position)==data['joint_positions'].tolist()
buf=tf2_py.BufferCore(rospy.Duration(20.))
for t in static:buf.set_transform_static(t,'offline_sealed')
for t in sorted(dynamic,key=lambda t:t.header.stamp.to_nsec()):buf.set_transform(t,'offline_sealed')
rt=rospy.Time(stamp//10**9,stamp%10**9);mount=matrix(buf.lookup_transform_core('tool0','camera_link',rt),True)
bc=matrix(buf.lookup_transform_core('base_link','camera_link',rt));C=np.eye(4);C[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]];optical=bc@C
assert np.array_equal(optical,data['T_base_optical'])
assert np.array_equal(raws[dep],data['raw_depth']) and np.array_equal(raws[mask],data['raw_mask'])
camera={k:metadata[0]['parameters'][k] for k in ['width','height','fx','fy','cx','cy','depth_scale']}
raw=raws[dep];mask_arr=raws[mask];ys,xs=np.nonzero((raw>0)&(mask_arr==0));z=raw[ys,xs].astype(float)*camera['depth_scale']
p=np.column_stack(((xs-camera['cx'])*z/camera['fx'],(ys-camera['cy'])*z/camera['fy'],z))@optical[:3,:3].T+optical[:3,3]
normal=np.asarray(g['support_normal_base']);offset=g['support_offset_m'];support=p[np.abs(p@normal+offset)<=.002]
center=np.asarray(g['center_base']);axes=np.asarray(g['axes_base']);size=np.asarray(g['size_xyz_m'])
corners=center+(np.asarray(list(itertools.product((-.5,.5),repeat=3)))*size)@axes.T
original_audit=json.loads(Path(base['source_audit_path']).read_text())
arrival=capture_arrival_projection(status[0],original_audit['grasp_mode_selection'],stamp,metadata[0]['parameters'])
arrays=dict(raw_depth=raw,raw_mask=mask_arr,points_base=support,corners_base=corners,center_base=center,tool_from_camera=mount,base_from_camera=bc,base_from_optical=optical,base_from_tool=optical@C.T@np.linalg.inv(mount),prism_base=arrival['prism_base'],rgb_valid=arrival['rgb_valid'],invalid_integral=arrival['invalid_integral'])
binding=dict(request_id=args.request,generation=row['source_metric']['generation'],target_epoch=row['source_metric']['target_epoch'],target_track_id='g1-t4',snapshot_stamp_ns=stamp)
source=dict(binding=binding,camera=camera,geometry=dict(support_normal_base=normal.tolist(),support_offset_m=offset,R_base_obb=axes.tolist(),obb_size_xyz_m=size.tolist()),view_limits=base['source']['view_limits'])
checks={key:dict(exact=True,basis='independent indexed raw bag read matches previously reconstructed retained snapshot arrays') for key in ['raw_depth','raw_mask','base_from_optical']}
meta=copy.deepcopy(base)
meta.update(source=source,arrival_audit=arrival['audit'],source_audit={},source_audit_path=str(rp),source_audit_sha256=sha(rp),current_joint_positions=arm_positions,measured_joint_names=j.name,measured_joint_stamp_ns=j.header.stamp.to_nsec(),gaps=(base['gaps'] if args.gaps=='original' else row[args.gaps+'_measurement']['gaps']),checks=checks,all_array_hashes_exact=False,arrival_audit_exact=False,all_inputs_from_sealed_actual_sources=True,source_kind='reconstructed_current_geometry_and_registered_retained_measurements_from_sealed_bag',source_comparison_kind='raw arrays and transform checked by independent indexed reread; geometry request1/2 exact audit and request310 exact recorded ObjectGeometry; no later full source audit exists',scope='offline_same_station_endpoint_diagnostic_only',gaps_kind=args.gaps,registration=row['registration'],execution_authority=False)
meta['enclosed_registered_geometry']=args.enclosed
if args.enclosed:
    if args.gaps=='registered':meta['gaps']=row['enclosed_registered_measurement']['gaps']
    meta.update(enclosure_audit=row['enclosure_audit'],source_comparison_kind='raw geometry reconstructed from sealed RGB-D/TF; unchanged original enclose_registered_surface creates conservative counterfactual geometry; actual indexed source RGB-D/TF/arrival with registered measurement provenance retained',captured_geometry_comparison=row.get('captured_geometry_comparison'))
if args.prior_gaps_source:
    assert Path(args.prior_gaps_source).name==args.prior_gaps_source and args.prior_gaps_source not in ('.','..')
    prior_path=E/args.prior_gaps_source/'source.json';prior=json.loads(prior_path.read_text())
    assert sha(prior_path.parent/'source.npz')==prior['source_npz_sha256']
    prior_binding=prior['source']['binding']
    assert all(prior_binding[key]==binding[key] for key in ('generation','target_epoch','target_track_id'))
    assert prior_binding['request_id']<binding['request_id'] and prior_binding['snapshot_stamp_ns']<stamp
    assert all(gap['target_epoch']==binding['target_epoch'] and gap['target_track_id']==binding['target_track_id'] and max(gap['source_view_stamps_ns'])<=prior_binding['snapshot_stamp_ns'] for gap in prior['gaps'])
    meta['gaps']=copy.deepcopy(prior['gaps']);meta['gaps_kind']='prior_frame_registered_measurements'
    meta['prior_gaps_binding']=dict(metadata_path=str(prior_path),metadata_sha256=sha(prior_path),source_npz_sha256=prior['source_npz_sha256'],source_binding=prior_binding,strictly_later_source_frame=True,source_time_difference_sec=(stamp-prior_binding['snapshot_stamp_ns'])/1e9,execution_authority=False,live_freshness_restored=False)
meta['storage_binding']=storage_binding
O=E/args.name;storage.validate(O,expected=storage_binding);O.mkdir(exist_ok=False);np.savez_compressed(O/'source.npz',**arrays);meta['source_npz_sha256']=sha(O/'source.npz')
(O/'source.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False)+'\n')
print(json.dumps(dict(output=str(O),gaps=len(meta['gaps']),support_points=len(support),stamp=stamp,sha256=sha(O/'source.json'))))
