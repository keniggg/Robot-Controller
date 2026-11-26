#!/usr/bin/python3
"""Offline immutable GEN54 actual rejection FK/SAT/CAD diagnosis."""
from pathlib import Path
import ast,base64,gzip,hashlib,json,math,os,platform,struct,sys,time,xml.etree.ElementTree as ET,zlib
from copy import deepcopy
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=W/'.runtime/gen54_release_candidate_r1'
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
V=E/'ros_log/full_latest_gen41_restart_20261018T011222Z/verification'
OUT=V/'gen54_actual_collision_analysis_r1'
assert os.path.ismount('/media/zhuyupei/SanStand')
OUT.mkdir(exist_ok=True)
sys.dont_write_bytecode=True
uname=os.uname();platform.uname=lambda:platform.uname_result(*(tuple(uname)+(uname.machine,)))
platform.architecture=lambda *args,**kwargs:(str(8*struct.calcsize('P'))+'bit','ELF')
attempts=[]
def boundary(event,args):
    denied=event.startswith(('socket.','subprocess.'))or event in ('os.system','os.exec','os.posix_spawn','os.fork','pty.spawn')
    if event=='open' and args and isinstance(args[0],(str,bytes,os.PathLike)):
        flags=args[2]if len(args)>2 and isinstance(args[2],int)else 0
        mode=args[1]if len(args)>1 and isinstance(args[1],str)else ''
        if flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND)or any(c in mode for c in 'wax+'):
            p=Path(os.fsdecode(args[0])).resolve();denied=OUT!=p and OUT not in p.parents
    if denied:
        attempts.append(dict(event=event,detail=repr(args)[:300]));raise RuntimeError('offline boundary denied '+event)
sys.addaudithook(boundary)
sys.path[:0]=[str(C/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
from tf.transformations import quaternion_matrix
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from genpy import Duration,Time
from alicia_flexible_grasp.robot import observation_path_guard as guard
from alicia_flexible_grasp.grasp import gripper_geometry as gg

def sha(b):return hashlib.sha256(b).hexdigest()
def serial(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError(type(x).__name__)
def load_ref(ref):
    p=Path(ref['store_root'])/ref['relative_path'];b=p.read_bytes();raw=gzip.decompress(b)
    assert sha(b)==ref['gzip_sha256']and sha(raw)==ref['object_sha256']
    return json.loads(raw)
def decode_evidence(text):
    d=json.loads(text)
    return json.loads(zlib.decompress(base64.b64decode(d['payload_base64'])))if d.get('encoding')=='zlib+base64'else d
def pose(v):
    T=quaternion_matrix(v[3:]);T[:3,3]=v[:3];return T
def sat(ca,ra,sa,cb,rb,sb):
    axes=[('finger_%d'%i,a)for i,a in enumerate(ra.T)]+[('target_%d'%i,a)for i,a in enumerate(rb.T)]
    for i,a in enumerate(ra.T):
        for j,b in enumerate(rb.T):
            c=np.cross(a,b);n=np.linalg.norm(c)
            if n>1e-9:axes.append(('finger_%d_cross_target_%d'%(i,j),c/n))
    rows=[dict(axis=name,axis_base=a,overlap_m=float(sa@np.abs(ra.T@a)/2+sb@np.abs(rb.T@a)/2-abs((cb-ca)@a)))for name,a in axes]
    return min(rows,key=lambda r:r['overlap_m'])
def triangle_box_hits(triangles,half):
    good=np.all(np.max(triangles,axis=1)>=-half-1e-12,axis=1)&np.all(np.min(triangles,axis=1)<=half+1e-12,axis=1)
    tr=triangles[good]
    if not len(tr):return 0
    edges=np.stack((tr[:,1]-tr[:,0],tr[:,2]-tr[:,1],tr[:,0]-tr[:,2]),axis=1)
    normal=np.cross(edges[:,0],edges[:,1])[:,None,:]
    cross=np.cross(edges[:,:,None,:],np.eye(3)[None,None,:,:]).reshape(len(tr),9,3)
    axes=np.concatenate((normal,cross),axis=1)
    proj=np.einsum('nvi,nai->nva',tr,axes);radius=np.abs(axes)@half
    separated=np.any((proj.min(axis=1)>radius+1e-12)|(proj.max(axis=1)<-radius-1e-12),axis=1)
    return int(np.count_nonzero(~separated))
def make_curve(d,offset=None):
    t=RobotTrajectory();t.joint_trajectory.joint_names=d['joint_names']
    header=d.get('header',{});t.joint_trajectory.header.seq=header.get('seq',0);t.joint_trajectory.header.frame_id=header.get('frame_id','')
    ns=header.get('stamp_ns',0);t.joint_trajectory.header.stamp=Time(ns//10**9,ns%10**9)
    for x in d['points']:
        p=JointTrajectoryPoint();p.positions=(np.array(x['positions'])+(0. if offset is None else offset)).tolist()
        p.velocities=x['velocities'];p.accelerations=x['accelerations'];p.effort=x['effort']
        ns=x['time_from_start_ns'];p.time_from_start=Duration(ns//10**9,ns%10**9);t.joint_trajectory.points.append(p)
    return t
def extract(path,names,env):
    nodes=[n for n in ast.parse(path.read_text()).body if isinstance(n,ast.FunctionDef)and n.name in names]
    assert len(nodes)==len(names);exec(compile(ast.Module(body=nodes,type_ignores=[]),str(path),'exec'),env)
    return env
def main():
    start=time.perf_counter();cpu=time.process_time()
    monitor=V/'gen54_actual_handoff_monitor_r1/station_snapshot_1792380110581629905.json'
    mb=monitor.read_bytes();m=json.loads(mb)
    audit_path=Path(m['record'])/'keyframes_audits/57648911633e0f25eb53a1a8602d2c84d648004eaaf63240f024bb7ede2736fd.json'
    ab=audit_path.read_bytes();assert sha(ab)==audit_path.stem;a=json.loads(ab)
    sr=a['multiview_surface']['fused_scene_geometry']['surface_replay']['references']['reference'];surf=load_ref(sr);points=np.array(surf['points_base'])
    reg=np.array(a['multiview_surface']['latest_registration']['snapshot_to_reference_transform'])
    rawpoints=np.array(a['replay_geometry']['object_points_base_m'])@reg[:3,:3].T+reg[:3,3]
    test=C/'src/alicia_flexible_grasp_supervisor/tests/test_gripper_geometry.py'
    cad_env=extract(test,{'rotation_from_rpy','xml_vector','binary_stl_vertices','finger_cad_vertices_tool'},dict(np=np,struct=struct))
    up=W/'src/arm-mujoco/synriard/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf';robot=ET.parse(str(up)).getroot()
    oldcad=json.loads((V/'gen54_collision_geometry_r1/cad_contract.json').read_bytes());assert sha(up.read_bytes())==oldcad['urdf_sha256']
    for p,h in oldcad['meshes'].items():assert sha(Path(p).read_bytes())==h
    root=C/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    env=dict(guard.__dict__);extract(root/'contact_sequence_precheck.py',{'contact_curve_terminal_collision'},env);terminal=env['contact_curve_terminal_collision']
    rows=[]
    for delivery in m['strict_deliveries']:
        ref=delivery.get('immutable_replay_reference')
        if not ref:continue
        d=load_ref(ref);assert d['binding']['plan_id']==delivery['plan_id']
        for name,h in d['config']['replay_source_sha256'].items():assert sha((root/name).read_bytes())==h
        fk=guard.SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names']);assert fk.model_sha256==d['model']['sha256']
        s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in d['scene'].items()})
        g=gg.GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in d['config']['evaluated_gripper'].items()})
        evidence=decode_evidence(d['plan_data']['contact_geometry_evidence'])
        bias=np.array(d['following_sample']['sdk_positions_rad'])-np.array(d['following_sample']['accepted_positions_rad'])
        command=make_curve(d['checked_curve']);nominal=make_curve(d['checked_curve'],-bias)
        Tc=fk(command.joint_trajectory.points[-1].positions);Tn=fk(nominal.joint_trajectory.points[-1].positions);Tg=pose(d['plan_data']['poses_xyz_xyzw'][2])
        assert np.array_equal(Tc,np.array(d['first_failed_sample']['T_base_tool0']))
        try:terminal(command,fk,s,g,d['opening_m'])
        except guard.ObservationPathError as exc:
            assert 'predicted_command continuous geometry: '+str(exc)==d['failure']['message']
            rejection=dict(reason=str(exc),sample=exc.contact_replay_sample)
            assert rejection['sample']['body']==d['first_failed_sample']['body']
        else:raise AssertionError('recorded rejection not reproduced')
        try:terminal(nominal,fk,s,g,d['opening_m']);nominal_screen=dict(ok=True)
        except guard.ObservationPathError as exc:nominal_screen=dict(ok=False,reason=str(exc))
        cad={}
        for joint,body,sign in [('left_finger','right_finger',-1),('right_finger','left_finger',1)]:
            cad[body]=cad_env['finger_cad_vertices_tool'](robot,up,joint,sign*(.05-d['opening_m'])/2)
        def geometry(T):
            R=T[:3,:3];pair=T[:3,3]+R@gg.ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
            projected=np.abs(R.T@s.rotation)@s.size;center=R.T@(s.center-pair);br=[]
            for name,c,sz in gg._stage_boxes(T,g,d['opening_m'],'y','z'):
                rawsz=sz-gg.ANALYTICAL_FINGER_BOX_PADDING_XYZ_M if 'finger'in name else sz
                pp=(points-c)@R;rp=(rawpoints-c)@R
                row=dict(body=name,padded_sat=sat(c,R,sz,s.center,s.rotation,s.size),raw_analytic_sat=sat(c,R,rawsz,s.center,s.rotation,s.size),
                    target_overlap=gg._obb_overlap(c,R,sz,s.center,s.rotation,s.size),
                    fused_reference_points_inside_padded_aabb=int(np.all(np.abs(pp)<=sz/2,axis=1).sum()),
                    fused_reference_points_inside_raw_aabb=int(np.all(np.abs(pp)<=rawsz/2,axis=1).sum()),
                    current_registered_points_inside_raw_aabb=int(np.all(np.abs(rp)<=rawsz/2,axis=1).sum()))
                if name in cad:
                    v=cad[name];lo=v.min(0);hi=v.max(0);mc=T[:3,3]+R@((lo+hi)/2);ms=hi-lo;pp=(points-T[:3,3])@R
                    target_local=(v@R.T+T[:3,3]-s.center)@s.rotation
                    overlap=gg._obb_overlap(mc,R,ms,s.center,s.rotation,s.size)
                    row.update(exact_CAD_AABB_sat=sat(mc,R,ms,s.center,s.rotation,s.size),exact_CAD_AABB_overlap=overlap,
                        exact_CAD_surface_triangles_intersecting_target_obb=triangle_box_hits(target_local.reshape(-1,3,3),s.size/2)if overlap else 0,
                        fused_reference_points_inside_CAD_AABB=int(np.all((pp>=lo)&(pp<=hi),axis=1).sum()))
                br.append(row)
            return dict(T_base_tool=T,target_extent_in_tool_xyz_m=projected,target_center_in_finger_pair_frame_m=center,
                jaw_axis_from_box_narrow_deg=float(np.degrees(np.arccos(np.clip(abs(R[:,1]@s.rotation[:,1]),-1,1)))),
                padded_jaw_projection_gap_each_side_m=[d['opening_m']/2-.0006-projected[1]/2-center[1],d['opening_m']/2-.0006-projected[1]/2+center[1]],bodies=br)
        row=dict(plan_id=delivery['plan_id'],operation=delivery['operation'],receipt_reference=ref,measurement_source=evidence['measurement_source'],evidence=evidence,
            actual_opening_m=d['opening_m'],opening_source=d['opening_source'],scene=d['scene'],sdk_minus_accepted_bias_rad=bias,
            sdk_minus_accepted_bias_counts=bias/(2*math.pi/4096),bias_euclidean_norm_rad=np.linalg.norm(bias),
            goal_position_error_reconstructed_nominal_m=float(np.linalg.norm(Tg[:3,3]-Tn[:3,3])),goal_rotation_error_reconstructed_nominal_maxabs=float(np.max(np.abs(Tg[:3,:3]-Tn[:3,:3]))),
            raw_command_translation_minus_nominal_base_m=Tc[:3,3]-Tn[:3,3],raw_command_translation_minus_nominal_tool_m=Tn[:3,:3].T@(Tc[:3,3]-Tn[:3,3]),
            raw_command_translation_minus_nominal_norm_m=float(np.linalg.norm(Tc[:3,3]-Tn[:3,3])),
            exact_recorded_FK_match=True,exact_rejection=rejection,nominal_terminal_screen=nominal_screen,nominal=geometry(Tn),raw_command=geometry(Tc),
            nominal_curve_derivation='recorded checked command minus receipt SDK-minus-accepted bias; arithmetic may differ from original by floating roundoff',
            raw_command_is_actual_measured_pose=False,conditional_encoder_future_verified=False)
        rows.append(row)
        b=next(b for b in row['raw_command']['bodies']if b['body']==d['first_failed_sample']['body'])
        print(json.dumps(dict(plan_id=row['plan_id'],nominal_ok=nominal_screen['ok'],padded_depth_mm=b['padded_sat']['overlap_m']*1000,CAD_AABB_depth_mm=b['exact_CAD_AABB_sat']['overlap_m']*1000,CAD_triangles=b['exact_CAD_surface_triangles_intersecting_target_obb'],measured_points_CAD_box=b['fused_reference_points_inside_CAD_AABB'],command_tool_delta_mm=row['raw_command_translation_minus_nominal_tool_m']*1000),default=serial),flush=True)
    report=dict(kind='GEN54_actual_immutable_FK_SAT_CAD_rejection_analysis',diagnostic_only=True,execution_authorized=False,source_modified=False,ROS_initialized=False,
        monitor_path=str(monitor),monitor_sha256=sha(mb),audit_path=str(audit_path),audit_sha256=sha(ab),surface_reference=sr,
        fused_reference_point_count=len(points),current_raw_registered_point_count=len(rawpoints),CAD_urdf_sha256=sha(up.read_bytes()),CAD_mesh_sha256=oldcad['meshes'],
        rows=rows,guard_denied_attempts=attempts,elapsed_wall_sec=time.perf_counter()-start,elapsed_cpu_sec=time.process_time()-cpu,
        limitations=['Actual CAD versus inferred target OBB is not proof of observed physical solid collision.','Point absence does not prove unobserved target space empty.','Raw command reference FK is not future measured execution.','Terminal-first rejection does not locate the first collision along the continuous path.'])
    p=OUT/'immutable_receipts_geometry_r1.json';p.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=serial)+'\n');print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
if __name__=='__main__':main()
