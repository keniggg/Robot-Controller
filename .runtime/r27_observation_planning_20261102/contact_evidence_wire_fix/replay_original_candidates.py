"""Original R3 geometry functions, frozen sources, old/new codec only.

This is an offline diagnostic, not live currentness or motion authorization.
The original R3 node and pipeline are SHA-checked Git objects loaded from real
archived files. Unrecorded aggregate candidate rows are not manufactured.
"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  PYTHONDONTWRITEBYTECODE='1', ROS_MASTER_URI='http://127.0.0.1:1')
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import ast, base64, gzip, hashlib, importlib.util, json, socket, subprocess, threading, traceback, zlib
from copy import deepcopy
from dataclasses import fields
from types import SimpleNamespace as NS
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M=B/'maintenance/r27_observation_planning_20261102'
F=M/'contact_evidence_wire_fix_20261104_r1'
O=F/'original_candidate_replay_r1'
sys.path[:0]=[str(W/'tools'),str(W/'src/alicia_grasp_modes/src'),str(W/'src/alicia_flexible_grasp_supervisor/src'),str(W/'devel/lib/python3/dist-packages'),'/opt/ros/noetic/lib/python3/dist-packages']
os.environ['ROS_PACKAGE_PATH']=str(W/'src')+':/opt/ros/noetic/share'
from experiment_storage import select
storage=select('ssd'); binding=storage.validate(O)
assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert not O.exists();O.mkdir(parents=True)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p):return dict(path=str(p),sha256=sha(p))
def plain(v):
    if isinstance(v,np.ndarray):return v.tolist()
    if isinstance(v,np.generic):return v.item()
    if isinstance(v,dict):return {str(k):plain(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [plain(x) for x in v]
    return v
def write(p,d):p.write_text(json.dumps(plain(d),indent=2,ensure_ascii=False,allow_nan=False)+'\n')
release_path=M/'physical_static_contract_cache_manual_restart_20261104_r1/release.json'
release=json.loads(release_path.read_bytes())
assert sha(release_path)=='32b201c92e620248f86609143a60cf9b68e7ca309a94b5b3c0bb74a224bdc0e3'
source_refs={}
def archive(relative):
    raw=subprocess.check_output(['git','show','HEAD:'+relative],cwd=str(W))
    assert hashlib.sha256(raw).hexdigest()==release['source_sha256'][relative],relative
    path=O/'historical_sources'/relative;path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(raw)
    source_refs[relative]=dict(original_release_sha256=release['source_sha256'][relative],archive=ref(path))
    return path
old_wire_path=archive('src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_evidence_wire.py')
old_pipeline_path=archive('src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/grasp6d_pipeline.py')
old_remote_path=archive('src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
def forbidden(*a,**k):raise RuntimeError('OFFLINE_NETWORK_OR_ROS_IO_FORBIDDEN')
class OfflineSocket(socket.socket):
    def __new__(cls,*a,**k):forbidden()
socket.socket=OfflineSocket
import numpy as np
import rospy
for name in ('init_node','get_master','set_param','Publisher','Subscriber','Service','ServiceProxy','wait_for_service'):
    setattr(rospy,name,forbidden)
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path);module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module;spec.loader.exec_module(module);return module
import alicia_flexible_grasp.grasp
load('alicia_flexible_grasp.grasp.grasp6d_pipeline',old_pipeline_path)
load('_alicia_original_remote_grasp6d',old_remote_path)
mode_path=W/'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py'
assert sha(mode_path)==release['source_sha256'][str(mode_path.relative_to(W))]
mode=load('r3_wire_replay_mode',mode_path);m=mode.original
old_wire=load('r3_historical_contact_wire',old_wire_path)
from alicia_flexible_grasp.grasp import contact_evidence as ce
from alicia_flexible_grasp.grasp import contact_evidence_wire as new_wire
from alicia_flexible_grasp.vision import regular_box_inference as rb
from alicia_flexible_grasp.vision.fused_scene_geometry import _array_digest
from alicia_flexible_grasp.vision.multiview_surface import SurfaceView,FusedTargetSurface,RegistrationResult,RegistrationConfig
from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import TabletopGeometryConfig
for rel in ('src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_evidence.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/gripper_geometry.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/regular_box_inference.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_height_margin.py',
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_height_placement.py'):
    assert sha(W/rel)==release['source_sha256'][rel],rel
    source_refs[rel]=dict(current=ref(W/rel),original_release_sha256=release['source_sha256'][rel])

AUDITS={
'r3':B/'grasp_records/20261104T032730.948401Z_007a3063b8dd42359d3c4f57fda8126c/keyframes_audits/e2a117e688b07ac7551f0b2423e96e3ff586739fd43f4a154a2311716dfd3868.json',
'r2':B/'grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/keyframes_audits/2534015862c00333b567a1aba13f8395872f87746a48001bac4b90d6e56ff901.json'}
STORES={'r3':B/'ros_log/full_latest_r28_static_contract_manual_20261104_r1','r2':B/'ros_log/full_latest_r27_timing_manual_20261103_r1'}

def original_model(d):
    infer=d['remote_diagnostics']['tabletop_geometry']['regular_box_inference']
    if infer['ok'] is not True:return None
    q=infer['qualification'];iv=q['cuboid_rgb_interval'];A=np.asarray(iv['nominal_axes_base']);n=np.asarray(iv['support_normal_base'])
    off=iv['support_offset_m'];size=infer['inferred_size_xyz_m']
    center=A[:,:2]@((np.asarray(iv['nominal_lower'])+np.asarray(iv['nominal_upper']))/2.)+n*(size[2]/2.-off)
    data=dict(schema_version=3,kind=rb.KIND,assumption=rb.ASSUMPTION,center_base=center.tolist(),axes_base=A.tolist(),size_xyz_m=size,
        empirical_edge_uncertainty_m=iv['empirical_edge_uncertainty_m'],empirical_height_uncertainty_m=iv['empirical_height_uncertainty_m'],
        empirical_yaw_uncertainty_rad=iv['empirical_yaw_uncertainty_rad'],support_normal_base=n.tolist(),support_offset_m=off,
        source_center_base=center.tolist(),source_axes_base=A.tolist(),source_support_normal_base=n.tolist(),source_support_offset_m=off,
        registration_transform=np.eye(4).tolist(),qualification=q,
        source=dict(target_identity=infer['source_target_identity'],stamp_ns=d['snapshot_stamp_ns'],
            depth_sha256=iv['source_depth_sha256'],color_sha256=iv['source_color_sha256'],mask_sha256=iv['source_mask_sha256'],
            intrinsics_sha256=iv['intrinsics_sha256'],T_base_camera_sha256=iv['T_base_camera_sha256'],
            geometry_sha256=d['remote_diagnostics']['tabletop_geometry']['regular_box_planning_enclosure']['source_geometry_sha256']))
    digest=rb._hash(data);assert digest==infer['model_sha256'];data['model_sha256']=digest
    return rb.RegularBoxInference.from_evidence_dict(data)

def context(label,d,params,model):
    cfg={k[len('/grasp_6d/remote/'):]:v for k,v in params.items() if k.startswith('/grasp_6d/remote/')}
    def frozen_param(name,default=None):
        if name in params:return deepcopy(params[name])
        prefix=name.rstrip('/')+'/'
        return {k[len(prefix):]:v for k,v in params.items() if k.startswith(prefix)} or default
    rospy.get_param=rospy.get_param_cached=frozen_param
    a=d['replay_geometry'];g=m.GeometryEstimate(True,'','',np.array(a['obb_center_base_m']),np.array(a['R_base_obb']),
        np.array(a['obb_size_xyz_m']),np.array(a['support_normal_base']),a['support_offset_m'],a['support_inlier_ratio'],
        np.array(a['object_points_base_m']),a['source_mode'])
    assert hashlib.sha256(np.ascontiguousarray(g.object_points_base).tobytes()).hexdigest()==a['object_points_sha256']
    identity=m.TargetTrackIdentity(d['target_epoch'],d['observe_return']['target_track_id'])
    ns=d['snapshot_stamp_ns'];stamp=rospy.Time(ns//10**9,ns%10**9)
    snapshot=NS(target_identity=identity,source_mode=g.source_mode,quality=None)
    node=object.__new__(mode.ModeAwareRemoteGrasp6DNode);node._mode_selection=dict(d['grasp_mode_selection'])
    # Original observe_return_remote maps this internal phase to the saved
    # public "observation_contact" label (original lines 1900-1908).
    assert d['observe_return']['phase']=='observation_contact';node._observe_return_phase='observing_contact'
    node._stream_condition=threading.Condition(threading.RLock());node._geometry_state_lock=threading.RLock()
    node._stream_shutdown=threading.Event();node.streaming_enabled=True
    node._stream_generation=d['generation'];node._target_identity_generation=int(identity.track_id.split('-')[0][1:])
    node.target_instance_epoch=d['target_epoch'];node.near_field_planning_active=True
    node._near_field_phase_id=d['multiview_surface']['phase_id'];node._near_field_surface_phase_id=node._near_field_phase_id
    node._near_field_surface_generation=d['generation'];node.near_field_strategy=params['/grasp/near_field_strategy']
    node._near_field_phase_deadline_sec=d['observe_return']['reached_view']['deadline_ns']/1e9
    node._execution_plan_validity_now_sec=lambda:d['snapshot_stamp_sec']
    receipt_refs={};data={}
    for key,r in d['multiview_surface']['fused_scene_geometry']['surface_replay']['references'].items():
        path=Path(r['store_root'])/r['relative_path'];buf=path.read_bytes();raw=gzip.decompress(buf)
        assert hashlib.sha256(buf).hexdigest()==r['gzip_sha256']
        assert hashlib.sha256(raw).hexdigest()==r['object_sha256']
        receipt_refs[key]=dict(file=ref(path),object_sha256=r['object_sha256']);data[key]=json.loads(raw)
    f=data['reference'];r=f['reference']
    node._near_field_reference_view=SurfaceView(identity,r['stamp_ns'],np.array(r['points_base']),np.array(r['support_normal_base']),r['support_offset_m'],r['edge_clearance_px'])
    node._near_field_fused_surface=FusedTargetSurface(identity,np.array(f['points_base']),np.array(f['view_indices']),tuple(f['view_stamps_ns']),tuple(tuple(x) for x in f['view_sources']))
    count=d['multiview_surface']['fused_scene_geometry']['current_raw_point_count'];raw_points=np.array(g.object_points_base[:count])
    assert _array_digest(raw_points)==d['multiview_surface']['fused_scene_geometry']['current_raw_points_sha256']
    bbox=tuple(d['graspnet_input']['detected_bbox_xywh']);shape=tuple(d['graspnet_input']['input_depth_shape'])
    clearance=min(bbox[0],bbox[1],shape[1]-bbox[0]-bbox[2],shape[0]-bbox[1]-bbox[3])
    obs=m.TargetObservation(identity,ns,'base_link',raw_points,g.support_normal_base,g.support_offset_m,bbox,shape,clearance,'instance_mask','')
    node._latest_target_observation=obs
    reg=d['multiview_surface']['latest_registration'];rr=RegistrationResult(reg['ok'],reg['code'],np.array(reg['snapshot_to_reference_transform']),reg['inlier_count'],reg['overlap_fraction'],reg['rmse_m'],reg['support_normal_angle_deg'],reg['support_plane_separation_m'],reg['translation_m'])
    node._latest_registration_evidence=m.RegistrationEvidence(identity,ns,rr,reg['source_clipped'])
    node.multiview_registration_config=RegistrationConfig(**{f.name:cfg['multiview/'+f.name] for f in fields(RegistrationConfig)})
    node._regular_box_snapshot=None if model is None else dict(lifecycle=node._multiview_lifecycle_token(),observation=obs,result=rb.BoxInferenceResult(True,'REGULAR_BOX_INFERENCE_QUALIFIED',model,{}))
    node.gripper_geometry=m.GripperGeometry(cfg['gripper_geometry/max_inner_gap_m'],cfg['gripper_geometry/width_safety_margin_per_side_m'],np.array(cfg['gripper_geometry/finger_box_xyz_m']),np.array(cfg['gripper_geometry/palm_box_xyz_m']),cfg['tabletop_geometry_candidates/min_finger_support_clearance_m'])
    node.gripper_physical_open_width_m=params['/gripper/open_position_m'];node.gripper_tool_jaw_axis=cfg['gripper_geometry/tool_jaw_axis'];node.gripper_tool_finger_length_axis=cfg['gripper_geometry/tool_finger_length_axis']
    node.opening_fit_clearance_each_side_m=cfg['gripper_geometry/opening_fit_clearance_each_side_m'];node.candidate_max_final_approach_lateral_m=cfg['candidate_max_final_approach_lateral_m']
    node._geometry_robot_description=params['/robot_description'];node.grasp_config={k[len('/grasp/'):]:v for k,v in params.items() if k.startswith('/grasp/')}
    node.tabletop_geometry_config=TabletopGeometryConfig(**{f.name:(cfg['tabletop_geometry_candidates/'+f.name] if 'tabletop_geometry_candidates/'+f.name in cfg else cfg['gripper_geometry/'+f.name]) for f in fields(TabletopGeometryConfig) if 'tabletop_geometry_candidates/'+f.name in cfg or 'gripper_geometry/'+f.name in cfg})
    ticket=NS(request_id=d['request_id'],generation=d['generation'],target_epoch=d['target_epoch'])
    prepared=NS(geometry=g,stamp=stamp,snapshot=snapshot,target_observation=obs,ticket=ticket,near_field=True,model_choice='unknown_tabletop',near_field_phase_id=node._near_field_phase_id,near_field_phase_deadline_sec=node._near_field_phase_deadline_sec,refinement_binding=None)
    return node,prepared,receipt_refs

def trial(label,d,params,model,s,row,codec):
    rec=dict(label=label,codec=codec,track_id=s['tracking']['track_id'],variant_index=s['variant_index'],source_index=s['source_index'],lineage=s['lineage_binding'],steps=[],wire_calls=[])
    node,p,receipts=context(label,d,params,model);rec['surface_refs']=receipts
    seq=m.Grasp6DSequence(**{t['stage']:m.make_pose_stamped(t['frame_id'],t['position_m'],t['quaternion_xyzw'],stamp=p.stamp) for t in s['execution_sequence']['stages']})
    T=m.pose_matrix(seq.grasp);gd=row['analytical_result'];gate=m.CandidateGateResult(**{f.name:gd[f.name] for f in fields(m.CandidateGateResult)})
    cand=m.NormalizedPlanningCandidate(candidate_source=row['candidate_source'],source_index=s['source_index'],variant_index=s['variant_index'],source_lineage=tuple(s['source_lineage']),
        contact_center_base=np.array(row['contact_center_base_m']),T_base_tool0=T,insertion_axis_base=T[:3,2],jaw_axis_base=T[:3,1],required_open_width_m=row['required_open_width_m'],
        model_width_m=None,model_score=None,source_local_score=row['source_local_score'],common_physical_cost=s['pre_moveit_score'],geometry_gate=gate,grasp_sequence=seq,payload=None,audit={})
    geometry=m.geometry_estimate_to_message(p.geometry,snapshot=p.snapshot,stamp=p.stamp,label='')
    plan=m.build_rich_plan(cand,geometry,geometry.header,'unknown_tabletop');rec['steps'].append('original_build_rich_plan')
    stable=NS(center_base_xyz=cand.contact_center_base,required_open_width_m=cand.required_open_width_m,candidate_source=cand.candidate_source)
    runtime=dict(prepared=p,scored_candidate=NS(stable_candidate=stable,payload=cand),sequence=seq,grasp_pose=seq.grasp,adaptive_stage_profile=NS(**s['adaptive_stage_profile']))
    assert node._apply_registration_evidence_to_plan(plan,p.target_observation)
    assert abs(plan.refinement_translation_m-d['multiview_surface']['latest_registration']['translation_m'])<1e-12
    plan.diagnostic=m.CONTACT_EXECUTION_PLAN;rec['steps'].append('original_apply_registration')
    encoder=old_wire.encode_contact_evidence_wire if codec=='original' else new_wire.encode_contact_evidence_wire
    def observed(raw):
        data=raw.encode('utf8');index=len(rec['wire_calls']);name='%s_t%d_v%d_%s_%d'%(label,rec['track_id'],rec['variant_index'],codec,index)
        path=O/(name+'.canonical.json');path.write_bytes(data)
        call=dict(canonical=ref(path),raw_bytes=len(data));rec['wire_calls'].append(call)
        encoded=encoder(raw);call['encoded_chars']=len(encoded);call['wire_version']=json.loads(encoded).get('wire_schema_version')
        assert new_wire.decode_contact_evidence_wire(encoded)==raw
        call['exact_decode']=True;wire_path=O/(name+'.wire.json');wire_path.write_text(encoded);call['wire']=ref(wire_path)
        return encoded
    saved=ce.encode_contact_evidence_wire;ce.encode_contact_evidence_wire=observed
    try:
        node._prepare_final_registered_contact_plan(plan,p,runtime)
        rec['steps'].append('original_prepare_final_registered_contact_plan')
        decoded=ce.decode_contact_evidence(plan,required=True);rec['decoded_geometry_schema']=decoded['schema_version']
        rec['steps'].append('original_contact_schema_pose_opening_source_and_enclosure_decode')
    except Exception as exc:
        rec['exception']=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    finally:
        ce.encode_contact_evidence_wire=saved
        rec['runtime']={k:plain(v) for k,v in runtime.items() if k.startswith('final_') or k=='registration_support_lift_m'}
    return rec

report=dict(schema=1,kind='offline_original_candidate_geometry_codec_comparison',storage_binding=binding,
    release=ref(release_path),script=ref(__file__),source_bindings=source_refs,mode_source=ref(mode_path),
    codec_current=ref(Path(new_wire.__file__)),declared_candidates={},trials=[],limits=dict(wire_chars=65536,decoded_bytes=4*1024*1024),
    limitations=['No ROS/service/device or action calls. No new live identity, currentness, path, or grip authority.',
        'Only candidate rows retaining matching request/source/track/variant are reconstructed; missing overwritten rows are reported.',
        'Snapshot quality/label absent from numerical audit use producer diagnostic defaults; these do not enter the replayed geometric validation.',
        'R2 selected saved row may contain downstream mutations; a reconstruction mismatch is not a historical runtime failure.',
        'Comparison stops at original final contact geometry and decode; no strict MoveIt or action acceptance is simulated.'])
for label,path in AUDITS.items():
    d=json.loads(path.read_bytes());params_path=STORES[label]/'startup_configuration.json';params=json.loads(params_path.read_bytes())['parameters'];model=original_model(d)
    report[label]=dict(audit=ref(path),parameters=ref(params_path),model_sha256=model.model_sha256 if model is not None else None)
    selected=[s for s in d['stable_evaluations'] if s['endpoint_ik_search_probe'].get('status')] if label=='r3' else [d['selected']]
    missing=[];matched=[]
    for s in selected:
        rows=[r for r in d['rows'] if r.get('candidate_source')==s['candidate_source'] and r.get('tracking',{}).get('track_id')==s['tracking']['track_id']
            and r.get('lineage_binding',{}).get('evaluation_variant_index')==s['variant_index']
            and r.get('lineage_binding',{}).get('evaluation_request_id')==s['lineage_binding']['evaluation_request_id']]
        pair=dict(track_id=s['tracking']['track_id'],variant_index=s['variant_index'])
        if len(rows)!=1:missing.append(dict(pair,matching_rows=len(rows)));continue
        row=rows[0];assert row['lineage_binding']==s['lineage_binding'];matched.append(pair)
        for codec in ('original','candidate'):
            result=trial(label,d,params,model,s,row,codec);report['trials'].append(result)
            print(label,pair,codec,result['steps'][-1],result.get('exception',{}).get('message','OK'),flush=True)
    report['declared_candidates'][label]=dict(recorded_checked_count=d['moveit_selection']['checked_count'],endpoint_probe_count=len(selected),strict_row_bound=matched,unavailable=missing)
write(O/'comparison.json',report);storage.validate(O,expected=binding)
print(str(O/'comparison.json'),sha(O/'comparison.json'))
