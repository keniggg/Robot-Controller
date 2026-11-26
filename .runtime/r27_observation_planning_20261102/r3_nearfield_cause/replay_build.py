"""Read sealed numerical evidence through original pure precheck functions.

No ROS node, service, network or motion IO. A frozen context is diagnostic,
never evidence that a historical live ticket remains current.
"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  PYTHONDONTWRITEBYTECODE='1', ROS_MASTER_URI='http://127.0.0.1:1')
import sys
sys.dont_write_bytecode=True
from pathlib import Path
import hashlib, json, gzip, importlib.util, socket, threading, traceback
from copy import deepcopy
from dataclasses import fields
from types import SimpleNamespace as NS
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
P=B/'maintenance/r27_observation_planning_20261102/planar_target_attempt_20261104_r3/near_field_cause_review_r1'
sys.path[:0]=[str(W/'tools'),str(W/'src/alicia_grasp_modes/src'),str(W/'src/alicia_flexible_grasp_supervisor/src'),str(W/'devel/lib/python3/dist-packages'),'/opt/ros/noetic/lib/python3/dist-packages']
os.environ['ROS_PACKAGE_PATH']=str(W/'src')+':/opt/ros/noetic/share'
def forbidden(*a,**k):raise RuntimeError('OFFLINE_NETWORK_OR_ROS_IO_FORBIDDEN')
class OfflineSocket(socket.socket):
    def __new__(cls,*a,**k):forbidden()
socket.socket=OfflineSocket
import numpy as np
import rospy
for name in ('init_node','set_param','Publisher','Subscriber','Service','ServiceProxy','wait_for_service'):
    setattr(rospy,name,forbidden)
from experiment_storage import select
storage=select('ssd'); binding=storage.validate(P); P.mkdir(exist_ok=True,parents=True)
spec=importlib.util.spec_from_file_location('r3_offline_mode',W/'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py')
mode=importlib.util.module_from_spec(spec);spec.loader.exec_module(mode)
m=mode.original
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def plain(v):
    if isinstance(v,np.ndarray):return v.tolist()
    if isinstance(v,np.generic):return v.item()
    if isinstance(v,dict):return {str(k):plain(x) for k,x in v.items()}
    if isinstance(v,(tuple,list)):return [plain(x) for x in v]
    return v
def ref(p):return dict(path=str(p),sha256=sha(p))
def prepare(d,rec,cfg,params,g,identity,stamp,snapshot,selected,row,cand,seq,plan,model):
    from alicia_flexible_grasp.vision.fused_scene_geometry import _array_digest
    from alicia_flexible_grasp.vision.regular_box_inference import BoxInferenceResult
    from alicia_flexible_grasp.vision.multiview_surface import SurfaceView,FusedTargetSurface,RegistrationResult,RegistrationConfig
    from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import TabletopGeometryConfig
    node=object.__new__(mode.ModeAwareRemoteGrasp6DNode)
    node._mode_selection=dict(d['grasp_mode_selection']);node._observe_return_phase='observation_contact'
    node._stream_condition=threading.Condition(threading.RLock());node._geometry_state_lock=threading.RLock()
    node._stream_shutdown=threading.Event();node.streaming_enabled=True
    node._stream_generation=d['generation'];node._target_identity_generation=int(identity.track_id.split('-')[0][1:])
    node.target_instance_epoch=d['target_epoch'];node.near_field_planning_active=True
    node._near_field_phase_id=d['multiview_surface']['phase_id'];node._near_field_surface_phase_id=node._near_field_phase_id
    node._near_field_surface_generation=d['generation']
    node._near_field_phase_deadline_sec=d['observe_return']['reached_view']['deadline_ns']/1e9
    node.near_field_strategy=params['/grasp/near_field_strategy']
    node._execution_plan_validity_now_sec=lambda:d['snapshot_stamp_sec']
    receipts=d['multiview_surface']['fused_scene_geometry']['surface_replay']['references']
    data={};rec['surface_refs']={}
    for key,r in receipts.items():
        path=Path(r['store_root'])/r['relative_path'];buf=path.read_bytes();raw=gzip.decompress(buf)
        assert hashlib.sha256(buf).hexdigest()==r['gzip_sha256']
        assert hashlib.sha256(raw).hexdigest()==r['object_sha256']
        data[key]=json.loads(raw);rec['surface_refs'][key]=dict(path=str(path),sha256=r['gzip_sha256'],object_sha256=r['object_sha256'])
    f=data['reference'];r=f['reference']
    node._near_field_reference_view=SurfaceView(identity,r['stamp_ns'],np.array(r['points_base']),np.array(r['support_normal_base']),r['support_offset_m'],r['edge_clearance_px'])
    node._near_field_fused_surface=FusedTargetSurface(identity,np.array(f['points_base']),np.array(f['view_indices']),tuple(f['view_stamps_ns']),tuple(tuple(x) for x in f['view_sources']))
    raw_count=d['multiview_surface']['fused_scene_geometry']['current_raw_point_count'];raw_points=np.array(g.object_points_base[:raw_count])
    assert _array_digest(raw_points)==d['multiview_surface']['fused_scene_geometry']['current_raw_points_sha256'],'exact raw prefix hash differs'
    bbox=tuple(d['graspnet_input']['detected_bbox_xywh']);shape=tuple(d['graspnet_input']['input_depth_shape'])
    clearance=min(bbox[0],bbox[1],shape[1]-bbox[0]-bbox[2],shape[0]-bbox[1]-bbox[3])
    obs=m.TargetObservation(identity,d['snapshot_stamp_ns'],'base_link',raw_points,g.support_normal_base,g.support_offset_m,bbox,shape,clearance,'instance_mask','')
    node._latest_target_observation=obs
    reg=d['multiview_surface']['latest_registration'];result=RegistrationResult(reg['ok'],reg['code'],np.array(reg['snapshot_to_reference_transform']),reg['inlier_count'],reg['overlap_fraction'],reg['rmse_m'],reg['support_normal_angle_deg'],reg['support_plane_separation_m'],reg['translation_m'])
    node._latest_registration_evidence=m.RegistrationEvidence(identity,d['snapshot_stamp_ns'],result,reg['source_clipped'])
    node.multiview_registration_config=RegistrationConfig(**{f.name:cfg['multiview/'+f.name] for f in fields(RegistrationConfig)})
    node._regular_box_snapshot=None if model is None else dict(lifecycle=node._multiview_lifecycle_token(),observation=obs,result=BoxInferenceResult(True,'REGULAR_BOX_INFERENCE_QUALIFIED',model,{}))
    node.gripper_geometry=m.GripperGeometry(cfg['gripper_geometry/max_inner_gap_m'],cfg['gripper_geometry/width_safety_margin_per_side_m'],np.array(cfg['gripper_geometry/finger_box_xyz_m']),np.array(cfg['gripper_geometry/palm_box_xyz_m']),cfg['tabletop_geometry_candidates/min_finger_support_clearance_m'])
    node.gripper_physical_open_width_m=params['/gripper/open_position_m']
    node.gripper_tool_jaw_axis=cfg['gripper_geometry/tool_jaw_axis'];node.gripper_tool_finger_length_axis=cfg['gripper_geometry/tool_finger_length_axis']
    node.opening_fit_clearance_each_side_m=cfg['gripper_geometry/opening_fit_clearance_each_side_m']
    node.candidate_max_final_approach_lateral_m=cfg['candidate_max_final_approach_lateral_m']
    node._geometry_robot_description=params['/robot_description']
    node.grasp_config={k[len('/grasp/'):]:v for k,v in params.items() if k.startswith('/grasp/')}
    node.tabletop_geometry_config=TabletopGeometryConfig(**{f.name:(cfg['tabletop_geometry_candidates/'+f.name] if 'tabletop_geometry_candidates/'+f.name in cfg else cfg['gripper_geometry/'+f.name]) for f in fields(TabletopGeometryConfig) if 'tabletop_geometry_candidates/'+f.name in cfg or 'gripper_geometry/'+f.name in cfg})
    ticket=NS(request_id=d['request_id'],generation=d['generation'],target_epoch=d['target_epoch'])
    prepared=NS(geometry=g,stamp=stamp,snapshot=snapshot,target_observation=obs,ticket=ticket,near_field=True,model_choice='unknown_tabletop',near_field_phase_id=node._near_field_phase_id,near_field_phase_deadline_sec=node._near_field_phase_deadline_sec,refinement_binding=None)
    stable=NS(center_base_xyz=cand.contact_center_base,required_open_width_m=cand.required_open_width_m,candidate_source=cand.candidate_source)
    evaluated=NS(stable_candidate=stable,payload=cand)
    runtime=dict(prepared=prepared,scored_candidate=evaluated,sequence=seq,grasp_pose=seq.grasp,adaptive_stage_profile=NS(**selected['adaptive_stage_profile']))
    assert node._apply_registration_evidence_to_plan(plan,obs)
    assert abs(plan.refinement_translation_m-reg['translation_m'])<1e-12
    plan.diagnostic=m.CONTACT_EXECUTION_PLAN
    rec['steps'].append(dict(step='apply_registration_evidence_to_plan',passed=True,translation_m=plan.refinement_translation_m))
    try:
        node._prepare_final_registered_contact_plan(plan,prepared,runtime)
        rec['steps'].append(dict(step='prepare_final_registered_contact_plan',passed=True))
    finally:
        rec['runtime_after_prepare']={k:plain(v) for k,v in runtime.items() if k.startswith('final_') or k=='registration_support_lift_m'}
AUDITS={
'r3':B/'grasp_records/20261104T032730.948401Z_007a3063b8dd42359d3c4f57fda8126c/keyframes_audits/e2a117e688b07ac7551f0b2423e96e3ff586739fd43f4a154a2311716dfd3868.json',
'r2':B/'grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/keyframes_audits/2534015862c00333b567a1aba13f8395872f87746a48001bac4b90d6e56ff901.json'}
STORES={'r3':B/'ros_log/full_latest_r28_static_contract_manual_20261104_r1','r2':B/'ros_log/full_latest_r27_timing_manual_20261103_r1'}
report=dict(schema=1,kind='offline_original_precheck_reconstruction',execution_authorized=False,
    storage_binding=binding,source=ref(__file__),trials=[],limitations=[
    'ROS/network forbidden; snapshot quality fields not recorded in this audit use producer defaults and are not claimed original.',
    'Currentness is reconstructed only from recorded ticket and source identity, never live authorization.',
    'Original normalized candidate success-gate fields are copied from its recorded row; no new gate success invented.'])
for label,path in AUDITS.items():
    d=json.loads(path.read_text()); rec=dict(label=label,audit=ref(path),steps=[]);report['trials'].append(rec)
    try:
        params_path=STORES[label]/'startup_configuration.json';params=json.loads(params_path.read_text())['parameters'];rec['parameters']=ref(params_path)
        def frozen_param(name,default=None):
            if name in params:return deepcopy(params[name])
            prefix=name.rstrip('/')+'/'
            found={k[len(prefix):]:v for k,v in params.items() if k.startswith(prefix)}
            return found if found else default
        rospy.get_param=rospy.get_param_cached=frozen_param
        prefix='/grasp_6d/remote/'
        cfg={k[len(prefix):]:v for k,v in params.items() if k.startswith(prefix)}
        a=d['replay_geometry']; g=m.GeometryEstimate(True,'','',np.array(a['obb_center_base_m']),
            np.array(a['R_base_obb']),np.array(a['obb_size_xyz_m']),np.array(a['support_normal_base']),
            a['support_offset_m'],a['support_inlier_ratio'],np.array(a['object_points_base_m']),a['source_mode'])
        assert hashlib.sha256(np.ascontiguousarray(g.object_points_base).tobytes()).hexdigest()==a['object_points_sha256']
        identity=m.TargetTrackIdentity(d['target_epoch'],d['observe_return']['target_track_id'])
        ns=d['snapshot_stamp_ns'];stamp=rospy.Time(ns//10**9,ns%10**9)
        snapshot=NS(target_identity=identity,source_mode=g.source_mode,quality=None)
        selected=d['selected'] or next(s for s in d['stable_evaluations'] if s['endpoint_ik_search_probe'].get('status') and any(
            r.get('candidate_source')==s['candidate_source']
            and r.get('tracking',{}).get('track_id')==s['tracking']['track_id']
            and r.get('lineage_binding',{}).get('evaluation_variant_index')==s['variant_index'] for r in d['rows']))
        # Row keys are not unique by raw source/variant after symmetric expansion.
        row=next(r for r in d['rows'] if r.get('candidate_source')==selected['candidate_source']
            and r.get('tracking',{}).get('track_id')==selected['tracking']['track_id']
            and r.get('lineage_binding',{}).get('evaluation_variant_index')==selected['variant_index'])
        stages={s['stage']:m.make_pose_stamped(s['frame_id'],s['position_m'],s['quaternion_xyzw'],stamp=stamp)
                for s in selected['execution_sequence']['stages']}
        seq=m.Grasp6DSequence(**stages);T=m.pose_matrix(seq.grasp)
        gate_data=row['analytical_result'];gate=m.CandidateGateResult(**{f.name:gate_data[f.name] for f in fields(m.CandidateGateResult)})
        cand=m.NormalizedPlanningCandidate(candidate_source=row['candidate_source'],source_index=selected['source_index'],
            variant_index=selected['variant_index'],source_lineage=tuple(selected['source_lineage']),
            contact_center_base=np.array(row['contact_center_base_m']),T_base_tool0=T,
            insertion_axis_base=T[:3,2],jaw_axis_base=T[:3,1],required_open_width_m=row['required_open_width_m'],
            model_width_m=None,model_score=None,source_local_score=row['source_local_score'],
            common_physical_cost=selected['pre_moveit_score'],geometry_gate=gate,grasp_sequence=seq,payload=None,audit={})
        msg=m.geometry_estimate_to_message(g,snapshot=snapshot,stamp=stamp,label='')
        rec['steps'].append(dict(step='geometry_estimate_to_message',passed=True))
        plan=m.build_rich_plan(cand,msg,msg.header,'unknown_tabletop')
        rec['steps'].append(dict(step='build_rich_plan',passed=True,plan_id=plan.plan_id))
        rec['candidate']=dict(track_id=selected['tracking']['track_id'],variant_index=selected['variant_index'],
            source_index=selected['source_index'],execution_sequence=selected['execution_sequence'])
        # Reconstruct the exact immutable box model from the complete saved
        # source/qualification fields and require its original digest.
        infer=d['remote_diagnostics']['tabletop_geometry']['regular_box_inference']
        if infer['ok'] is not True:
            rec['steps'].append(dict(step='inferred_box_branch',passed=True,branch_executed=False,original_code=infer['code']))
            prepare(d,rec,cfg,params,g,identity,stamp,snapshot,selected,row,cand,seq,plan,None)
            continue
        q=infer['qualification'];iv=q['cuboid_rgb_interval']
        A=np.asarray(iv['nominal_axes_base']);n=np.asarray(iv['support_normal_base']);off=iv['support_offset_m'];size=infer['inferred_size_xyz_m']
        center=A[:,:2]@((np.asarray(iv['nominal_lower'])+np.asarray(iv['nominal_upper']))/2.)+n*(size[2]/2.-off)
        from alicia_flexible_grasp.vision import regular_box_inference as rb
        modeldata=dict(schema_version=3,kind=rb.KIND,assumption=rb.ASSUMPTION,center_base=center.tolist(),axes_base=A.tolist(),size_xyz_m=size,
            empirical_edge_uncertainty_m=iv['empirical_edge_uncertainty_m'],empirical_height_uncertainty_m=iv['empirical_height_uncertainty_m'],
            empirical_yaw_uncertainty_rad=iv['empirical_yaw_uncertainty_rad'],support_normal_base=n.tolist(),support_offset_m=off,
            source_center_base=center.tolist(),source_axes_base=A.tolist(),source_support_normal_base=n.tolist(),source_support_offset_m=off,
            registration_transform=np.eye(4).tolist(),qualification=q,
            source=dict(target_identity=infer['source_target_identity'],stamp_ns=ns,
                depth_sha256=iv['source_depth_sha256'],color_sha256=iv['source_color_sha256'],mask_sha256=iv['source_mask_sha256'],
                intrinsics_sha256=iv['intrinsics_sha256'],T_base_camera_sha256=iv['T_base_camera_sha256'],
                geometry_sha256=d['remote_diagnostics']['tabletop_geometry']['regular_box_planning_enclosure']['source_geometry_sha256']))
        digest=rb._hash(modeldata);rec['reconstructed_model_sha256']=digest;rec['original_model_sha256']=infer['model_sha256']
        assert digest==infer['model_sha256'],'reconstructed model differs from original hash'
        modeldata['model_sha256']=digest;model=rb.RegularBoxInference.from_evidence_dict(modeldata)
        rec['steps'].append(dict(step='original_box_model_exact_digest',passed=True))
        correction=np.asarray(d['multiview_surface']['latest_registration']['snapshot_to_reference_transform'])
        registered=rb.transform_inferred_box(model,correction)
        rec['steps'].append(dict(step='transform_inferred_box',passed=True,model_sha256=registered.model_sha256))
        from alicia_flexible_grasp.grasp import contact_evidence as ce
        from alicia_flexible_grasp.grasp import contact_evidence_wire as wire
        import zlib,base64
        original_encode=ce.encode_contact_evidence_wire
        def observed_encode(canonical):
            raw=canonical.encode('utf8');compressed=zlib.compress(raw,level=9)
            envelope=wire._canonical(dict(wire_schema_version=1,encoding='zlib+base64',
                raw_json_sha256=hashlib.sha256(raw).hexdigest(),raw_json_bytes=len(raw),
                payload_base64=base64.b64encode(compressed).decode('ascii')))
            canonical_path=P/('original_validated_contact_canonical_'+label+'_track%d_variant%d.json'%(selected['tracking']['track_id'],selected['variant_index']))
            assert not canonical_path.exists();canonical_path.write_bytes(raw)
            rec['wire_measurement']=dict(canonical=ref(canonical_path),raw_utf8_bytes=len(raw),compressed_bytes=len(compressed),
                envelope_chars=len(envelope),wire_max_chars=wire.WIRE_MAX_CHARS,legacy_max_chars=wire.LEGACY_MAX_CHARS,
                decoded_max_bytes=wire.DECODED_MAX_BYTES,original_encoder_called=True,original_encoder_bypassed=False)
            return original_encode(canonical)
        ce.encode_contact_evidence_wire=observed_encode
        try:prepare(d,rec,cfg,params,g,identity,stamp,snapshot,selected,row,cand,seq,plan,model)
        finally:ce.encode_contact_evidence_wire=original_encode
    except Exception as exc:
        rec['exception']=dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    print(label,[(s['step'],s['passed']) for s in rec['steps']],rec.get('exception',{}).get('message'),flush=True)
out=P/'original_precheck_probe_r5.json';out.write_text(json.dumps(plain(report),indent=2,ensure_ascii=False,allow_nan=False)+'\n');print(out,sha(out))
