#!/usr/bin/python3
"""Read-only GEN53 FK/SAT diagnosis. Writes results only to SanStand."""
from pathlib import Path
import ast, gzip, hashlib, json, math, os, resource, sys, time
from types import SimpleNamespace as NS
import numpy as np

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
E=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
V=E/'ros_log/full_latest_gen41_restart_20261018T011222Z/verification'
OUT=V/'gen54_collision_geometry_r1'
sys.path[:0]=[str(W/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk, FrozenObservationScene, ObservationPathError
from alicia_flexible_grasp.grasp.gripper_geometry import (
    GripperGeometry, _stage_boxes, _obb_overlap, _box_corners, _check_boxes,
    _intended_finger_contact, ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M,
    ANALYTICAL_FINGER_BOX_PADDING_XYZ_M, _evaluate_physical_candidate)

def sha(b): return hashlib.sha256(b).hexdigest()
def jsonable(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError(type(x).__name__)
def sat(ca,ra,sa,cb,rb,sb):
    axes=[('finger_%d'%i,ra[:,i]) for i in range(3)]
    axes += [('target_%d'%i,rb[:,i]) for i in range(3)]
    for i in range(3):
        for j in range(3):
            axis=np.cross(ra[:,i],rb[:,j]);n=np.linalg.norm(axis)
            if n>1e-9:axes.append(('finger_%d_cross_target_%d'%(i,j),axis/n))
    rows=[]
    for name,a in axes:
        da=float(abs(np.dot(cb-ca,a)))
        rr=float(np.dot(sa/2,np.abs(ra.T@a))+np.dot(sb/2,np.abs(rb.T@a)))
        rows.append(dict(axis=name,axis_base=a,overlap_m=rr-da))
    minimum=min(rows,key=lambda x:x['overlap_m'])
    return dict(overlap=all(r['overlap_m']>=-1e-9 for r in rows),minimum_axis=minimum,all_axes=rows)
def check(T,g,opening,s,allow):
    ok,clearance,reason=_check_boxes(T,g,opening,'y','z',s['normal'],s['offset'],s['center'],s['rotation'],s['size'],allow,0.0005)
    return dict(ok=ok,minimum_support_clearance_m=clearance,reason=reason)

def main():
    started=time.perf_counter();cpu=time.process_time()
    assert os.path.ismount('/media/zhuyupei/SanStand')
    OUT.mkdir(parents=True,exist_ok=True)
    review_path=V/'gen53_actual_handoff_monitor_r1/final_review_r1.json'
    review_bytes=review_path.read_bytes();assert sha(review_bytes)=='62c2396864cff7bcbfd1d7d620f6c2de6f6cf301ed096020edeef3bbe279a9ce'
    review=json.loads(review_bytes)
    audit_path=E/'grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json'
    audit_bytes=audit_path.read_bytes();assert sha(audit_bytes)==audit_path.stem
    audit=json.loads(audit_bytes)
    screen_source=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_sequence_precheck.py'
    screen_ast=next(n for n in ast.parse(screen_source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='contact_curve_terminal_collision')
    env=dict(globals());exec(compile(ast.Module(body=[screen_ast],type_ignores=[]),str(screen_source),'exec'),env)
    terminal_screen=env['contact_curve_terminal_collision']
    reg=np.array(audit['multiview_surface']['latest_registration']['snapshot_to_reference_transform'])
    points=np.array(audit['replay_geometry']['object_points_base_m'])@reg[:3,:3].T+reg[:3,3]
    results=[]
    for delivery in review['strict_completed_deliveries']:
        ref=delivery.get('immutable_replay_reference')
        if not ref:continue
        p=Path(ref['store_root'])/ref['relative_path'];blob=p.read_bytes();raw=gzip.decompress(blob)
        assert sha(blob)==ref['gzip_sha256'] and sha(raw)==ref['object_sha256']
        d=json.loads(raw)
        assert d['binding']['plan_id']==delivery['plan_id']
        for name,digest in d['config']['replay_source_sha256'].items():
            assert sha((W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'/name).read_bytes())==digest
        fk=SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names']);assert fk.model_sha256==d['model']['sha256']
        T=fk(d['checked_curve']['points'][-1]['positions']);rot=T[:3,:3];pos=T[:3,3]
        recorded=np.array(d['first_failed_sample']['T_base_tool0'])
        assert np.array_equal(T,recorded)
        vals=d['plan_data']['poses_xyz_xyzw'][2];goal=quaternion_matrix(vals[3:]);goal[:3,3]=vals[:3]
        s={k:np.array(v) if k in ('center','normal','rotation','size') else v for k,v in d['scene'].items()}
        evidence=json.loads(d['plan_data']['contact_geometry_evidence'])
        g=GripperGeometry(**{k:np.array(v) if isinstance(v,list) else v for k,v in d['config']['evaluated_gripper'].items()})
        curve=NS(joint_trajectory=NS(joint_names=d['checked_curve']['joint_names'],points=[NS(positions=p['positions'],time_from_start=NS(to_nsec=lambda p=p:p['time_from_start_ns'])) for p in d['checked_curve']['points']]))
        try:terminal_screen(curve,fk,FrozenObservationScene(**s),g,d['opening_m'])
        except ObservationPathError as exc:
            typed_rejection=dict(reason=str(exc),sample=exc.contact_replay_sample)
            assert 'nominal continuous geometry: '+str(exc)==d['failure']['message']
            for k,v in exc.contact_replay_sample.items():
                old=d['first_failed_sample'][k]
                if isinstance(v,(list,float)):assert np.allclose(v,old,atol=1e-15,rtol=0),k
                else:assert v==old,k
        else:raise AssertionError('original terminal unexpectedly accepted')
        opening=d['opening_m'];jaw=rot[:,1];pair=pos+rot@ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        local=rot.T@(s['center']-pair)
        projected=np.abs(rot.T@s['rotation'])@s['size']
        body_rows=[]
        for name,center,size in _stage_boxes(T,g,opening,'y','z'):
            ss=sat(center,rot,size,s['center'],s['rotation'],s['size'])
            assert ss['overlap']==_obb_overlap(center,rot,size,s['center'],s['rotation'],s['size'])
            rawsize=size-ANALYTICAL_FINGER_BOX_PADDING_XYZ_M if 'finger' in name else size
            cloud_local=(points-center)@rot
            rawmask=np.all(np.abs(cloud_local)<=rawsize/2,axis=1)
            padmask=np.all(np.abs(cloud_local)<=size/2,axis=1)
            r=dict(body=name,center_base_m=center,size_xyz_m=size,sat=ss,
                without_padding_diagnostic_sat=sat(center,rot,rawsize,s['center'],s['rotation'],s['size']),
                observed_points_inside_physical_aabb=int(rawmask.sum()),observed_points_inside_padded_aabb=int(padmask.sum()),
                support_clearance_m=float(np.min(_box_corners(center,rot,size)@s['normal']+s['offset'])))
            if 'finger' in name:
                side=1. if name=='left_finger' else -1.
                r.update(projected_jaw_penetration_physical_m=side*local[1]+projected[1]/2-opening/2,
                    projected_jaw_penetration_padded_m=side*local[1]+projected[1]/2-opening/2+0.0006,
                    candidate_allow_contact=_intended_finger_contact(name,center,pos,jaw,1,g.finger_size_xyz_m,
                        ANALYTICAL_FINGER_BOX_PADDING_XYZ_M,opening,.0005,s['center'],s['rotation'],s['size']))
            body_rows.append(r)
        arow=next(r for r in audit['stable_evaluations'] if (r.get('contact_goal_necessary_check') or {}).get('plan_id')==delivery['plan_id'])
        transforms=[]
        for vals in d['plan_data']['poses_xyz_xyzw']:
            x=quaternion_matrix(vals[3:]);x[:3,3]=vals[:3];transforms.append(x)
        physical=_evaluate_physical_candidate(gripper=g,candidate_center_base=s['center'],candidate_tool0_base=goal[:3,3],R_base_tool=goal[:3,:3],
            required_width_m=evidence['required_open_width_m'],obb_center_base=s['center'],R_base_obb=s['rotation'],obb_size_xyz_m=s['size'],
            support_normal_base=s['normal'],support_offset_m=s['offset'],pregrasp_T_base_tool=transforms[0],approach_T_base_tool=transforms[1],
            grasp_T_base_tool=transforms[2],lift_T_base_tool=transforms[3],opening_fit_clearance_each_side_m=evidence['opening_fit_clearance_each_side_m'],
            contact_height_bounds_m=evidence['contact_height_bounds_m'],contact_height_axis_base_override=goal[:3,2],minimum_contact_patch_overlap_m=.002)
        entry=dict(plan_id=delivery['plan_id'],receipt_path=str(p),receipt_object_sha256=sha(raw),source_index=arow['source_index'],variant_index=arow['variant_index'],
            opening_m=opening,opening_source=d['opening_source'],measured_contact_width_m=evidence['measured_contact_width_m'],required_open_width_m=evidence['required_open_width_m'],
            contact_height_bounds_m=evidence['contact_height_bounds_m'],local_contact_height_span_m=np.ptp(evidence['contact_height_bounds_m']),
            goal_position_error_m=float(np.linalg.norm(goal[:3,3]-pos)),goal_rotation_matrix_max_abs_error=float(np.max(np.abs(goal[:3,:3]-rot))),recorded_fk_exact_match=True,
            full_obb_jaw_projection_m=projected[1],full_obb_size_m=s['size'],full_obb_extent_tool_xyz_m=projected,
            jaw_angle_from_obb_short_axis_deg=float(np.degrees(np.arccos(np.clip(abs(np.dot(jaw,s['rotation'][:,1])),-1,1)))),
            jaw_angle_from_support_plane_deg=float(np.degrees(np.arcsin(np.clip(abs(np.dot(jaw,s['normal'])),-1,1)))),
            object_center_in_finger_pair_frame_m=local,
            object_jaw_interval_in_finger_pair_m=[local[1]-projected[1]/2,local[1]+projected[1]/2],
            frozen_observed_points=int(len(points)),body_results=body_rows,
            original_terminal_screen_exact_rejection=typed_rejection,original_full_physical_candidate_result=physical.__dict__,
            nominal_goal_actual_opening_no_contact=check(goal,g,opening,s,False),nominal_goal_actual_opening_allow_contact=check(goal,g,opening,s,True),
            nominal_goal_max_opening_no_contact=check(goal,g,.05,s,False),
            nominal_goal_evidence_required_opening_no_contact=check(goal,g,evidence['required_open_width_m'],s,False),
            nominal_goal_evidence_required_opening_allow_contact=check(goal,g,evidence['required_open_width_m'],s,True),
            first_reject_body=next(r['body'] for r in body_rows if r['sat']['overlap']),
            conservative_goal_necessary_check=arow.get('contact_goal_necessary_check'))
        assert entry['first_reject_body']==d['first_failed_sample']['body']
        results.append(entry)
    report=dict(kind='GEN54_original_GEN53_FK_SAT_diagnosis',diagnostic_only=True,execution_authorized=False,production_source_modified=False,
        source_review_path=str(review_path),source_review_sha256=sha(review_bytes),source_audit_path=str(audit_path),source_audit_sha256=sha(audit_bytes),
        point_cloud_transform='recorded snapshot_to_reference_transform',full_regression_repeated=False,
        cases=results,elapsed_wall_sec=time.perf_counter()-started,elapsed_cpu_sec=time.process_time()-cpu,
        peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    op=OUT/'original_cases_geometry.json';op.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=jsonable)+'\n')
    print('OUTPUT',op,'SHA256',sha(op.read_bytes()))
    for r in results:
        print(json.dumps({k:r[k] for k in ('plan_id','source_index','variant_index','opening_m','goal_position_error_m','full_obb_jaw_projection_m','jaw_angle_from_obb_short_axis_deg','object_center_in_finger_pair_frame_m','first_reject_body')},default=jsonable))
        for b in r['body_results'][:2]:
            print(json.dumps(dict(body=b['body'],sat=b['sat']['minimum_axis']['overlap_m'],rawsat=b['without_padding_diagnostic_sat']['minimum_axis']['overlap_m'],projpen=b['projected_jaw_penetration_padded_m'],observed_raw=b['observed_points_inside_physical_aabb'],observed_pad=b['observed_points_inside_padded_aabb'],allow=b['candidate_allow_contact']),default=jsonable))
    print('RESOURCE',json.dumps({k:report[k] for k in ('elapsed_wall_sec','elapsed_cpu_sec','peak_rss_kib')}))

if __name__=='__main__':main()
