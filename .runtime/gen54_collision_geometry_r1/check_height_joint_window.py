#!/usr/bin/python3
"""Finite support-normal placement search inside unchanged measured margin."""
from check_registered_ik_curve import *
from alicia_flexible_grasp.grasp import gripper_geometry as gg
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
from alicia_flexible_grasp.grasp.contact_height_placement import contact_height_window_proposals
FIXED_RESERVE=len(sys.argv)>1 and sys.argv[1]=='fixed_reserve'
ACTUAL_API=len(sys.argv)>1 and sys.argv[1]=='actual_api'

def main():
    start=time.perf_counter();cpu=time.process_time()
    inp=OUT/'registered_ik_continuous_all_existing.json';ibytes=inp.read_bytes();curves=json.loads(ibytes)
    mats=json.loads((OUT/'registered_materialized_geometry.json').read_bytes())
    ref=curves['original_receipt_reference'];case=json.loads(gzip.decompress((Path(ref['store_root'])/ref['relative_path']).read_bytes()))
    fk=guard.SerialUrdfFk(case['model']['xml'],case['checked_curve']['joint_names'])
    s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in case['scene'].items()})
    g=GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in case['config']['evaluated_gripper'].items()})
    bias=np.array(case['following_sample']['sdk_positions_rad'])-np.array(case['following_sample']['accepted_positions_rad'])
    opening=case['opening_m'];limit=case['config']['grasp']['handeye_translation_max_error_m']
    robot=Path(guard.__file__).parent;env=dict(guard.__dict__)
    terminal=extract(robot/'contact_sequence_precheck.py','contact_curve_terminal_collision',env)
    def endpoint(q):
        T=fk(q)
        a=gg._check_boxes(T,g,opening,'y','z',s.normal,s.offset,s.center,s.rotation,s.size,False,.0005)
        return dict(ok=a[0],minimum_support_clearance_m=a[1],reason=a[2])
    rows=[]
    for old in curves['rows']:
        if not old['ik_complete']:continue
        row=next(r for r in mats['rows']if(r['source_index'],r['variant_index'])==(old['source_index'],old['variant_index']))
        T=np.array(row['final_matrices']['grasp']);seed=np.array(old['new_offline_nominal_curve'][-1]['positions'])
        interval=next((lo,hi)for lo,hi in row['final_height_margin_actual_opening']['allowed_normal_translation_intervals_m']if lo<=0<=hi)
        upper=interval[1]-limit-1e-5
        result={k:row[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','tilt_polarity','final_contact_band_extent_m']}
        result.update(original_allowed_height_interval_m=interval,unchanged_evidence_limit_m=limit,
            tested_maximum_upshift_m=upper,exact_upper_margin_reserve_m=1e-5)
        def evaluate(delta):
            goal=T.copy();goal[:3,3]+=delta*s.normal;q,ik=solve(fk,goal,seed)
            if not ik['ok']:return dict(ik=ik,all_endpoints_ok=False)
            nominal,command=endpoint(q),endpoint(q+bias)
            return dict(ik=ik,nominal=nominal,command=command,all_endpoints_ok=bool(nominal['ok']and command['ok']),q=q)
        if ACTUAL_API:
            proposals=contact_height_window_proposals(translation_evidence_limit_m=limit,
                upper_interior_reserve_m=gg.GRIPPER_CONTRACT_TOLERANCE_M,
                gripper=g,actual_T_base_tool0=T,planned_T_base_tool0=T,contact_center_base=s.center,
                contact_height_axis_base=T[:3,2],contact_height_bounds_m=row['final_contact_bounds_m'],
                minimum_contact_overlap_m=.002,support_normal_base=s.normal,support_offset_m=s.offset,
                opening_width_m=g.max_inner_gap_m)
            result['actual_production_proposals']=[dict(index=i,T_base_tool0=tr,audit=au)for i,(tr,au)in enumerate(proposals)]
            added=[(i,tr,au)for i,(tr,au)in enumerate(proposals)if au['policy']=='bounded_upper_contact_height_window_interior']
            if not added:
                rows.append(result);continue
            assert len(proposals)<=4 and len(added)==1
            index,tr,au=added[0];delta=float(au['normal_translation_m'])
            result.update(selected_upshift_m=delta,actual_production_proposal_index=index,
                actual_production_proposal_audit=au,actual_production_selected_pose=tr)
            direct=evaluate(delta);result['actual_production_endpoint']=direct
            if not direct['all_endpoints_ok']:
                rows.append(result);continue
        else:
            high=evaluate(upper);result['upper_endpoint']=high
            if upper<=0 or not high['all_endpoints_ok']:
                rows.append(result);continue
            lo,hi=0.,upper
            for _ in range(28):
                mid=(lo+hi)/2
                if evaluate(mid)['all_endpoints_ok']:hi=mid
                else:lo=mid
            delta=(interval[1]-limit-.0005) if FIXED_RESERVE else (hi+upper)/2
            result.update(endpoint_clear_transition_bracket_m=[lo,hi],selected_upshift_m=delta,
                monotonicity_outside_tested_bracket_claimed=False)
        if FIXED_RESERVE:
            result['placement_reserve_m']=.0005
            result['placement_selection']='upper_original_interval_minus_unchanged_evidence_limit_minus_original_placement_reserve'
        Ts={k:np.array(v)for k,v in row['final_matrices'].items()}
        for tt in Ts.values():tt[:3,3]+=delta*s.normal
        tt=Ts['grasp'];bounds=row['final_contact_bounds_m']
        if ACTUAL_API:np.testing.assert_allclose(tt,result['actual_production_selected_pose'],atol=1e-14,rtol=0)
        margin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,gripper=g,actual_T_base_tool0=tt,planned_T_base_tool0=tt,
            contact_center_base=s.center,contact_height_axis_base=tt[:3,2],contact_height_bounds_m=bounds,
            minimum_contact_overlap_m=.002,support_normal_base=s.normal,support_offset_m=s.offset,opening_width_m=opening)
        physical=gg._evaluate_physical_candidate(gripper=g,candidate_center_base=s.center,candidate_tool0_base=tt[:3,3],R_base_tool=tt[:3,:3],
            required_width_m=row['final_reference_evidence']['measured_width_m']+.001,obb_center_base=s.center,R_base_obb=s.rotation,
            obb_size_xyz_m=s.size,support_normal_base=s.normal,support_offset_m=s.offset,pregrasp_T_base_tool=Ts['pregrasp'],
            approach_T_base_tool=Ts['approach'],grasp_T_base_tool=tt,lift_T_base_tool=Ts['lift'],opening_fit_clearance_each_side_m=.0005,
            contact_height_bounds_m=bounds,contact_height_axis_base_override=tt[:3,2],minimum_contact_patch_overlap_m=.002)
        result.update(final_height_margin=margin,final_physical_candidate=physical.__dict__,final_matrices=Ts)
        if not margin['ok']or not physical.ok:rows.append(result);continue
        path=RobotTrajectory();path.joint_trajectory.joint_names=list(fk.names);ik=[]
        for i,p in enumerate(old['new_offline_nominal_curve']):
            goal=fk(p['positions']);goal[:3,3]+=delta*s.normal;q,check=solve(fk,goal,p['positions']);ik.append(check)
            point=JointTrajectoryPoint();point.positions=q.tolist();point.velocities=p['velocities'];point.accelerations=p['accelerations']
            ns=p['time_from_start_ns'];point.time_from_start=Duration(ns//1000000000,ns%1000000000);path.joint_trajectory.points.append(point)
        result['ik_waypoints']=ik;result['curves']={};result['nominal_curve_positions_rad']=[p.positions for p in path.joint_trajectory.points]
        for kind,offset in [('nominal',np.zeros(6)),('raw_command',bias),('conditional_frozen_bias_encoder',np.zeros(6))]:
            plan=deepcopy(path)
            for pp in plan.joint_trajectory.points:pp.positions=(np.array(pp.positions)+offset).tolist()
            checks={}
            try:terminal(plan,fk,s,g,opening);checks['terminal_ok']=True
            except guard.ObservationPathError as exc:checks.update(terminal_ok=False,terminal_reason=str(exc))
            hold=deepcopy(plan.joint_trajectory.points[0])
            try:checks.update(continuous=guard.validate_observation_trajectory(plan,s,fk,g,opening,hold),continuous_ok=True)
            except guard.ObservationPathError as exc:checks.update(continuous_ok=False,continuous_reason=str(exc),sample=getattr(exc,'contact_replay_sample',None))
            result['curves'][kind]=checks
        result['both_nominal_and_command_continuous_pass']=all(r['continuous_ok']for r in result['curves'].values())
        rows.append(result)
        print(json.dumps({k:result[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','selected_upshift_m','both_nominal_and_command_continuous_pass']}),flush=True)
    report=dict(kind='GEN54_finite_height_placement_inside_original_evidence_limit',diagnostic_only=True,execution_authorized=False,
        physical_grip_verified=False,source_sha256=sha(ibytes),original_receipt_reference=ref,opening_m=opening,
        bias_rad=bias,unchanged_evidence_limit_m=limit,rows=rows,guard_denied_attempts=attempts,
        tested_existing_candidates=len(rows),valid_both_continuous_count=sum(r.get('both_nominal_and_command_continuous_pass',False)for r in rows),
        actual_feedback_or_controller_hold_claimed=False,whole_arm_collision_checked=False,
        all_possible_IK_branches_exhausted=False,elapsed_wall_sec=time.perf_counter()-start,elapsed_cpu_sec=time.process_time()-cpu)
    if ACTUAL_API:
        report.update(actual_production_height_api_called=True,production_height_api_sha256=sha(Path(sys.modules[contact_height_window_proposals.__module__].__file__).read_bytes()),
            producer_config_opening_m=g.max_inner_gap_m,strict_recorded_opening_m=opening)
    p=OUT/('height_joint_window_actual_api.json'if ACTUAL_API else 'height_joint_window_fixed_reserve.json'if FIXED_RESERVE else 'height_joint_window.json');p.write_text(json.dumps(report,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()),'PASS',report['valid_both_continuous_count'],flush=True)
if __name__=='__main__':main()
