#!/usr/bin/python3
"""Current frozen families: unchanged model/contact gates and joint endpoints."""
from analyze_receipts import *
from tf.transformations import quaternion_from_matrix
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
from alicia_flexible_grasp.grasp.contact_height_placement import contact_height_window_proposals,place_contact_height
from alicia_flexible_grasp.vision.regular_box_inference import RegularBoxInference

ikenv=dict(globals())
extract(W/'.runtime/gen54_collision_geometry_r1/check_registered_ik_curve.py',{'rotlog','error','jacobian','solve'},ikenv)
solve=ikenv['solve'];rotlog=ikenv['rotlog']

def main():
    started=time.perf_counter();cpu=time.process_time()
    ip=OUT/'immutable_receipts_geometry_r1.json';ir=json.loads(ip.read_bytes());a=json.loads(Path(ir['audit_path']).read_bytes())
    receipts=[load_ref(r['receipt_reference'])for r in ir['rows']]
    base=receipts[0];e=decode_evidence(base['plan_data']['contact_geometry_evidence'])
    fk=guard.SerialUrdfFk(base['model']['xml'],base['checked_curve']['joint_names'])
    s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in base['scene'].items()})
    g=gg.GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in base['config']['evaluated_gripper'].items()})
    model=RegularBoxInference.from_evidence_dict(e['box_model_evidence'])
    center=np.array(e['contact_center_base']);assert np.allclose(center,model.center_base,rtol=0,atol=1e-14)
    surface=load_ref(ir['surface_reference']);points=np.array(surface['points_base'])
    bias=np.array(base['following_sample']['sdk_positions_rad'])-np.array(base['following_sample']['accepted_positions_rad'])
    limit=base['config']['grasp']['handeye_translation_max_error_m'];opening=base['opening_m']
    reg=np.array(a['multiview_surface']['latest_registration']['snapshot_to_reference_transform'])
    all_seeds=[]
    # These are archived measured/solver branches, never new online IK calls.
    for d in receipts:
        b=np.array(d['following_sample']['sdk_positions_rad'])-np.array(d['following_sample']['accepted_positions_rad'])
        all_seeds.append(np.array(d['checked_curve']['points'][-1]['positions'])-b)
    for r in a['stable_evaluations']:
        for st in (r.get('endpoint_ik_search_probe')or{}).get('stages',[]):
            q=(st.get('joint_solution')or{}).get('position_rad',[])
            if len(q)>=6:all_seeds.append(np.array(q[:6]))
    # The recorded 180-degree-flip families need the legal periodic Joint6
    # representation. This is a finite seed transform, not a new angle grid.
    seeds=[]
    for q in all_seeds:
        for shift in (0.,math.pi,-math.pi):
            trial=q.copy();trial[5]+=shift
            if np.all(trial>=fk.limits[:,0])and np.all(trial<=fk.limits[:,1])and not any(np.max(np.abs(trial-old))<1e-8 for old in seeds):seeds.append(trial)
    rows=[];seen=[];actual_base_matches=[]
    for idx,r in enumerate(a['stable_evaluations']):
        seq=r.get('execution_sequence')or{}
        if not seq.get('available'):continue
        original={st['stage']:pose(st['position_m']+st['quaternion_xyzw'])for st in seq['stages']}
        if any(max(np.max(np.abs(original[k]-prev[k]))for k in original)<1e-12 for prev in seen):continue
        seen.append(original)
        stages={k:reg@t for k,t in original.items()}
        clearances=[gg._check_boxes(t,g,.05,'y','z',s.normal,s.offset,s.center,s.rotation,s.size,True,.0005)[1]for t in stages.values()]
        lift=max(0.,.0035-min(clearances))
        for t in stages.values():t[:3,3]+=lift*s.normal
        T=stages['grasp']
        ev=gg.evaluate_inferred_box_contact(model,center,T[:3,1],T[:3,2],g,support_normal_base=model.support_normal_base,opening_fit_clearance_each_side_m=.0005)
        def kwargs(tt,op=.05):return dict(gripper=g,actual_T_base_tool0=tt,planned_T_base_tool0=tt,contact_center_base=center,
            contact_height_axis_base=tt[:3,2],contact_height_bounds_m=ev.contact_height_bounds_m,minimum_contact_overlap_m=.002,
            support_normal_base=s.normal,support_offset_m=s.offset,opening_width_m=op)
        margin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**kwargs(T)) if ev.ok else {'ok':False}
        recenter=None
        if ev.ok and not margin['ok']:
            placed,recenter=place_contact_height(translation_evidence_limit_m=limit,**kwargs(T))
            if placed is not None:
                shift=placed[:3,3]-T[:3,3]
                for t in stages.values():t[:3,3]+=shift
                T=stages['grasp'];margin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**kwargs(T))
        def physical(ss):
            tt=ss['grasp']
            return gg.evaluate_explicit_candidate(gripper=g,candidate_center_base=center,candidate_tool0_base=tt[:3,3],R_base_tool=tt[:3,:3],
                required_open_width_m=e['required_open_width_m'],target_points_base=points,obb_center_base=s.center,R_base_obb=s.rotation,obb_size_xyz_m=s.size,
                support_normal_base=s.normal,support_offset_m=s.offset,pregrasp_T_base_tool=ss['pregrasp'],approach_T_base_tool=ss['approach'],
                grasp_T_base_tool=tt,lift_T_base_tool=ss['lift'],opening_fit_clearance_each_side_m=.0005,
                contact_height_bounds_m=ev.contact_height_bounds_m,bilateral_surface_evidence=ev,contact_height_axis_base_override=tt[:3,2],minimum_contact_patch_overlap_m=.002)
        phys=physical(stages) if ev.ok else None
        row=dict(audit_row_index=idx,source_index=r['source_index'],source_variant_index=(r.get('lineage_binding')or{}).get('source_variant_index'),
            recheck_variant_index=r['variant_index'],track_id=(r.get('tracking')or{}).get('track_id'),tilt_deg=(r.get('adaptive_stage_profile')or{}).get('tilt_deg'),
            source_sequence=original,registered_sequence=stages,registration_support_lift_m=lift,final_height_recenter=recenter,
            inferred_contact_gate=ev.__dict__,original_height_margin=margin,original_physical_gate=None if phys is None else phys.__dict__)
        for d in receipts:
            if next(x for x in ir['rows']if x['plan_id']==d['binding']['plan_id'])['operation']!='final_registered_strict_sequence':continue
            gap=max(np.max(np.abs(stages[k]-pose(v)))for k,v in zip(('pregrasp','approach','grasp','lift'),d['plan_data']['poses_xyz_xyzw']))
            if gap<1e-8:actual_base_matches.append(dict(plan_id=d['binding']['plan_id'],audit_row_index=idx,maximum_4stage_matrix_difference=gap))
        if not(ev.ok and margin['ok']and phys.ok):rows.append(row);continue
        proposals=contact_height_window_proposals(translation_evidence_limit_m=limit,upper_interior_reserve_m=.0005,**kwargs(T))
        interval=next((lo,hi)for lo,hi in margin['allowed_normal_translation_intervals_m']if lo<=-limit and hi>=limit)
        row.update(allowed_delta_interval_with_original_evidence_m=[interval[0]+limit,interval[1]-limit],production_height_proposals=[dict(index=i,audit=au)for i,(tt,au)in enumerate(proposals)])
        def endpoint_at(delta,seed=None):
            tt=T.copy();tt[:3,3]+=delta*s.normal
            ordered=sorted(seeds,key=lambda q:np.linalg.norm(rotlog(tt[:3,:3]@fk(q)[:3,:3].T))+10*np.linalg.norm(tt[:3,3]-fk(q)[:3,3]))
            if seed is not None:ordered=[seed]+ordered
            attempts_ik=[];q=None
            for initial in ordered:
                trial,res=solve(fk,tt,initial);attempts_ik.append(res)
                if res['ok']:q=trial;break
            if q is None:return dict(ik_ok=False,ik_attempts=attempts_ik,delta_m=delta)
            qcmd=q+bias
            def check(qq):
                if np.any(qq<fk.limits[:,0])or np.any(qq>fk.limits[:,1]):return dict(ok=False,reason='joint limit')
                poseq=fk(qq);R=poseq[:3,:3];check=gg._check_boxes(poseq,g,opening,'y','z',s.normal,s.offset,s.center,s.rotation,s.size,False,.0005)
                bodies=[dict(body=name,overlap=gg._obb_overlap(c,R,sz,s.center,s.rotation,s.size),sat=sat(c,R,sz,s.center,s.rotation,s.size))for name,c,sz in gg._stage_boxes(poseq,g,opening,'y','z')]
                return dict(ok=check[0],reason=check[2],support_clearance_m=check[1],bodies=bodies,T_base_tool=poseq)
            nominal=check(q);command=check(qcmd)
            ss={k:x.copy()for k,x in stages.items()}
            for x in ss.values():x[:3,3]+=delta*s.normal
            ph=physical(ss);hm=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**kwargs(tt))
            return dict(delta_m=delta,ik_ok=True,ik_attempts=attempts_ik,nominal_joint_positions_rad=q,nominal=nominal,command=command,
                physical_gate=ph.__dict__,height_margin=hm,both_endpoints_ok=bool(nominal['ok']and command['ok']),
                all_existing_geometry_and_both_endpoints_ok=bool(ph.ok and hm['ok']and nominal['ok']and command['ok']))
        probes=[('base',0.)]+[('production_height_%d'%i,au['normal_translation_m'])for i,(_,au)in enumerate(proposals)]
        probes += [('legal_lower_interior',interval[0]+limit+1e-8),('legal_upper_interior',interval[1]-limit-1e-8)]
        row['endpoint_probes']=[];seed=None
        for label,delta in probes:
            out=endpoint_at(delta,seed);out['label']=label;row['endpoint_probes'].append(out)
            if out['ik_ok']:seed=np.array(out['nominal_joint_positions_rad'])
        row['finite_legal_joint_endpoint_passes']=sum(p.get('all_existing_geometry_and_both_endpoints_ok',False)for p in row['endpoint_probes'])
        # Only a diagnostic bracketing sample beyond the legal height window;
        # this cannot authorize a plan or prove global infeasibility.
        if not row['finite_legal_joint_endpoint_passes']:
            delta=interval[1]-limit+.003
            beyond=endpoint_at(delta,seed);beyond['outside_original_height_budget']=True;row['beyond_legal_upper_diagnostic']=beyond
        rows.append(row)
        print(json.dumps(dict(row=idx,track=row['track_id'],source=row['source_index'],variant=row['recheck_variant_index'],tilt=row['tilt_deg'],legal_height=row['allowed_delta_interval_with_original_evidence_m'],passes=row['finite_legal_joint_endpoint_passes'],probes=[(p['label'],p.get('both_endpoints_ok'),p.get('command',{}).get('reason'))for p in row['endpoint_probes']]),default=serial),flush=True)
    result=dict(kind='GEN54_actual_current_existing_family_height_and_dual_endpoint_diagnosis',diagnostic_only=True,execution_authorized=False,source_modified=False,
        input_path=str(ip),input_sha256=sha(ip.read_bytes()),audit_path=ir['audit_path'],audit_sha256=ir['audit_sha256'],receipt_references=[r['receipt_reference']for r in ir['rows']],
        model_sha256=model.model_sha256,bias_rad=bias,opening_m=opening,unchanged_normal_evidence_limit_m=limit,
        actual_base_4stage_reconstruction_matches=actual_base_matches,unique_existing_four_stage_family_count=len(rows),finite_seed_count=len(seeds),
        rows=rows,finite_legal_joint_endpoint_passes=sum(r.get('finite_legal_joint_endpoint_passes',0)for r in rows),
        full_continuous_path_verified=False,whole_arm_MoveIt_verified=False,all_IK_branches_exhausted=False,actual_future_bias_measured=False,
        global_infeasibility_claimed=False,guard_denied_attempts=attempts,elapsed_wall_sec=time.perf_counter()-started,elapsed_cpu_sec=time.process_time()-cpu)
    p=OUT/'existing_family_height_endpoints_r1.json';p.write_text(json.dumps(result,ensure_ascii=False,indent=2,default=serial)+'\n');print('OUTPUT',p,'SHA256',sha(p.read_bytes()),flush=True)
if __name__=='__main__':main()
