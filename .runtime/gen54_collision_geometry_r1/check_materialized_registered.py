#!/usr/bin/python3
"""Independent final registered checks of exact original-materializer variants."""
from analyze_original import *
from refine_local_yaw import read_ref,surface
from alicia_flexible_grasp.grasp.gripper_geometry import evaluate_bilateral_surface_evidence_and_bounds
from alicia_flexible_grasp.grasp.contact_height_placement import place_contact_height
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin

def geometry_kwargs(T,g,c,bounds,n,d,opening):
    return dict(gripper=g,actual_T_base_tool0=T,planned_T_base_tool0=T,contact_center_base=c,
        contact_height_axis_base=T[:3,2],contact_height_bounds_m=bounds,minimum_contact_overlap_m=.002,
        support_normal_base=n,support_offset_m=d,opening_width_m=opening)

def main():
    assert os.path.ismount('/media/zhuyupei/SanStand')
    start=time.perf_counter();cpu=time.process_time()
    pp=V/'gen54_geometry_pipeline_r1/materializer_probe_r3/result.json'
    raw=pp.read_bytes();assert sha(raw)=='3a1179a306573aedd74bc7af973b8baf24ee1d46ade0a8556d4e8f2b05653939'
    pr=json.loads(raw);assert pr['original_counts_verified']
    ap=E/'grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json'
    a=json.loads(ap.read_bytes());refs=a['multiview_surface']['fused_scene_geometry']['surface_replay']['references']
    sd=read_ref(refs['snapshot']);rd=read_ref(refs['reference']);fs=surface(sd);fr=surface(rd)
    reg=np.array(sd['snapshot_to_reference']);current=a['replay_geometry']
    c=np.array(current['obb_center_base_m']);n=np.array(current['support_normal_base']);off=current['support_offset_m']
    refns=np.array(sd['reference']['support_normal_base']);refnr=np.array(rd['reference']['support_normal_base'])
    rv=json.loads((V/'gen53_actual_handoff_monitor_r1/final_review_r1.json').read_bytes())
    case=read_ref(rv['strict_completed_deliveries'][0]['immutable_replay_reference'])
    s={k:np.array(v) if k in ('center','normal','rotation','size') else v for k,v in case['scene'].items()}
    g=GripperGeometry(**{k:np.array(v) if isinstance(v,list) else v for k,v in case['config']['evaluated_gripper'].items()})
    limit=case['config']['grasp']['handeye_translation_max_error_m']
    results=[]
    for record in pr['outputs'][1]['rows']:
        T=np.array(record['T_base_tool0']);stages={k:np.array(v) for k,v in record['stage_matrices'].items()}
        evidence,bounds=evaluate_bilateral_surface_evidence_and_bounds(fs,c,T[:3,1],T[:3,2],g,support_normal_base=refns)
        assert evidence.ok and np.allclose(bounds,record['contact_bounds_m'],atol=1e-14,rtol=0)
        placed,placement=place_contact_height(translation_evidence_limit_m=limit,**geometry_kwargs(T,g,c,bounds,n,off,.05))
        row={k:record[k] for k in ('source_index','variant_index','angle_deg','tilt_deg','tilt_polarity','overlap_m')}
        row.update(source_placement=placement,source_placement_ok=placed is not None)
        if placed is None:results.append(row);continue
        delta=placed[:3,3]-T[:3,3]
        for k,st in stages.items():
            st[:3,3]+=delta;stages[k]=reg@st
        # GEN53 preserves the source support plane while moving object/poses.
        # Restore .0035 m placement clearance only if registration consumed it.
        minimum=min(check(st,g,.05,s,True)['minimum_support_clearance_m'] for st in stages.values())
        support_lift=max(0.,.0035-minimum)
        for st in stages.values():st[:3,3]+=support_lift*s['normal']
        T=stages['grasp']
        fe,fb=evaluate_bilateral_surface_evidence_and_bounds(fr,s['center'],T[:3,1],T[:3,2],g,support_normal_base=refnr)
        margin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**geometry_kwargs(T,g,s['center'],fb,s['normal'],s['offset'],.05))
        recenter=None
        if not margin['ok']:
            placed,recenter=place_contact_height(translation_evidence_limit_m=limit,**geometry_kwargs(T,g,s['center'],fb,s['normal'],s['offset'],.05))
            if placed is not None:
                delta2=placed[:3,3]-T[:3,3]
                for st in stages.values():st[:3,3]+=delta2
                T=stages['grasp']
                margin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**geometry_kwargs(T,g,s['center'],fb,s['normal'],s['offset'],.05))
        actualmargin=evaluate_contact_height_margin(translation_evidence_limit_m=limit,**geometry_kwargs(T,g,s['center'],fb,s['normal'],s['offset'],case['opening_m']))
        checks={str(opening):{k:check(st,g,opening,s,False) for k,st in stages.items() if k!='lift'} for opening in [.049,case['opening_m'],.05]}
        projection=float(np.abs(s['rotation'].T@T[:3,1])@s['size'])
        pair=T[:3,3]+T[:3,:3]@ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        centeroffset=float(np.dot(s['center']-pair,T[:3,1]))
        gap=(case['opening_m']-.0012-projection)/2-abs(centeroffset)
        row.update(final_reference_evidence=fe.__dict__,final_contact_bounds_m=fb,final_contact_band_extent_m=fb[1]-fb[0],
            registration_support_lift_m=support_lift,final_height_recenter=recenter,final_height_margin=margin,
            final_height_margin_actual_opening=actualmargin,endpoint_cad_by_opening=checks,
            final_padded_jaw_gap_at_recorded_opening_m=gap,final_full_target_jaw_projection_m=projection,
            final_matrices=stages,final_source_placement_delta_m=delta,
            registered_original_geometry_gates_ok=bool(fe.ok and margin['ok'] and actualmargin['ok'] and all(ch['ok'] for ch in checks[str(case['opening_m'])].values())),
            IK_checked=False,full_joint_curve_checked=False,physical_grip_verified=False)
        results.append(row)
    result=dict(kind='GEN54_independent_registered_materializer_check',diagnostic_only=True,execution_authorized=False,
        upstream_path=str(pp),upstream_sha256=sha(raw),upstream_original_materializer_exact=True,
        checked_count=len(results),source_placement_pass_count=sum(r['source_placement_ok'] for r in results),
        registered_geometry_pass_count=sum(r.get('registered_original_geometry_gates_ok',False) for r in results),
        no_new_rich_plan_or_motion_issued=True,rows=results,elapsed_wall_sec=time.perf_counter()-start,elapsed_cpu_sec=time.process_time()-cpu)
    op=OUT/'registered_materialized_geometry.json';op.write_text(json.dumps(result,ensure_ascii=False,indent=2,default=jsonable)+'\n')
    print('OUTPUT',op,'SHA256',sha(op.read_bytes()),'PASS',result['registered_geometry_pass_count'],'/',len(results))
    for r in sorted(results,key=lambda x:x.get('final_contact_band_extent_m',0),reverse=True)[:6]:
        print(json.dumps({k:r.get(k) for k in ('source_index','variant_index','angle_deg','tilt_deg','tilt_polarity','final_contact_band_extent_m','final_padded_jaw_gap_at_recorded_opening_m','registered_original_geometry_gates_ok')}))
if __name__=='__main__':main()
