#!/usr/bin/python3
"""Independent provenance, fresh contact gates, and finite residual probes."""
from check_registered_ik_curve import *
from itertools import product
from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_flexible_grasp.grasp import gripper_geometry as gg
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
ACTUAL_API=len(sys.argv)>1 and sys.argv[1]=='actual_api'

def reference(ref):
    b=(Path(ref['store_root'])/ref['relative_path']).read_bytes();raw=gzip.decompress(b)
    assert sha(b)==ref['gzip_sha256']and sha(raw)==ref['object_sha256'];return json.loads(raw)
def surface(data):return FusedTargetSurface(TargetTrackIdentity(**data['identity']),np.array(data['points_base']),np.array(data['view_indices']),tuple(data['view_stamps_ns']),data['view_sources'])

def main():
    source=OUT/('height_joint_window_actual_api.json'if ACTUAL_API else 'height_joint_window_fixed_reserve.json');data=json.loads(source.read_bytes());case=reference(data['original_receipt_reference'])
    audit=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json')
    assert sha(audit.read_bytes())==audit.stem;a=json.loads(audit.read_bytes());geo=a['replay_geometry']
    refs=a['multiview_surface']['fused_scene_geometry']['surface_replay']['references'];sd=reference(refs['snapshot']);rd=reference(refs['reference'])
    ss=surface(sd);rs=surface(rd);reg=np.array(sd['snapshot_to_reference']);snormal=np.array(geo['support_normal_base'])
    assert np.max(np.abs(ss.points_base@reg[:3,:3].T+reg[:3,3]-rs.points_base))<1e-14
    fk=guard.SerialUrdfFk(case['model']['xml'],case['checked_curve']['joint_names'])
    sc=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in case['scene'].items()})
    g=GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in case['config']['evaluated_gripper'].items()})
    mats=json.loads((OUT/'registered_materialized_geometry.json').read_bytes())
    rawm=json.loads((OUT.parent/'gen54_geometry_pipeline_r1/materializer_probe_r3/result.json').read_bytes())['outputs'][1]['rows']
    bounded_path=OUT.parent/'gen54_geometry_pipeline_r1/candidate_bound_retention_r1/result.json'
    bounded_bytes=bounded_path.read_bytes();bounded=json.loads(bounded_bytes)['outputs'][0]['bounded_rows']
    limit=data['unchanged_evidence_limit_m'];bias=np.array(data['bias_rad']);opening=data['opening_m'];rows=[]
    def check(q):
        T=fk(q);v=gg._check_boxes(T,g,opening,'y','z',sc.normal,sc.offset,sc.center,sc.rotation,sc.size,False,.0005)
        return dict(ok=v[0],minimum_support_clearance_m=v[1],reason=v[2])
    for row in data['rows']:
        if not row.get('both_nominal_and_command_continuous_pass'):continue
        key=row['source_index'],row['variant_index'];old=next(r for r in mats['rows']if(r['source_index'],r['variant_index'])==key)
        raw=next(r for r in rawm if(r['source_index'],r['variant_index'])==key)
        matches=[dict(materialization_retention_rank_1based=i+1,source_index=r['source_index'],variant_index=r['variant_index'],
            four_stage_max_abs_matrix_error=max(np.max(np.abs(np.array(raw['stage_matrices'][stage])-np.array(r['stage_matrices'][stage])))for stage in raw['stage_matrices']))
            for i,r in enumerate(bounded)if all(np.allclose(raw['stage_matrices'][stage],r['stage_matrices'][stage],atol=1e-14,rtol=0)for stage in raw['stage_matrices'])]
        source_poses={k:np.array(v)for k,v in raw['stage_matrices'].items()}
        for T in source_poses.values():T[:3,3]+=np.array(old['final_source_placement_delta_m'])
        reconstructed={k:reg@T for k,T in source_poses.items()}
        prior_recenter=float((old.get('final_height_recenter')or{}).get('normal_translation_m',0.))
        delta=row['selected_upshift_m']
        for T in reconstructed.values():T[:3,3]+=(old['registration_support_lift_m']+prior_recenter+delta)*sc.normal
        max_error=max(np.max(np.abs(reconstructed[k]-np.array(row['final_matrices'][k])))for k in reconstructed)
        assert max_error<1e-14
        src=source_poses['grasp'];dst=np.array(row['final_matrices']['grasp'])
        se,sb=gg.evaluate_bilateral_surface_evidence_and_bounds(ss,np.array(geo['obb_center_base_m']),src[:3,1],src[:3,2],g,support_normal_base=np.array(sd['reference']['support_normal_base']))
        re,rb=gg.evaluate_bilateral_surface_evidence_and_bounds(rs,sc.center,dst[:3,1],dst[:3,2],g,support_normal_base=np.array(rd['reference']['support_normal_base']))
        common=dict(gripper=g,minimum_contact_overlap_m=.002,opening_width_m=opening)
        sm=evaluate_contact_height_margin(translation_evidence_limit_m=limit,actual_T_base_tool0=src,planned_T_base_tool0=src,
            contact_center_base=np.array(geo['obb_center_base_m']),contact_height_axis_base=src[:3,2],contact_height_bounds_m=sb,
            support_normal_base=snormal,support_offset_m=geo['support_offset_m'],**common)
        rm=evaluate_contact_height_margin(translation_evidence_limit_m=limit,actual_T_base_tool0=dst,planned_T_base_tool0=dst,
            contact_center_base=sc.center,contact_height_axis_base=dst[:3,2],contact_height_bounds_m=rb,
            support_normal_base=sc.normal,support_offset_m=sc.offset,**common)
        assert se.ok and re.ok and sm['ok']and rm['ok']
        assert np.allclose(rb,old['final_contact_bounds_m'],atol=1e-14,rtol=0)
        q=np.array(row['nominal_curve_positions_rad'][-1]);quantum=2*math.pi/4096
        residuals=[]
        for counts in [.5,1.]:
            checks=[]
            for signs in product((-1.,1.),repeat=6):
                dq=counts*quantum*np.array(signs);probe=check(q+dq);probe.update(signs=signs,residual_rad=dq)
                checks.append(probe)
            residuals.append(dict(counts_each_axis=counts,total_corners=len(checks),failed_corners=sum(not r['ok']for r in checks),
                first_failure=next((r for r in checks if not r['ok']),None),all_corners=checks))
        tube=[]
        for fraction in np.linspace(0.,1.,17):
            probe=check(q+fraction*bias);probe['bias_fraction']=float(fraction);tube.append(probe)
        total=float(a['multiview_surface']['latest_registration']['translation_m'])+old['registration_support_lift_m']+abs(prior_recenter)+abs(delta)
        rows.append(dict(source_index=key[0],variant_index=key[1],angle_deg=row['angle_deg'],tilt_deg=row['tilt_deg'],selected_upshift_m=delta,
            full_source_to_final_pose_reconstruction_max_abs_error=max_error,
            source_fresh_bilateral=se.__dict__,source_fresh_bounds_m=sb,source_height_margin=sm,
            reference_fresh_bilateral=re.__dict__,reference_fresh_bounds_m=rb,reference_height_margin=rm,
            actual_automatic_bounded_candidate_matches=matches,
            actual_first_strict_handoff_or_runtime_scored_order_verified=False,
            target_or_surface_modified=False,registration_original_translation_m=a['multiview_surface']['latest_registration']['translation_m'],
            registration_support_lift_m=old['registration_support_lift_m'],prior_final_recenter_m=prior_recenter,
            registration_plus_placement_displacement_m=total,original_config_registration_max_translation_m=.025,registration_bound_pass=total<=.025,
            residual_endpoint_probes=residuals,finite_bias_interpolation_endpoint_probes=tube,
            finite_probes_certify_continuous_uncertainty_tube=False,physical_following_verified=False))
    report=dict(kind='GEN54_height_pose_provenance_and_residual_counterexamples',diagnostic_only=True,execution_authorized=False,
        source_path=str(source),source_sha256=sha(source.read_bytes()),original_receipt_reference=data['original_receipt_reference'],
        automatic_bound_source_path=str(bounded_path),automatic_bound_source_sha256=sha(bounded_bytes),
        source_audit_sha256=audit.stem,surface_references=refs,all_original_point_coordinates_preserved=True,
        source_support_normal=snormal,source_measurement_support_normal=sd['reference']['support_normal_base'],reference_measurement_support_normal=rd['reference']['support_normal_base'],
        final_collision_source_support_normal_preserved=sc.normal,rows=rows,guard_denied_attempts=attempts)
    p=OUT/('actual_api_height_provenance_residuals.json'if ACTUAL_API else 'height_provenance_residuals.json');p.write_text(json.dumps(report,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
    for r in rows:print(json.dumps(dict(source=r['source_index'],variant=r['variant_index'],source_contact=r['source_fresh_bilateral']['ok'],ref_contact=r['reference_fresh_bilateral']['ok'],source_height=r['source_height_margin']['ok'],ref_height=r['reference_height_margin']['ok'],total_registration=r['registration_plus_placement_displacement_m'],residual_corner_failures=[(x['counts_each_axis'],x['failed_corners'])for x in r['residual_endpoint_probes']],intermediate_bias_failures=sum(not x['ok']for x in r['finite_bias_interpolation_endpoint_probes']))))
if __name__=='__main__':main()
