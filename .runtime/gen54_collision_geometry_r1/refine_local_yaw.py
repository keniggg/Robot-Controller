#!/usr/bin/python3
"""Offline finite local branch counterexamples, with original frozen evidence."""
from analyze_original import *
from dataclasses import asdict
from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_flexible_grasp.robot.observation_path_guard import _axis_rotation
from alicia_flexible_grasp.grasp.gripper_geometry import evaluate_bilateral_surface_evidence_and_bounds
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import _plane_basis_x,_axis_angle_deg

def read_ref(ref):
    p=Path(ref['store_root'])/ref['relative_path']; b=p.read_bytes();r=gzip.decompress(b)
    assert sha(b)==ref['gzip_sha256'] and sha(r)==ref['object_sha256']
    return json.loads(r)
def surface(d):
    return FusedTargetSurface(TargetTrackIdentity(**d['identity']),np.array(d['points_base']),np.array(d['view_indices']),tuple(d['view_stamps_ns']),d['view_sources'])

def main():
    start=time.perf_counter();cpu=time.process_time()
    assert os.path.ismount('/media/zhuyupei/SanStand')
    audit_path=E/'grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json'
    a=json.loads(audit_path.read_bytes());refs=a['multiview_surface']['fused_scene_geometry']['surface_replay']['references']
    snap=read_ref(refs['snapshot']);refd=read_ref(refs['reference']);fs=surface(snap);fr=surface(refd)
    reg=np.array(snap['snapshot_to_reference']);assert np.allclose(fs.points_base@reg[:3,:3].T+reg[:3,3],fr.points_base,atol=1e-15,rtol=0)
    rv=json.loads((V/'gen53_actual_handoff_monitor_r1/final_review_r1.json').read_bytes())
    case=read_ref(rv['strict_completed_deliveries'][0]['immutable_replay_reference'])
    s={k:np.array(v) if k in ('center','normal','rotation','size') else v for k,v in case['scene'].items()}
    g=GripperGeometry(**{k:np.array(v) if isinstance(v,list) else v for k,v in case['config']['evaluated_gripper'].items()})
    current_n=np.array(a['replay_geometry']['support_normal_base']);c=np.array(a['replay_geometry']['obb_center_base_m'])
    reference_n=np.array(refd['reference']['support_normal_base'])
    vals=case['plan_data']['poses_xyz_xyzw'][2];orig=quaternion_matrix(vals[3:]);orig[:3,3]=vals[:3]
    source_orig=np.linalg.inv(reg)@orig
    basis=_plane_basis_x(current_n);by=np.cross(current_n,basis)
    original_angle=_axis_angle_deg(source_orig[:3,1],basis,by)
    original_poses=[]
    for vals in case['plan_data']['poses_xyz_xyzw']:
        T=quaternion_matrix(vals[3:]);T[:3,3]=vals[:3];original_poses.append(np.linalg.inv(reg)@T)
    def transformed(angle):
        Q=_axis_rotation(current_n,np.radians(angle-original_angle))
        Ts=[]
        for T in original_poses:
            v=T.copy();v[:3,:3]=Q@T[:3,:3];v[:3,3]=c+Q@(T[:3,3]-c);Ts.append(reg@v)
        return Ts
    def projection(angle):
        T=transformed(angle)[2]
        return float(np.abs(s['rotation'].T@T[:3,1])@s['size'])
    # Exact unchanged aperture bound: keep the full target between the two
    # padded inner planes. This is a sufficient all-heights separating axis.
    limiting_width=case['opening_m']-ANALYTICAL_FINGER_BOX_PADDING_XYZ_M[1]
    lo,hi=65.,70.
    for _ in range(48):
        mid=(lo+hi)/2
        if projection(mid)<limiting_width:lo=mid
        else:hi=mid
    aperture_boundary=(lo+hi)/2
    cache={}
    def evaluate(angle):
        if angle in cache:return cache[angle]
        ts=transformed(angle);T=ts[2];source=np.linalg.inv(reg)@T
        proposal,pbounds=evaluate_bilateral_surface_evidence_and_bounds(fs,c,source[:3,1],-current_n,g,support_normal_base=current_n)
        ev,bounds=evaluate_bilateral_surface_evidence_and_bounds(fr,s['center'],T[:3,1],T[:3,2],g,support_normal_base=reference_n)
        margin=None
        if bounds is not None:
            margin=evaluate_contact_height_margin(translation_evidence_limit_m=case['config']['grasp']['handeye_translation_max_error_m'],
                gripper=g,actual_T_base_tool0=T,planned_T_base_tool0=T,contact_center_base=s['center'],contact_height_axis_base=T[:3,2],
                contact_height_bounds_m=bounds,minimum_contact_overlap_m=.002,support_normal_base=s['normal'],support_offset_m=s['offset'],opening_width_m=case['opening_m'])
        checks=[check(tt,g,case['opening_m'],s,False) for tt in ts[:3]]
        # Width remains invariant through this original constant-orientation
        # approach-to-grasp segment because it translates along tool Z.
        jaw_displacement=float(abs(np.dot(ts[1][:3,3]-T[:3,3],T[:3,1])))
        pair=T[:3,3]+T[:3,:3]@ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        offset=float(np.dot(s['center']-pair,T[:3,1]))
        gap=(limiting_width-projection(angle))/2-abs(offset)
        r=dict(angle_deg=angle,yaw_delta_deg=angle-original_angle,full_obb_jaw_projection_m=projection(angle),
            opening_m=case['opening_m'],padded_jaw_separation_margin_m=gap,proposal_evidence=asdict(proposal),proposal_bounds_m=pbounds,
            final_evidence=asdict(ev),final_bounds_m=bounds,final_band_extent_m=(None if bounds is None else bounds[1]-bounds[0]),
            final_contact_height_margin=margin,preclose_endpoint_cad=checks,
            approach_descent_jaw_displacement_m=jaw_displacement,
            full_target_between_padded_jaws_for_entire_straight_descent=bool(gap>0 and jaw_displacement<1e-12),
            counterfactual_poses_base_tool0=ts,
            all_tested_geometry_gates_ok=bool(proposal.ok and ev.ok and margin and margin['ok'] and all(x['ok'] for x in checks) and gap>0 and jaw_displacement<1e-12),
            IK_checked=False,full_joint_curve_checked=False,motion_authorized=False)
        cache[angle]=r;return r
    # These finite diagnostics bracket original adjacent evidence directions;
    # they do not add any runtime global angle grid or establish continuity of
    # discontinuous point-count gates between untested yaw values.
    angles=[65.,66.,67.,67.25,67.5,67.75,68.,68.25,68.5,68.75,69.,69.1,aperture_boundary-1e-6,aperture_boundary,69.5,70.]
    rows=[evaluate(x) for x in angles]
    baseline=evaluate(original_angle)
    original_evidence=json.loads(case['plan_data']['contact_geometry_evidence'])
    assert np.allclose(baseline['final_bounds_m'],original_evidence['contact_height_bounds_m'],rtol=0,atol=1e-14)
    assert abs(baseline['final_evidence']['measured_width_m']-original_evidence['measured_contact_width_m'])<1e-14
    report=dict(kind='GEN54_frozen_local_yaw_counterexamples',diagnostic_only=True,motion_authorized=False,
        original_plan_id=case['binding']['plan_id'],original_angle_deg=original_angle,analytic_padded_aperture_boundary_deg=aperture_boundary,
        unchanged_opening_m=case['opening_m'],unchanged_finger_padding_xyz_m=ANALYTICAL_FINGER_BOX_PADDING_XYZ_M,
        original_final_evidence_reproduced=True,proposal_support_normal_base=current_n,contact_support_normal_base=reference_n,
        final_collision_support_normal_base=s['normal'],rows=rows,
        interval_continuity_of_measured_point_gates_claimed=False,
        elapsed_wall_sec=time.perf_counter()-start,elapsed_cpu_sec=time.process_time()-cpu)
    p=OUT/'local_yaw_counterexamples.json';p.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=jsonable)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
    print('ANALYTIC_PADDED_APERTURE_LIMIT_DEG',aperture_boundary)
    for r in rows:print(json.dumps(dict(angle=r['angle_deg'],jawgap_mm=r['padded_jaw_separation_margin_m']*1e3,proposal_ok=r['proposal_evidence']['ok'],contact_ok=r['final_evidence']['ok'],count=[r['final_evidence']['negative_jaw_points'],r['final_evidence']['positive_jaw_points']],band_mm=None if r['final_band_extent_m'] is None else r['final_band_extent_m']*1e3,margin_ok=(r['final_contact_height_margin'] or {}).get('ok'),min_symmetric_mm=(r['final_contact_height_margin'] or {}).get('maximum_symmetric_normal_translation_m',0)*1e3,all_ok=r['all_tested_geometry_gates_ok'])))
if __name__=='__main__':main()
