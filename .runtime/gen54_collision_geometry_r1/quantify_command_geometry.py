#!/usr/bin/python3
"""Quantify raw command FK versus explicitly conditional encoder prediction."""
from check_registered_ik_curve import *

def minimum_sat(ca,ra,sa,cb,rb,sb):
    axes=[('finger_%d'%i,a)for i,a in enumerate(ra.T)]+[('target_%d'%i,a)for i,a in enumerate(rb.T)]
    for i,a in enumerate(ra.T):
        for j,b in enumerate(rb.T):
            axis=np.cross(a,b);n=np.linalg.norm(axis)
            if n>1e-9:axes.append(('finger_%d_cross_target_%d'%(i,j),axis/n))
    vals=[dict(axis=name,overlap_m=float(sa@np.abs(ra.T@axis)/2+sb@np.abs(rb.T@axis)/2-abs((cb-ca)@axis)))for name,axis in axes]
    return min(vals,key=lambda r:r['overlap_m'])

def main():
    upstream=OUT/'registered_ik_continuous_all_existing.json';data=json.loads(upstream.read_text())
    ref=data['original_receipt_reference'];case=json.loads(gzip.decompress((Path(ref['store_root'])/ref['relative_path']).read_bytes()))
    fk=guard.SerialUrdfFk(case['model']['xml'],case['checked_curve']['joint_names'])
    scene=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in case['scene'].items()})
    g=GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in case['config']['evaluated_gripper'].items()})
    from alicia_flexible_grasp.grasp.gripper_geometry import ANALYTICAL_FINGER_BOX_PADDING_XYZ_M,ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
    audit=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053/keyframes_audits/a3a4b24421979d13d6476f94154d120580ae6efa04e22a313953a8774baad38e.json')
    a=json.loads(audit.read_bytes());sr=a['multiview_surface']['fused_scene_geometry']['surface_replay']['references']['reference']
    zb=(Path(sr['store_root'])/sr['relative_path']).read_bytes();raw=gzip.decompress(zb)
    assert sha(zb)==sr['gzip_sha256']and sha(raw)==sr['object_sha256'];points=np.array(json.loads(raw)['points_base'])
    sample=case['following_sample'];bias=np.array(sample['sdk_positions_rad'])-np.array(sample['accepted_positions_rad'])
    def geom(T):
        R=T[:3,:3];pair=T[:3,3]+R@ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        proj=float(scene.size@np.abs(scene.rotation.T@R[:,1]));offset=float((scene.center-pair)@R[:,1])
        bodies=[]
        for name,c,sz in guard._stage_boxes(T,g,case['opening_m'],'y','z'):
            rawsz=sz-ANALYTICAL_FINGER_BOX_PADDING_XYZ_M if 'finger'in name else sz
            pp=(points-c)@R
            bodies.append(dict(body=name,padded_sat=minimum_sat(c,R,sz,scene.center,scene.rotation,scene.size),
                raw_sat=minimum_sat(c,R,rawsz,scene.center,scene.rotation,scene.size),
                padded_overlap=guard._obb_overlap(c,R,sz,scene.center,scene.rotation,scene.size),
                observed_points_inside_padded_box=int(np.all(np.abs(pp)<=sz/2,axis=1).sum()),
                observed_points_inside_raw_box=int(np.all(np.abs(pp)<=rawsz/2,axis=1).sum())))
        return dict(target_full_jaw_projection_m=proj,target_center_in_pair_jaw_m=offset,
            centered_padded_half_gap_m=(case['opening_m']-.0012-proj)/2,
            minimum_padded_jaw_projection_gap_m=(case['opening_m']-.0012-proj)/2-abs(offset),bodies=bodies)
    rows=[]
    for r in data['rows']:
        if not r['ik_complete']:
            rows.append({k:r[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','ik_complete']});continue
        q=np.array(r['new_offline_nominal_curve'][-1]['positions']);nominal=fk(q);command=fk(q+bias);predicted=fk((q+bias)-bias)
        out={k:r[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','tilt_polarity','final_contact_band_extent_m']}
        out.update(nominal=geom(nominal),raw_command=geom(command),conditional_predicted_encoder=geom(predicted),
            command_translation_delta_base_m=command[:3,3]-nominal[:3,3],command_translation_delta_norm_m=float(np.linalg.norm(command[:3,3]-nominal[:3,3])),
            command_translation_delta_in_nominal_tool_m=nominal[:3,:3].T@(command[:3,3]-nominal[:3,3]),
            command_rotation_error_rad=float(np.linalg.norm(rotlog(command[:3,:3]@nominal[:3,:3].T))),
            predicted_encoder_max_matrix_difference=float(np.max(np.abs(predicted-nominal))),
            nominal_and_raw_command_continuous_ok=bool(all(x['continuous_ok']for x in r['curves'].values())))
        rows.append(out)
    report=dict(kind='GEN54_nominal_raw_command_and_conditional_encoder_geometry',diagnostic_only=True,execution_authorized=False,
        source_path=str(upstream),source_sha256=sha(upstream.read_bytes()),original_receipt_reference=ref,surface_reference=sr,
        joint_names=fk.names,sdk_minus_accepted_bias_rad=bias,bias_euclidean_norm_rad=float(np.linalg.norm(bias)),
        following_sample_source_stamps={k:sample[k]for k in ['sdk_stamp_ns','accepted_stamp_ns','stationary_window_start_ns','stationary_window_end_ns']},
        conditional_prediction_scope='command minus identical frozen historical bias equals nominal by construction; no fresh actual feedback',
        observed_points_absent_from_boxes_does_not_prove_unseen_OBB_corners_empty=True,
        rows=rows,guard_denied_attempts=attempts)
    p=OUT/'raw_command_geometry_all_existing.json';p.write_text(json.dumps(report,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
    for r in rows:
        if 'raw_command'in r:print(json.dumps({k:r[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','nominal_and_raw_command_continuous_ok','command_translation_delta_in_nominal_tool_m']},default=serial),[(b['body'],b['padded_sat']['overlap_m'])for b in r['raw_command']['bodies']if b['padded_overlap']])
if __name__=='__main__':main()
