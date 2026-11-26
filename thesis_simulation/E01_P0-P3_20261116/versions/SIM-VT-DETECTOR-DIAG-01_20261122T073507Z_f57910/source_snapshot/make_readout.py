from input_custody import D,csvout,save
from verify_diagnostic import tab,verify
def main():
    result=verify(D)
    vis={r['frame_id']:r for r in tab(D/'detection_score_vs_visibility.csv')}
    q={(r['frame_id'],r['method']):r for r in tab(D/'contact_q2_pixel_audit.csv')}
    sc={(r['frame_id'],r['method']):r for r in tab(D/'results/q2/offline_composition.csv')}
    timeline={r['frame_id']:r for r in tab(D/'anchor_age_timeline.csv')}
    audit=[]
    for s in tab(D/'detector_stage_audit.csv'):
        i=s['frame_id'];t=timeline[i];v=vis[i]
        for m in ('V1','V2'):
            pix=q[i,m];sup=sc[i,m];iou=float(sup['m3_iou'])
            audit.append(dict(frame_id=i,method=m,source_step=s['source_step'],historical_status=s['historical_status'],diagnostic_status=s['status'],
                A_decoded_count=int(s['decoded_candidates']),B_max_score=float(s['max_carton_score']),B_pass_conf=int(s['after_conf']),
                C_nms_suppressed=int(s['nms_suppressed']),C_nms_kept=int(s['after_nms']),D_result='VALID_MASK' if s['legal_anchor']=='True' else 'NO_BOX_TO_GENERATE_MASK',
                receiver=s['status'],E_reference_age_s=t['anchor_age_s'],E_exceeds_0200_history_window=float(t['anchor_age_s'])>.2,
                E_last_public_frame=next((x for x in range(int(i),-1,-1) if timeline[str(x)]['current_public_'+m]=='True'),None),
                F_m0_iou=sup['m0_iou'],F_m3_iou=iou,F_iou_meets_050=iou>=.5,G_q2=pix['q2'],G_reason=pix['q2_reason'],
                G_target_fraction=pix['q2_target_fraction'],H_result_delivered=t['packet_delivered'],H_mask_public=t['current_public_'+m],
                target_visible_px=v['visible_pixels'],target_depth_valid_over_visible=v['target_depth_valid_over_visible']))
    csvout(D/'results/mechanisms_by_frame.csv',audit)
    save(D/'results/diagnostic_readback.json',dict(**result,new_mujoco_steps=0,physical_trials=0,rerenders=0,hardware_connections=0,
        warmup_model_forwards=0,formal_M0_M6='HOLD',historical_missing_after_f975=149,untested_historical_prethreshold_cause='unavailable'))
if __name__=='__main__':main()
