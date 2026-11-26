"""Independently join exact observed tracker locals and sealed pixel labels."""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from diagnose_contact_masks import digest, frac, load_mask, PARENT, ref, rows, save, TRIAL


def load_rgbd(vision, record):
    image, _ = ref(vision,record['rgb_path'],record['rgb_sha256'])
    depth, _ = ref(vision,record['depth_path'],record['depth_sha256'])
    bgr=cv2.imread(str(image),cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f'Cannot decode archived raster {image}')
    return bgr,np.load(depth,allow_pickle=False)


def pose_delta(now,old):
    a,b=[np.asarray(x['camera_pose']['R_world_from_optical']) for x in (now,old)]
    p,q=[np.asarray(x['camera_pose']['position_m']) for x in (now,old)]
    theta=math.acos(float(np.clip((np.trace(b.T@a)-1)/2,-1,1)))
    return dict(camera_translation_mm=float(1000*np.linalg.norm(p-q)),camera_rotation_deg=math.degrees(theta))


def sample_membership(uv,mask):
    h,w=mask.shape
    u,v=np.rint(uv).astype(int).T
    valid=(u>=0)&(u<w)&(v>=0)&(v<h)
    val=np.zeros(len(uv),dtype=bool)
    val[valid]=mask[v[valid],u[valid]]
    return val


def audit(root,parent,trace_path):
    cv2.setNumThreads(1)
    vision=parent/TRIAL
    out=root/'results/diagnosis'
    frames=rows(vision/'frames.jsonl')
    tracks={(r['frame_id'],r['method']):r for r in rows(vision/'tracking_q1.jsonl')}
    supervised=rows(parent/'supervision/visible_frames.jsonl')
    original=rows(trace_path)
    if not original or any(x['frame_id'] not in range(len(frames)) for x in original):
        raise ValueError('Unusable diagnostic instrumentation trace')
    report=[]
    compositions={}
    trials=[(790,815),(845,855),(985,998),(1001,1012)]
    images={}
    references=0
    exact_warp_count=0
    for row in sorted(original,key=lambda x:(x['frame_id'],x['method'])):
        i,m=row['frame_id'],row['method']
        pr=tracks[i,m]
        previous=row['reference']['previous_reference_frame_id']
        if (m not in ('V1','V2') or row['reference']['tracker_status']!=pr['visual_quality_status'] or
                row['reference']['accepted_anchor_frame_id']!=pr['last_detector_frame_id'] or
                row['reference']['current_reference_frame_id']!=i or
                pr['diagnostics'].get('previous_track_frame_id')!=previous):
            raise ValueError(f'Tracker state trace does not match original at {i},{m}')
        references+=1
        now=dict(frame_id=i,method=m,source_step=frames[i]['source_step'],reference=row['reference'])
        if previous is not None:
            key=(previous,i)
            if key not in images:
                rgbd1=load_rgbd(vision,frames[previous])
                rgbd2=load_rgbd(vision,frames[i])
                raw_difference={"rgb_changed_pixels":int(np.count_nonzero(np.any(rgbd1[0]!=rgbd2[0],axis=2))),
                    "depth_changed_pixels":int(np.count_nonzero(~(
                    (rgbd1[1]==rgbd2[1])|(np.isnan(rgbd1[1])&np.isnan(rgbd2[1]))))),
                    **pose_delta(frames[i],frames[previous])}
                images[key]=raw_difference
            now.update(images[key])
        audit_row=row.get('flow')
        if audit_row and audit_row['affine_old_to_new'] is not None:
            affine=np.asarray(audit_row['affine_old_to_new'],dtype=float)
            pred_previous=load_mask(vision,tracks[previous,m]['mask'])
            pred_now=load_mask(vision,pr['mask'])
            true_old=load_mask(parent,supervised[previous]['visible_mask'])
            true_new=load_mask(parent,supervised[i]['visible_mask'])
            h,w=pred_previous.shape
            rebuilt=cv2.warpAffine(pred_previous.astype(np.uint8),affine,(w,h),flags=cv2.INTER_NEAREST).astype(bool)
            expected_removed=(row.get('geometry') or {}).get('dense_projection_mask_removed_px') or 0
            if (int((rebuilt & ~pred_now).sum())!=expected_removed or
                bool((pred_now & ~rebuilt).any()) or
                int((rebuilt^pred_previous).sum())!=audit_row['warp_changed_pixels']):
                raise ValueError(f'Affine or warp raster does not match analytic trace at {i},{m}')
            exact_warp_count+=1
            old_xy=np.asarray(audit_row['old_xy'])[np.asarray(audit_row['hit'],dtype=bool)]
            new_xy=np.asarray(audit_row['new_xy'])[np.asarray(audit_row['hit'],dtype=bool)]
            correspond=old_xy@affine[:,:2].T+affine[:,2]
            old_in=sample_membership(old_xy,true_old)
            new_in=sample_membership(new_xy,true_new)
            oldv,oldu=np.nonzero(pred_previous)
            xy=np.column_stack([oldu,oldv])
            max_pixel_change=np.max(np.abs(xy@affine[:,:2].T+affine[:,2]-xy),axis=0)
            cat_target=int((old_in&new_in).sum())
            cat_outside=int((~old_in&~new_in).sum())
            now.update(affine_old_to_new=affine.tolist(),
                feature_count_gt_join_mode='rounded tracked coordinates with same archived visible masks; diagnostic after prediction',
                inlier_counts=dict(total=len(old_xy),target_at_both=cat_target,outside_target_at_both=cat_outside,
                    membership_changed=len(old_xy)-cat_target-cat_outside),
                fraction_inliers_outside_target_at_both=frac(cat_outside,len(old_xy)),
                affine_forward_inlier_median_residual_px=float(np.median(np.linalg.norm(correspond-new_xy,axis=1))),
                max_affine_u_v_shift_in_prior_mask_px=max_pixel_change.tolist(),
                reference_affine_raster_changed_pixels=audit_row['warp_changed_pixels'],
                archived_candidate_raster_changed_pixels=int((pred_previous^pred_now).sum()),
                v2_geometry_removed_raster_pixels=expected_removed if m=='V2' else None)
            block=next((b for b in trials if b[0]<=i<=b[1]),None)
            if block:
                key=(m,block[0],block[1])
                entry=compositions.setdefault(key,{'matrix':np.eye(3),
                    'initial_center':np.array([oldu.mean(),oldv.mean(),1.]),'observations':[]})
                transform=np.vstack([affine,[0.,0.,1.]])
                entry['matrix']=transform@entry['matrix']
                float_center=(entry['matrix']@entry['initial_center'])[:2]
                entry['observations'].append(dict(frame_id=i,
                    float_center_shift= (float_center-entry['initial_center'][:2]).tolist(),
                    archived_raster_center_shift=( np.array(pr['mask_center_uv'])-entry['initial_center'][:2]).tolist(),
                    step_raster_changes=now['archived_candidate_raster_changed_pixels']))
        report.append(now)
    focused={}
    for i in (340,341,344,345,621,802,803,814,850,999,1000,1001,1012):
        focused[str(i)]={r['method']:r for r in report if r['frame_id']==i}
    save(out/'traced_affine_supervision.json',dict(
        status='SEALED_DIAGNOSTIC_AFFINE_READBACK_COMPLETE',
        replay_trace_sha256=digest(trace_path),observed_rows=references,
        exact_affine_raster_rebuilds=exact_warp_count,original_candidate_generation_changed=False,
        trace_windows_share_parent=True,alpha='original wrist RGB-D only, exact compiled warp',
        focused=focused,all_traced_rows=report,
        mode='offline pixel labels joined only after the exact input-only replay returned'))
    save(out/'traced_subpixel_composition.json',dict(
        scope='mathematical diagnostic of logged affine composition on existing centroid, generates no alternative predictor',
        windows=[dict(method=m,start=a,end=b,observations=e['observations'])
                 for (m,a,b), e in sorted(compositions.items())]))
    

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--parent',type=Path)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    audit(root,(a.parent or root.parent/PARENT).resolve(strict=True),root/'results/baseline/flow_trace.jsonl')
