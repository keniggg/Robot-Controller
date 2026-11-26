"""Recount sealed diagnostic windows and same-point causal comparison."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np

from fixed_pool_motion import BASELINE, PROTOCOL, csvout, save
from regression_inputs import csv_rows, digest, json_obj, jsonl, require


def val(x):
    return float(x) if x not in (None,'') else None


def avg(x):
    return sum(x)/len(x) if len(x) else None


def median(x):
    return float(np.median(x)) if len(x) else None


def span(rows,key):
    seq=[float(r[key]) for r in rows if r[key] not in ('',None)]
    return [min(seq),max(seq)] if seq else None


def categorise(r,windows):
    frame=int(r['frame_id'])
    return ('all',)+tuple(k for k,(a,b) in windows.items() if a<=frame<=b)


def paired_independent(rows, count_key):
    total=sum(int(r[count_key]) for r in rows)
    finite=[r for r in rows if int(r[count_key])]
    estimates=('a0_mean_px','a1_mean_px') if rows and 'a1_mean_px' in rows[0] else ('old_mean_px','causal_mean_px')
    weighted={k:(sum(float(r[k])*int(r[count_key]) for r in finite)/total if total else None) for k in estimates}
    a,b=estimates
    return dict(paired_eligible_point_occurrences=total,
                pairs_with_common_support=len(finite),eligible_geometry_rows=len(rows),
                common_support_weighted_mean_px=weighted,
                frame_mean_error_improved=sum(float(r[b])<float(r[a])-1e-12 for r in finite),
                frame_mean_error_worsened=sum(float(r[b])>float(r[a])+1e-12 for r in finite),
                frame_mean_error_near_equal=sum(abs(float(r[b])-float(r[a]))<=1e-12 for r in finite))


def causal_motion(root,fixed_by,point_path):
    candidate=root/'predictions/causal/CONTACT__nominal'
    receipt=json_obj(candidate/'causal_replay_receipt.json')
    match_log=candidate/'motion_matches.jsonl'
    require(receipt['status']=='PASS' and receipt.get('supervision_loaded') is False and
            digest(match_log)==receipt['motion_matches_sha256'], 'Causal matches not sealed for independent evaluation')
    require(json_obj(root/'results/causal_candidate_prefix_check.json')['status']=='PASS', 'Causal prefix not reconciled')
    fits={(r['method'],int(r['frame_id'])):r for r in jsonl(match_log)}
    require(len(fits)==2026,'Missing causal frame positions')
    refs=defaultdict(list)
    for p in csv_rows(point_path):
        if p['point_reference_status']=='REFERENCE_VISIBLE_SAME_RIGID_FACE':
            refs[p['method'],int(p['frame_id'])].append(
                [float(p[k]) for k in ('old_x','old_y','point_reference_u','point_reference_v')])
    result=[]
    for case,old in fixed_by.items():
        candidate=fits[case]
        require(candidate['frame_uid']==old['frame_uid'],'Causal independent evaluation asset mismatch')
        inputs=np.asarray(refs[case],dtype=np.float64).reshape(-1,4)
        r=dict(method=case[0],frame_id=case[1],frame_uid=old['frame_uid'],
               baseline_reference_frame_id=int(old['reference_frame_id']) if old['reference_frame_id'] else None,
               causal_reference_frame_id=candidate['reference_frame_id'],n_reference_points=len(inputs),
               n_common_model_points=0,old_mean_px=None,causal_mean_px=None,old_median_px=None,causal_median_px=None,
               status='unavailable',reason='NO_COMMON_VISIBLE_BODY_POINT')
        A=json.loads(old['a0_affine_json'])
        B=candidate['fit']['affine']
        if A is None:
            r['reason']='BASELINE_UNNEEDED_MOTION_AT_ANCHOR_OR_NO_FIT'
        elif B is None or not candidate['tracking_update_accepted']:
            r['reason']='CAUSAL_MOTION_NOT_ADMITTED'
        elif r['baseline_reference_frame_id']!=r['causal_reference_frame_id']:
            r['reason']='CANNOT_PAIR_DIFFERENT_REFERENCE_EXPOSURES'
        elif len(inputs):
            A,B=np.array(A),np.array(B)
            src,dest=inputs[:,:2],inputs[:,2:]
            ae=np.linalg.norm(src@A[:,:2].T+A[:,2]-dest,axis=1)
            be=np.linalg.norm(src@B[:,:2].T+B[:,2]-dest,axis=1)
            r.update(n_common_model_points=len(ae),old_mean_px=float(ae.mean()),causal_mean_px=float(be.mean()),
                     old_median_px=float(np.median(ae)),causal_median_px=float(np.median(be)),status='compared',reason=None)
        result.append(r)
    return result


def summarize(root):
    seal=json_obj(root/'results/fixed_pool_motion_receipt.json')
    require(seal['status']=='PASS','Fixed evaluation needs scoring seal')
    for name,value in seal['result_sha256'].items():
        require(digest(root/'results'/name)==value,'Fixed score bytes differ '+name)
    windows=json_obj(root/PROTOCOL)['windows']
    fixed=list(csv_rows(root/'results/fixed_pool_motion_comparison.csv'))
    fixed_by={(r['method'],int(r['frame_id'])):r for r in fixed}
    points=root/'results/context_veto_by_match.csv'
    reference=list(csv_rows(root/'results/motion_reference_error.csv'))
    coverage=list(csv_rows(root/'results/anchor_coverage_audit.csv'))
    causal=causal_motion(root,fixed_by,points)
    causal_file=root/'results/independent_causal_motion_error.csv'
    csvout(causal_file,causal)
    output=defaultdict(Counter)
    vote=defaultdict(Counter)
    for p in csv_rows(points):
        for window in categorise(p,windows):
            key=f"{p['method']}:{window}"
            vote[key][f"{p['old_vote']}->{p['new_vote']}"]+=1
            both=p['old_visible_target']=='True' and p['new_visible_target']=='True'
            kept=p['kept']=='True'
            output[key]['pool_points']+=1
            output[key]['kept' if kept else 'vetoed']+=1
            output[key]['context_survived']+=int(kept and 'context' in (p['old_vote'],p['new_vote']))
            output[key]['legacy_inlier_points']+=int(p['a0_inlier']=='True')
            output[key]['legacy_inliers_context_vetoed']+=int(p['a0_inlier']=='True' and not kept)
            output[key]['legacy_inliers_at_least_one_endpoint_outside_visible_gt']+=int(p['a0_inlier']=='True' and not both)
            output[key][f"{'kept' if kept else 'vetoed'}_{'inside_both_visible_gt' if both else 'at_least_one_outside_visible_gt'}"]+=1
            output[key]['legacy_depth_compatible_despite_vetoed']+=int(not kept and p['depth_geometry_compatible']=='True')
            output[key]['accepted_fit_inlier_points']+=int(p['a1_inlier']=='True')
            output[key]['accepted_fit_inliers_at_least_one_endpoint_outside_visible_gt']+=int(p['a1_inlier']=='True' and not both)
    per_group={}
    focus=[r for r in fixed if windows['pre_failure'][0]<=int(r['frame_id'])<=windows['residual_failure'][1]]
    focus_file=root/'results/fixed_pool_focus.csv'
    csvout(focus_file,focus)
    for method in ('V1','V2'):
        for group in ('all',*windows):
            key=f'{method}:{group}'
            sel=lambda r:r['method']==method and group in categorise(r,windows)
            rows=[r for r in fixed if sel(r)]
            pf=[r for r in rows if int(r['n_pool'])>0]
            ref=[r for r in reference if sel(r)]
            cc=[r for r in causal if sel(r)]
            cv=[r for r in coverage if sel(r)]
            old_iou=[val(r['a0_iou']) for r in rows if r['a0_iou']]
            pair_iou=[(float(r['a0_iou']),float(r['a1_iou'])) for r in rows if r['a0_iou'] and r['a1_iou']]
            old_good=Counter()
            delta=Counter()
            for r in rows:
                a,b=val(r['a0_iou']),val(r['a1_iou'])
                keylab=lambda v:'NONE' if v is None else 'GOOD' if v>=.5 else 'BAD'
                old_good[f"{keylab(a)}->{keylab(b)}"]+=1
                for f in ('fp','fn'):
                    x,y=val(r['a0_'+f]),val(r['a1_'+f])
                    if x is not None and y is not None:
                        delta[f'a0_total_{f}']+=int(x)
                        delta[f'a1_total_{f}']+=int(y)
                        delta[f'{f}_decreases']+=int(y<x)
                        delta[f'{f}_increases']+=int(y>x)
            a,b=([x[j] for x in pair_iou] for j in (0,1))
            pgroup=dict(exposures=len(rows),non_seed_fits=len(pf),prefit_scope=dict(output[key]),
                   vote_transition_counts=dict(vote[key]),veto_changed_pairs=sum(int(p['n_vetoed'])>0 for p in pf),
                   no_appearance_reference_pairs=sum(p['appearance_reference_status']!='REFERENCE_AVAILABLE' for p in pf),
                   fixed_fit_failures=Counter(r['a1_failure'] for r in pf if r['a1_failure']),
                   fixed_iou_paired_count=len(pair_iou),mean_a0_iou=avg(a),mean_a1_iou=avg(b),
                   a0_iou_span=span(rows,'a0_iou'),a1_iou_span=span(rows,'a1_iou'),transitions=old_good,
                   fixed_pixel_errors=dict(delta),
                   source_convex_hull_median_before_after_px2=[median([float(r[k]) for r in pf if r[k]]) for k in
                                                                ('a0_px_hull_src','a1_px_hull_src')],
                   current_convex_hull_median_before_after_px2=[median([float(r[k]) for r in pf if r[k]]) for k in
                                                                 ('a0_px_hull_dst','a1_px_hull_dst')],
                   single_scale_spans={f'a{i}':span(pf,f'a{i}_single_scale') for i in (0,1)},
                   cumulative_scale_spans={f'a{i}':span(pf,f'a{i}_cumulative_scale') for i in (0,1)},
                   fixed_same_3d_point_error=paired_independent(ref,'n_common_model_points'),
                   causal_same_3d_point_error=paired_independent(cc,'n_common_model_points'))
            if cv:
                keys=['total_fn_px','reprojected_visible_and_in_anchor_detector_px',
                      'reprojected_visible_and_absent_in_anchor_detector_px','reprojected_outside_anchor_or_behind_px',
                      'reprojected_anchor_neighbor_not_fully_visible_px','unresolved_px']
                pgroup['anchor_coverage_evaluation']={k:sum(int(r[k]) for r in cv if r.get(k)) for k in keys}
                pgroup['anchor_coverage_evaluation']['anchor_detector_recall_span']=span(cv,'anchor_detector_recall')
            per_group[key]=pgroup
    data=dict(status='PASS',evaluation_scope='sealed archive independent target membership and same rigid material point',
              independent_motion_geometry_blocker=seal['independent_reference_blocker'],
              per_group=per_group,point_csv_sha256=digest(points),causal_motion_error_csv_sha256=digest(causal_file),
              focus_csv_sha256=digest(focus_file),same_physical_exposure_methods_not_independent=True,
              no_mj_steps=True,no_render=True,no_yolo=True)
    save(root/'results/fixed_pool_motion_summary.json',data)
    print(json.dumps({k:{'transition':v['transitions'],'prefit':v['prefit_scope'],'fixed_motion':v['fixed_same_3d_point_error'],
                       'causal_motion':v['causal_same_3d_point_error']} for k,v in per_group.items() if k.startswith('V1:')},
                     ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    summarize(p.parse_args().root.resolve(strict=True))
