"""Read sealed context-veto artifacts and independently verify the causal contracts."""
import argparse
from collections import Counter
from itertools import zip_longest
import json
from pathlib import Path

from prepare_causal_mask_prop import dump
from prepare_motion_runtime import MOTION_FREEZE, NOMINAL, PREFIX
from regression_inputs import digest, json_obj
from replay_causal_mask_prop import RECEIPT, ROW_NAME
from replay_motion import BASE, CANDIDATE, MATCH


def windows(group,frame):
    result=['all']
    if group==NOMINAL:
        if 940<=frame<=963:
            result.append('pre_late_940_963')
        if 964<=frame<=1012:
            result.append('late_964_1012')
        if 1000<=frame<=1012:
            result.append('contact_1000_1012')
    return result


def verify_rows(root,group,variant,bound,fits):
    place = root/(CANDIDATE if variant=='veto' else BASE)/group
    receipt = json_obj(place/RECEIPT)
    assert receipt['mode']==variant and receipt['status']=='PASS' and receipt['supervision_loaded'] is False
    assert receipt['exposures']==bound['exposures']
    assert receipt['input_manifest']==bound
    assert digest(place/ROW_NAME)==receipt['rows_sha256']
    assert digest(place/MATCH)==receipt['motion_matches_sha256']
    clocks = place/'offline_processing_clock.jsonl'
    assert digest(clocks)==receipt['offline_clock_sha256']
    stats={}
    with (place/ROW_NAME).open('rb') as r,(place/MATCH).open('rb') as m:
        rows=0
        for out,side in zip_longest(r,m):
            a,b = json.loads(out),json.loads(side)
            assert all(a[k]==b[k] for k in ('frame_id','frame_uid','method','source_step','source_time_s','delivery_step','delivery_time_s'))
            assert a['source_step']<=a['delivery_step'] and a['source_time_s']<=a['delivery_time_s']
            assert a['transform']==b['transform'] and a['diagnostics']==b['diagnostics']
            assert a['last_detector_frame_id']==b['appearance_reference_frame_id']
            assert b['reference_frame_id']==a['transform']['transform_from_frame_id']
            f=b['fit']
            candidate=a['candidate_mask']
            assert b['candidate_mask_source_sha256']==(candidate['sha256'] if candidate else None)
            if candidate:
                assert (a['visual_valid'] and a['is_new_observation']) or (
                    a['detector_valid'] and a['visual_reject_reason']=='detector_source_expired_at_delivery')
                assert candidate['area_px']==b['candidate_mask_area_px']
            for gate in ('q1','q2'):
                assert a[gate+'_visual']==(candidate if a[gate+'_state']=='VALID' else None)
                assert a[gate+'_is_new_observation']==(a[gate+'_state']=='VALID' and a['is_new_observation'])
            pool=b['matches']
            assert len(pool)==f['pool_count']
            assert sum(x['kept'] for x in pool)==f['retained_count']
            absent_reference=b['appearance_reference_status']!='REFERENCE_AVAILABLE'
            local=Counter({'exposures':1,'baseline_or_candidate_exists':int(candidate is not None),
                           'q1_valid':int(a['q1_state']=='VALID'),'q2_valid':int(a['q2_state']=='VALID'),
                           'fit_invoked':int(f['fit_invoked']),'fit_installed':int(b['tracking_update_accepted']),
                           'match_pool_count':len(pool),'pt_remaining_after_veto':f['retained_count'],
                           'prefit_points_after_ft_fb_checks':len(pool),'fitted_update_rejected_without_fallback':0,
                           'unavailable_update_no_fallback':0})
            if pool:
                local['fit_pool_frames']+=1
                if absent_reference:
                    local['fit_pool_frames_without_legal_appearance_reference']+=1
                if f['retained_count'] != f['pool_count']:
                    local['fit_pool_frames_with_veto']+=1
                assert f['fit_invoked']==(f['retained_count']>=fits['min_inliers'])
                if not f['fit_invoked']:
                    assert b['tracker_reject_reason']=='too_few_forward_backward_consistent_features'
                    local['prefit_points_insufficient_under_original_guard']+=1
            if a['detector_valid']:
                assert not pool and not f['fit_invoked'] and a['transform']['anchor_reset']
                local['anchor_seed_frames']+=1
            else:
                assert b['tracking_update_accepted']==(candidate is not None)
                if not b['tracking_update_accepted']:
                    assert not a['transform']['state_installed'] and not a['is_new_observation']
                    local['unavailable_update_no_fallback']+=1
                    local['fitted_update_rejected_without_fallback']+=int(f['fit_invoked'])
                    local['reject_reason:'+str(b['tracker_reject_reason'])]+=1
            if b['legacy_geometry_ran'] and 'geometric_pairs_with_depth' in b['diagnostics']:
                assert b['method']=='V2' and f['fit_invoked']
                assert b['diagnostics']['geometric_pairs_with_depth']==sum(
                    x['fit_inlier'] is True and x['has_aligned_depth'] is True for x in pool)
            if b['legacy_geometry_ran'] and 'geometric_consistent_feature_count' in b['diagnostics']:
                assert b['diagnostics']['geometric_consistent_feature_count']==sum(
                    x['fit_inlier'] is True and x['depth_geometry_compatible'] is True for x in pool)
            if f['accepted_inlier_count'] is not None:
                assert f['accepted_inlier_count']==sum(x['fit_inlier'] is True for x in pool)
                assert f['returned_inlier_count']==sum(x['ransac_returned_inlier'] is True for x in pool)
                assert f['affine']==a['transform']['H_reference_to_current']
            for match_id,x in enumerate(pool):
                assert 0<=x['fb_error_px']<=fits['forward_backward_error_max_px']
                assert x['match_id']==match_id
                assert x['old_vote'] in ('unknown','target','context') and x['new_vote'] in ('unknown','target','context')
                if absent_reference:
                    assert x['old_vote']==x['new_vote']=='unknown'
                veto='context' in (x['old_vote'],x['new_vote'])
                assert x['kept']==(not veto or variant=='baseline')
                if not x['kept']:
                    assert x['fit_inlier'] is None
                local[f"pair_{x['old_vote']}_{x['new_vote']}"]+=1
                local['removed_points']+=int(not x['kept'])
                local['any_context_vote']+=int(veto)
                local['legacy_or_current_fitted_context_inlier']+=int(veto and x['fit_inlier'] is True)
            for category in windows(group,a['frame_id']):
                tag=f"{a['method']}::{category}"
                stats.setdefault(tag,Counter()).update(local)
            rows+=1
    assert rows==receipt['method_rows']==bound['exposures']*2
    with clocks.open() as f:
        previous=receipt['processing_started_monotonic_ns']
        length=0
        for line in f:
            k=json.loads(line)
            first,last=k['processing_started_monotonic_ns'],k['processing_finished_monotonic_ns']
            assert previous<=first<=last<=receipt['processing_finished_monotonic_ns']
            assert last-first==k['processing_duration_ns']
            previous=last
            length+=1
    assert length==bound['exposures']
    return {'match_and_science_receipts_sha256':digest(place/RECEIPT),'rows':rows,
            'branch_stats':{k:dict(v) for k,v in sorted(stats.items())}}


def check(root):
    freeze=json_obj(root/MOTION_FREEZE)
    cfg=json_obj(root/'source_snapshot/frozen_visual/tracking_frozen.json')
    results={}
    for group,bound in freeze['inputs'].items():
        if group==PREFIX:
            continue
        results[group]=verify_rows(root,group,'veto',bound,cfg)
    results['instrumented_baseline_CONTACT']=verify_rows(root,NOMINAL,'baseline',freeze['inputs'][NOMINAL],cfg)
    assert json_obj(root/'results/motion_baseline_exact.json')['status']=='PASS'
    assert json_obj(root/'results/causal_candidate_prefix_check.json')['status']=='PASS'
    dump(root/'results/motion_causal_contract_audit.json',{
        'status':'PASS','scope':'observation-only sealed motion rows, per-endpoint support votes, causal clocks and output gates',
        'branches':results,'runs_physical':0,'steps':0,'hardware':0,'supervision_loaded':False,
    })


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    check(p.parse_args().root.resolve(strict=True))
