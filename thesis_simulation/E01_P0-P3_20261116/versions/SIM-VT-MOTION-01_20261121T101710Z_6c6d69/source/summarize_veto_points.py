"""Count explicit appearance votes and original fit outcomes from sealed point logs."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median

from regression_inputs import digest, json_obj, jsonl, require
from score_mask_prop import write_json


WINDOWS={'whole':(0,1012),'last_good24':(940,963),'last49':(964,1012),'contact13':(1000,1012)}


def by_window(rows, lo, hi, method):
    selected=[r for r in rows if r['method']==method and lo<=r['frame_id']<=hi]
    totals=Counter()
    fails=Counter()
    fit_spans=[]
    for r in selected:
        f=r['fit']
        points=r['matches']
        require(len(points)==f['pool_count'] and sum(p['kept'] for p in points)==f['retained_count'], 'Sidecar point accounting')
        totals['exposures']+=1
        totals['exposures_with_pool']+=bool(points)
        totals['fits_invoked']+=f['fit_invoked']
        totals['track_updates_installed']+=r['tracking_update_accepted']
        totals['candidate_present']+=r['candidate_available']
        totals['point_pool']+=len(points)
        totals['point_retained']+=f['retained_count']
        totals['missing_usable_appearance_reference_with_pool']+=bool(points) and r['appearance_reference_status']!='REFERENCE_AVAILABLE'
        contexts=0
        for p in points:
            old,new=p['old_vote'],p['new_vote']
            require(old in ('target','context','unknown') and new in ('target','context','unknown'),'Unexpected appearance vote')
            possible='context' in (old,new)
            contexts+=possible
            totals['explicit_context_endpoints']+=int(old=='context')+int(new=='context')
            totals['would_veto_context']+=possible
            totals['known_context_fit_inliers']+=possible and p['fit_inlier'] is True
            totals['actual_vetoed']+=not p['kept']
            totals['old_vote_'+old]+=1
            totals['new_vote_'+new]+=1
            for prefix,subset in [('kept',p['kept']),('removed',not p['kept'])]:
                if subset:
                    totals[f'{prefix}_old_vote_{old}']+=1
                    totals[f'{prefix}_new_vote_{new}']+=1
        totals['exposures_with_context']+=contexts>0
        if r['tracker_reject_reason']:
            fails[r['tracker_reject_reason']]+=1
        a,b=((f.get(k) or {}).get('convex_hull_area_px2') for k in ('old_pool_spread','old_fit_spread'))
        if f['pool_count'] and a is not None and b is not None and a>0:
            fit_spans.append(b/a)
    return dict(first_frame=lo,last_frame=hi,**totals,failure_reasons=dict(fails),
                median_retained_reference_hull_fraction=median(fit_spans) if fit_spans else None)


def summarize(root, scope):
    relative='predictions/motion_baseline/CONTACT__nominal' if scope=='baseline' else 'predictions/causal/CONTACT__nominal'
    here=root/relative
    receipt=json_obj(here/'causal_replay_receipt.json')
    file=here/'motion_matches.jsonl'
    require(receipt['status']=='PASS' and digest(file)==receipt['motion_matches_sha256'],'Unsealed point pool')
    rows=list(jsonl(file))
    require(len(rows)==2026,'Incomplete point roster')
    result=dict(status='PASS',mode=scope,truth_opened=False,appearance_labels_are_neither_truth_nor_point_accuracy=True,
      input_path=relative+'/motion_matches.jsonl',input_sha256=receipt['motion_matches_sha256'],
      methods={m:{w:by_window(rows,*position,m) for w,position in WINDOWS.items()} for m in ('V1','V2')})
    write_json(root/'results'/f'{scope}_context_vote_summary.json',result)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--scope',choices=('baseline','causal'),required=True)
    args=p.parse_args()
    x=summarize(args.root.resolve(strict=True),args.scope)
    print(x['mode'], x['methods']['V1']['last49'])
