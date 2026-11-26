"""Post-seal composition analysis of already fixed Q2 votes, using archived visible-surface supervision."""
import csv
import itertools
from pathlib import Path
import numpy as np
from q2_pixels import ROOT,PARENT,VIS,OUT,consume,readj,csvout,save,sha

def main():
    seal=ROOT/'audit/detector_prediction_seal.json'
    assert seal.is_file()
    audit=list(csv.DictReader((ROOT/'contact_q2_pixel_audit.csv').open(encoding='utf-8-sig')))
    ids={int(r['frame_id']) for r in audit}
    base=PARENT/'supervision/visible_frames.jsonl'
    gtrows={r['frame_id']:r for r in consume(base,lambda r:r['frame_id'] in ids)}
    sources={'detector_raw_prediction_seal':sha(seal),'pixel_receipt':sha(OUT/'pixel_reconstruction_receipt.json'),
             'mask_index':sha(base),'supervised_visible_paths_sha256':{}}
    results=[]
    for row in audit:
        i=int(row['frame_id']);g=gtrows[i];method=row['method']
        assert g['frame_uid']==row['frame_uid'] and g['source_step']==int(row['source_step']) and g['valid'] and g['rgb_matches_online'] and g['depth_matches_online']
        path=PARENT/g['visible_mask']['path']
        assert sha(path)==g['visible_mask']['sha256']
        sources['supervised_visible_paths_sha256'][g['visible_mask']['path']]=g['visible_mask']['sha256']
        gt=np.load(path,allow_pickle=False).astype(bool)
        with np.load(ROOT/row['independent_reference_pixel_audit'],allow_pickle=False) as z:
            m=z['m3'];base_mask=z['m0'];added=z['joint']
        with np.load(OUT/f'fixed_reference_likelihood_classes_f{i}.npz',allow_pickle=False) as z:
            votes=z['classes']
        tp=m & gt; fp=m&~gt; fn=gt&~m
        info=dict(frame_id=i,method=method,frame_uid=g['frame_uid'],contact=g['recorded_robot_target_contact'],
            gt_px=int(gt.sum()),composition_tp_in_m3=float(tp.sum()/m.sum()),
            m3_iou=float(tp.sum()/(tp|fp|fn).sum()),m0_iou=float((base_mask & gt).sum()/(base_mask|gt).sum()),
            added_true=int((added & gt).sum()),added_false=int((added&~gt).sum()))
        for label,pixels in [('tp',tp),('fp',fp),('fn',fn),('visible_gt',gt)]:
            n=int(pixels.sum())
            info[label+'_px']=n
            for index,kind in enumerate(('target','context','unknown'),1):
                c=int((pixels&(votes==index)).sum())
                info[label+'_'+kind+'_votes']=c
                info[label+'_'+kind+'_frac']=c/n if n else None
        observed=float(row['q2_target_fraction'])
        w=info['composition_tp_in_m3']
        calc=w*(info['tp_target_frac'] or 0)+(1-w)*(info['fp_target_frac'] or 0)
        assert np.isclose(observed,calc)
        info['target_vote_reconstructed_fraction']=calc
        results.append(info)
    csvout(OUT/'offline_composition.csv',results)
    lookup={(r['method'],r['frame_id']):r for r in results}
    decomp=[]
    for r in [r for r in results if r['contact']]:
        a=lookup[r['method'],975]; w0=a['composition_tp_in_m3']; w1=r['composition_tp_in_m3']
        t0=a['tp_target_frac']; t1=r['tp_target_frac']; f0=a['fp_target_frac']; f1=r['fp_target_frac']; wm=(w1+w0)/2
        composition=(w1-w0)*((t0+t1-f0-f1)/2)
        tp_change=wm*(t1-t0); fp_change=(1-wm)*(f1-f0)
        delta=r['target_vote_reconstructed_fraction']-a['target_vote_reconstructed_fraction']
        assert np.isclose(delta,composition+tp_change+fp_change)
        decomp.append(dict(method=r['method'],f_start=975,f_end=r['frame_id'],vote_delta=delta,
            composition_share_term=composition,tp_conditional_vote_term=tp_change,fp_conditional_vote_term=fp_change))
    csvout(OUT/'offline_decomposition.csv',decomp)
    current=consume(VIS/'tracking_q1.jsonl',lambda r:r['frame_id']>=975 and r['method']=='V1')
    runs=[]
    for key,grp in itertools.groupby(current,key=lambda r:(r['q1_state'],r['q2_state'])):
        segment=list(grp)
        runs.append(dict(first=segment[0]['frame_id'],last=segment[-1]['frame_id'],q1=key[0],q2=key[1]))
    save(OUT/'q2_runs_since_last_anchor.json',runs)
    save(OUT/'offline_score_receipt.json',sources)
    def quant(x,k):
        l=[float(r[k]) for r in x]
        return min(l),float(np.median(l)),max(l)
    cc=[r for r in audit if int(r['frame_id'])>=1411 and r['method']=='V1']
    obs=[r for r in results if r['method']=='V1' and r['contact']]
    assert len(cc)==len(obs)==13
    summary=dict(contact={k:quant(cc,k) for k in ('m3_px','search_px','appearance_support_px','geometry_support_px','intersection_px',
        'appearance_component_count','appearance_largest_component_px','appearance_fraction_of_tested_search','target_votes_short',
        'q2_target_fraction','q2_context_fraction','q2_unknown_fraction')},
        composition_contact={k:quant(obs,k) for k in ('tp_px','fp_px','fn_px','composition_tp_in_m3','tp_target_frac','fp_target_frac','fn_target_frac','visible_gt_target_frac','added_true','added_false')},
        early={i:lookup['V1',i] for i in (303,304,411,975,1391,1411,1423)},
        components=decomp[0],q2_runs=runs)
    save(OUT/'appearance_summary.json',summary)
    print({k:summary[k] for k in ('contact','composition_contact','components')})
if __name__=='__main__':
    main()
