"""Report A/B statistics without treating repeated frames as independent physical sources."""
import csv
import json
import statistics
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def rows(p):
    if not p.is_file():return []
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def nums(rr,k):
    return [float(r[k]) for r in rr if r.get(k) not in ('','None','null',None,'NA','N/A')]
def groupstats(rr,cols):
    out={}
    for k in cols:
        v=nums(rr,k)
        out[k]=dict(n=len(v),min=min(v),median=statistics.median(v),max=max(v)) if v else dict(n=0,min=None,median=None,max=None)
    return out
def good(v):return str(v).strip().lower() in ('1','true','yes')
def main():
    d=rows(ROOT/'results/formal_detection.csv')
    f=rows(ROOT/'supervision/frame_scores.csv');b=rows(ROOT/'supervision/branch_scores.csv')
    q=rows(ROOT/'results/formal_quality.csv');ex=rows(ROOT/'results/formal_exposures.csv')
    ab={}
    for s in ('A','B'):
        h=[r for r in d if r['pose']==s];g=[r for r in f if r['pose']==s]
        assert len(h)==len({r['frame_id'] for r in h})
        metric=dict(rgbd=len([r for r in ex if r['pose']==s]),inference=len(h),accepted=sum(good(r['legal_anchor']) for r in h),
            detector=groupstats(h,['full_max','decoded','finite','after_conf','after_nms','native_masks','pred_depth','model_forward_ms','full_detector_call_ms']),
            supervision=groupstats(g,['fov_ratio','visible_pixels','target_depth_ratio','matched_max','mask_iou','mask_precision','mask_recall','tp','fp','fn']),
            branches={})
        for pair in sorted({(r['method'],r['branch']) for r in q}):
            rr=[r for r in q if (r['pose'],r['method'],r['branch'])==(s,*pair)]
            ee=[r for r in b if (r['pose'],r['method'],r['branch'])==(s,*pair)]
            metric['branches']['/'.join(pair)]=dict(outputs=sum(good(r['mask_present']) for r in rr),
                Q1_counts={state:sum(r['q1_state']==state for r in rr) for state in sorted({r['q1_state'] for r in rr})},
                Q2_counts={state:sum(r['q2_state']==state for r in rr) for state in sorted({r['q2_state'] for r in rr})},
                eligible=sum(good(r['available']) for r in rr),scores=groupstats(ee,['mask_iou','mask_precision','mask_recall','tp','fp','fn','added_correct','added_wrong']))
        ab[s]=metric
    (ROOT/'results/paired_outcomes.json').write_text(json.dumps(ab,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
