"""Portable diagnostic readback, using the Python standard library."""
import csv,json
from pathlib import Path
from statistics import median
def tab(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def verify(root):
    plan=json.loads((root/'configs/fixed_exposures.json').read_text(encoding='utf8'))
    ds=tab(root/'detector_stage_audit.csv'); v=tab(root/'detection_score_vs_visibility.csv')
    q=tab(root/'contact_q2_pixel_audit.csv'); t=tab(root/'anchor_age_timeline.csv')
    ids=plan['positive_reference_ids']+plan['negative_reference_ids']
    assert list(map(int,(r['frame_id'] for r in ds)))==ids==[int(r['frame_id']) for r in v]
    late=[r for r in ds if int(r['frame_id']) in plan['negative_reference_ids']]
    assert sum(int(r['forward_count']) for r in ds)==24 and sum(r['legal_anchor']=='True' for r in ds)==4
    for r in late:
        assert int(r['finite_decode'])==6300 and float(r['max_carton_score'])<.50
        assert int(r['after_conf'])==int(r['nms_input'])==int(r['after_nms'])==0
    assert len(q)==48 and len(t)==1424
    for r in q:
        target,bg,unknown=[int(r[n]) for n in ('q2_target_px','q2_context_px','q2_unknown_px')]
        area=int(r['m3_px'])
        assert area==target+bg+unknown and abs(target/area-float(r['q2_target_fraction']))<1e-12
    contact=[r for r in q if int(r['frame_id'])>=1411 and r['method']=='V1']
    assert len(contact)==13 and all(r['q1']=='VALID' and r['q2']=='UNKNOWN' for r in contact)
    assert all(r['packet_delivered']=='True' for r in t) and sum(r['original_schedule']=='True' for r in t)==475
    assert max(int(r['frame_id']) for r in t if r['original_anchor']=='True')==975
    return dict(frames=len(ds),exposure_forwards=sum(int(r['forward_count']) for r in ds),finite_candidates=sum(int(r['finite_decode']) for r in ds),
        low_confidence_frames=len(late),target_vote_median_contact=median(float(r['q2_target_fraction']) for r in contact),
        target_match_max_f1391=next(float(r['best_matching_score']) for r in v if r['frame_id']=='1391'),contact_exposures=len(contact),physical_sources=1)
if __name__=='__main__': print(json.dumps(verify(Path(__file__).resolve().parents[1]),indent=2))
