"""Read only frozen source manifests and extract compact per-figure provenance."""
from pathlib import Path
from collections import Counter
from functools import lru_cache
import csv, hashlib, json
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'thesis_figures/numerical_sources'
VERS=ROOT.parent
ALIASES={'quality':'SIM-VT-QUALITY-02_20261119T075330Z_005cda','on':'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9','in':'SIM-VT-M3-INDEP-01_20261122T042025Z_e2d526','re':'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877','co':'SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508','rr':'SIM-VT-REGION-RECOVERY-01_20261122T020643Z_d36561','di':'SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910','p2':'SIM-VT-ROBUST-02_20261123T031125Z_069836','p4':'SIM-VT-ROBUST-04A_20261123T070016Z_173aff','p5':'SIM-VT-ROBUST-05_20261123T073404Z_744712','prep':'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315','c':'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589'}
used={}
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as fp:
        for block in iter(lambda:fp.read(1048576),b''):h.update(block)
    return h.hexdigest()
@lru_cache(None)
def manifest(alias):
    p=VERS/ALIASES[alias]/'SHA256SUMS'
    return {(n[2:] if n.startswith('./') else n):h for h,n in (s.split('  ',1) for s in p.read_text().splitlines())}
def source(alias,rel):
    p=VERS/ALIASES[alias]/rel
    h=sha(p)
    assert manifest(alias)[rel]==h,(alias,rel)
    used[str(p.relative_to(VERS))]=h
    return p
def current(rel,kind='json'):
    p=ROOT/rel
    used[str(p.relative_to(VERS))]=sha(p)
    if kind=='csv':
        with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
    return json.loads(p.read_bytes())
def obj(alias,rel):return json.loads(source(alias,rel).read_bytes())
def rows(alias,rel):
    with source(alias,rel).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def save(n,values):
    (OUT/f'F{n:02d}.json').write_text(json.dumps({'values':values,'sources':dict(used)},ensure_ascii=False,indent=2,allow_nan=False))
    all_used.update(used);used.clear()
all_used={}
a=obj('on','results/coobs/coobservation_summary.json')
acc=obj('on','results/acceptance.json')
save(1,dict(exposures=a['formal_exposures'],anchors=a['legal_anchor_count'],tactile=a['tactile_delivered'],decisions=a['actual_decision_boundaries'],g=acc['physical_source_group_id']))
r=rows('on','results/coobs/contact_exposure_evaluation.csv')[0]
assert r['method']=='V1' and int(r['frame_id'])==1000
root='raw/contact_attempt_001/vision/'
def asset(key,base=root):
    p=source('on',base+r[key+'_path']);assert sha(p)==r[key+'_sha256'];return p
rgb=np.asarray(Image.open(asset('raw_rgb')).convert('RGB'))
base,final,truth=[np.load(asset(k, '' if k=='visibility_mask' else root)).astype(bool) for k in ('m0_mask','m3_mask','visibility_mask')]
with np.load(asset('support')) as zz:
    app,geo,joint=[zz[k].astype(bool) for k in ('appearance','geometry','joint')]
assert np.array_equal(app&geo,joint) and np.array_equal(base|joint,final)
y,x=np.nonzero(base|final|truth);x0,x1=max(0,x.min()-10),min(rgb.shape[1],x.max()+11);y0,y1=max(0,y.min()-10),min(rgb.shape[0],y.max()+11)
crop=np.s_[y0:y1,x0:x1]
np.savez_compressed(OUT/'F02_crop.npz',rgb=rgb[crop],base=base[crop],appearance=app[crop],geometry=geo[crop],m3=final[crop],truth=truth[crop])
param=obj('rr','configs/region_recovery_protocol.json')['parameters']
save(2,dict(frame_id=int(r['frame_id']),source_step=int(r['source_step']),crop_xyxy=[int(i) for i in (x0,y0,x1,y1)],full_shape=list(rgb.shape[:2]),crop_npz_sha256=sha(OUT/'F02_crop.npz'),parameter=param,iou0=float(r['m0_iou']),iou3=float(r['m3_iou']),added_tp=int(r['added_correct_px']),added_fp=int(r['added_error_px'])))
rr=[r for r in rows('re','results/coobs/exposure_evaluation.csv') if r['method']=='V1']
trans=Counter((a['m3_q2_state'],b['m3_q2_state']) for a,b in zip(rr,rr[1:]))
counts=Counter(a['m3_q2_state'] for a in rr);assert len(rr)==1424 and sum(trans.values())==1423
save(3,dict(q2_counts=counts,transition_counts=[[a,b,v] for (a,b),v in sorted(trans.items())],q1=Counter(a['m3_q1_state'] for a in rr),exposures=len(rr)))
timeline={}
for tag in ('on','in','re'):
    ex=[r for r in rows(tag,'results/coobs/contact_exposure_evaluation.csv') if r['method']=='V1']
    ts=[r for r in rows(tag,'results/coobs/tactile_sample_evaluation.csv') if r['valid']=='True' and r['nonzero']=='True']
    seg=[r for r in rows(tag,'results/coobs/coobservation_segments.csv') if r['method']=='V1' and r['arm']=='M3' and r['kind']=='qualified_coobs']
    c=obj(tag,'results/coobs/coobservation_summary.json')
    ev=obj(tag,'results/coobs/events_timeline.json')
    t0=ev['first_guarded_pad_force']['simulation_time_s']
    timeline[tag]=dict(contact_s=t0, exposure=[float(r['source_time_s'])-t0 for r in ex],valid=[r['m3_qualified_coobs']=='True' for r in ex], delivered_nonzero=[float(r['delivery_time_s'])-t0 for r in ts], intervals=[[float(b['start_sim_time_s'])-t0,float(b['end_sim_time_s'])-t0] for b in seg],unique_tactile=c['per_method']['V1']['M3']['qualified_coobs']['unique_tactile_samples'])
save(4,timeline)
legs=obj('p2','candidate_paths/spatial_legs.json')['candidates']['B']
segments={r['segment']:r for r in rows('p2','results/design_segment_indices.csv') if r['candidate']=='B'}
a=int(segments['move_B0']['start']);w=int(segments['move_B1']['start']);b=int(segments['move_B1']['end_including_shared_knot'])
with np.load(source('p2','candidate_paths/B/trajectory.npz')) as z:
    idx=np.unique(np.r_[a,np.arange(a,b+1,25),w,b]); q=z['ref'][idx,:6];t=z['t_s'][idx]
    assert np.allclose(z['ref'][[a,w,b]],legs['waypoints_q8'],atol=1e-14,rtol=0)
knots_camera=[{k:r[k] for k in ('row','state','optical_center_m','work_distance_m','frustum_fraction')} for r in rows('p4','state_readback/geometry_rows.csv') if r['condition']=='N']
assert [int(r['row']) for r in knots_camera]==[a,w,b]
save(5,dict(camera=knots_camera,indices=idx.tolist(),qrad=q.tolist(),seconds=t.tolist(),knots=[a,w,b],source_steps=b-a,waypoint_q8=legs['waypoints_q8'],interpolation=legs['interpolation']))
gd=obj('c','geometry_binding/local_safe_domain.json');bd=obj('c','geometry_binding/binding.json')
save(6,dict(axes=gd['axes'],lo=(np.array(gd['lower'])-gd['center']).tolist(),hi=(np.array(gd['upper'])-gd['center']).tolist(),units=gd['units'],pairs=bd['interval_pairs'],lower_mm=1000*bd['continuous_lower_m'],pair=bd['limiting_pair']))
ell=obj('c','terminal_invariant/ellipsoid_witness_result.json'); ew=rows('c','terminal_invariant/ellipsoid_witness_points.csv')
summ=current('terminal_sets/membership_summary.csv','csv'); schur=current('nonlinear_invariance/schur_certificates.json')
save(7,dict(candidates=summ,schur=schur,radius=ell['radius'],sufficient=ell['sufficient_residual'],rows=[[r['direction'],float(r['image_Pnorm_hi'])/ell['radius'],float(r['remainder_Pnorm_lo'])/ell['sufficient_residual']] for r in ew],meaning='06C original candidate, 26 predetermined point images'))
ent=rows('c','terminal_invariant/finite_membership_by_reference.csv')
new_ent=current('terminal_sets/terminal_reachability_by_prefix.csv','csv')
assert [int(r['last_reference_row']) for r in new_ent]==list(range(247))
save(8,dict(new_steps=[int(r['first_final_suffix']) for r in new_ent],index=[int(r['last_reference_row']) for r in ent],steps=[int(r['first_boundary_whose_remaining_measured_math_suffix_is_inside']) for r in ent],dt=0.002,coverage=obj('c','terminal_invariant/finite_entry_certificate.json')['number_of_tested_points']))
owner=source('prep','source/stop_owner.py').read_text()
assert all(k in owner for k in ('STOP_REQUESTED','STOP_LATCHED','REFERENCE_FROZEN','DECELERATING','ARM_SETTLED','FINGER_SETTLED','ALL_SETTLED','HOLDING','FAULT'))
pol=obj('c','prefix_coverage/policy_counterexample.json')
owner_diag=current('prefix_coverage/owner_replay.json'); pol2=current('settling_criteria/policy.json')
save(9,dict(new_diag=owner_diag['all_finite_diagnostic'],hold_ns=pol2['additional_hold_ns'],dwell_ns=pol2['dwell_ns'],owner='EightAxisOwner',old_unbound_refusals=pol['passed_software_expected_refusals'],prefixes=pol['unique_prefixes'],states=['RUNNING','STOP_REQUESTED','STOP_LATCHED','REFERENCE_FROZEN','DECELERATING','ARM_SETTLED','FINGER_SETTLED','ALL_SETTLED','HOLDING','FAULT']))
evidence={}
for tag in ('co','on','in','re'):
    d=obj(tag,'results/coobs/coobservation_summary.json');idn=obj(tag,'results/acceptance.json');old=tag=='co'
    result=d['per_method']['V1'] if old else d['per_method']['V1']['M3']['qualified_coobs']
    evidence[tag]=dict(exposures=d['formal_exposure_count' if old else 'formal_exposures'],contact=d['contact_sampled_exposure_count' if old else 'contact_sampled_exposures'],usable=result['verified_contact_sampled_exposures' if old else 'unique_contact_sampled_exposures'],source=idn['physical_source_group_id'])
for k,p in [('rr','results/acceptance.json'),('di','results/diagnostic_readback.json'),('p2','results/decision.json'),('p4','results/decision.json'),('p5','raw_index/history_summary.json'),('c','stop_reachable_sets/combined_certificate.json')]:
    obj(k,p)
source('p5','reports/第一阶段论文证据与实验完成度.md');source('c','thesis_summary/第一阶段写作提纲与正文.md')
source('quality','evaluation/policy_summary.csv');source('on','results/coobs/online_latency_summary.json');source('re','results/reappearance/summary.json')
current('terminal_sets/terminal_set_certificate.json');current('wallclock_monitor/receipt.json')
save(10,evidence)
(ROOT/'thesis_draft/evidence_sources.json').write_text(json.dumps(all_used,ensure_ascii=False,indent=2))
print('10 figure data sources;',len(all_used),'manifest-checked primary files')
