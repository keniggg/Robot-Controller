"""Join the independent interval certificate and the actual 85-pair FCL batch."""
from pathlib import Path
import csv,hashlib,json
H=Path(__file__).resolve().parent
def j(n):return json.loads((H/n).read_bytes())
def h(n):return hashlib.sha256((H/n).read_bytes()).hexdigest()
p=j('geometry_proof.json');n=j('fcl_readback.json');s=j('local_safe_domain.json')
assert p['status']=='PASS' and p['unresolved_pairs']==0 and n['local_hit_count']==0 and n['external_positive_control_hits']==6
with (H/'local_static_states.csv').open() as f:states=list(csv.DictReader(f))
inside={a['native_query_id'] for a in states if a['inside']=='True'}
with (H/'all_native_pairs.csv').open() as f:rs=list(csv.DictReader(f))
for x in inside:
    xr=[r for r in rs if r['pose']==x]
    assert len(xr)==85 and max(int(r['collision']) for r in xr)==0
with (H/'pair_interval_separators.csv').open() as f:proof_rows=list(csv.DictReader(f))
assert len({(r['geom_i'],r['geom_j']) for r in proof_rows})==85
assert n['min_local_sampled_clearance_m']>=p['conservative_minimum_m']>0
files=['local_safe_domain.json','local_safe_domain_cells.csv','pair_interval_separators.csv','geometry_proof.json','fcl_readback.json','local_static_states.csv','local_static_summary.csv','all_native_pairs.csv','local_collision_counterexamples.csv','domain_config.json','prove_domain.py','query_domain.py','common.py']
cert=dict(status='PASS',phase='P1 geometry only',environment='frozen SIM-VT-ROBUST-06-PREP stop_bench',model_sha256=s['model_sha256'],scene_sha256=s['scene_sha256'],roster_sha256=s['roster_sha256'],axes=s['axes'],actual_q8_bounds=list(zip(s['lower'],s['upper'])),actual_half_width=s['half_width_design'],minimum_clearance_conservative_m=p['conservative_minimum_m'],limiting_geoms=p['limiting_pair'],unresolved_cells=p['unresolved_cells'],unresolved_geom_pairs=p['unresolved_pairs'],n_cells=1,n_pairs=85,all_pair_certificates_cover_box_interior=True,unique_local_states=len(inside),local_sampled_minimum_clearance_m=n['min_local_sampled_clearance_m'],local_FCL_queries=len(inside)*85,outside_FCL_queries=85,outside_collision_pairs=n['external_positive_control_hits'],proof='separating projection of every compiled vertex and all box corners at the anchor; outward high-precision FK+directed binary64 arithmetic; exact rational pairwise per-axis displacement bound after cancelling common ancestors',scope='Exact compiled model/domain, separation over simultaneous joint configurations. Does not certify integration/stopping or real geometry.',motion_permission=False,model_error_budget_for_hardware=None,files_sha256={k:h(k) for k in files})
(H/'local_safe_domain_certificate.json').write_text(json.dumps(cert,ensure_ascii=False,indent=2)+'\n')
print('certified',len(inside),'local poses; lower',cert['minimum_clearance_conservative_m'])
