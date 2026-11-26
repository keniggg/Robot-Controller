"""Evaluate the supplemental candidate at every recorded state including the transient."""
import json
from archive_recovery import D,read,geom_module,set_scene,sha,table,save
g=geom_module()
p=D/'geometry/refinement.json'; proposed=read(p)
trace=D/'raw/independent_settled/trajectory.jsonl'
rows=[];phase={}
for r in map(json.loads,trace.read_bytes().splitlines()):
    set_scene(g,r)
    a,b=[g.physical(g.np.array(proposed[k])) for k in ('A_q_rad','B_q_rad')]
    m=g.match(a,b)
    if r['step'] in (0,28,128):phase[str(r['step'])]=dict(A=a,B=b,match=m)
    near=abs(b['range_m']-0.13364902385070265)<=.003
    rows.append(dict(step=r['step'],sim_s=r['simulated_seconds'],stable=int(r['stable_sample']),id=proposed['candidate_id'],
        z_mm=r['target_pos_m'][2]*1000,ratio=b['fov_ratio'],A_ratio=a['fov_ratio'],range_mm=b['range_m']*1000,
        strict_similarity=int(all(v for k,v in m['checks'].items() if k not in ('A','B'))),
        also_near=int(near),within_A=int(m['checks']['A']),delta_range_mm=m['range_delta_mm'],target_view_deg=m['target_view_deg']))
stable=[x for x in rows if x['stable']]
assert len(stable)==101 and all(x['strict_similarity'] and x['also_near'] and x['within_A'] for x in stable)
assert abs(min(x['ratio'] for x in stable)-proposed['stable']['B_min_fov'])<1e-10
table('geometry/refinement_per_step.csv',rows)
save('results/refinement_window.json',dict(candidate=proposed['candidate_id'],trajectory_sha256=sha(trace),candidate_sha256=sha(p),
    nominal=rows[0]['ratio'],terminal=rows[-1]['ratio'],stable_min=min(v['ratio'] for v in stable),stable_max=max(v['ratio'] for v in stable),
    n_match_near_stable=len(stable),min_all_observed=min(v['ratio'] for v in rows),max_all_observed=max(v['ratio'] for v in rows),phase=phase))
