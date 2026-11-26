"""Freeze the same geometry + reference; do not search or query poses again."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import ROOT,V,VERS,sha,indices,verified,j,save,write_rows
import numpy as np
from collections import Counter
A=VERS/V['a']; idx=indices('a')
for name,h in idx.items():assert sha(A/name)==h
domain=j(verified('a','local_safe_domain/local_safe_domain_certificate.json'))
for name,h in domain['files_sha256'].items():assert sha(verified('a','local_safe_domain/'+name))==h
bindings=j(verified('a','audit/frozen_identity.json'))
base='models/stop_bench/'
for name,h in bindings['mesh_hash'].items():assert sha(verified('prep', base+'assets/'+name))==h
for name,h in [(base+'model.xml',domain['model_sha256']),(base+'scene_contract.json',domain['scene_sha256']),('geometry/pair_roster.csv',domain['roster_sha256'])]:
 assert sha(verified('prep',name))==h
geom=j(verified('a','local_safe_domain/local_safe_domain.json'))
route=j(verified('a','bench_trajectory/bench_path_manifest.json'))
for name,h in route['files'].items():assert sha(verified('a','bench_trajectory/'+name))==h
with np.load(verified('a','bench_trajectory/bench_path.npz'),allow_pickle=False) as t:
 q=t['ref'];clock=t['t_s'];assert q.shape==(247,8) and np.array_equal(clock,np.arange(247)*0.002)
 assert np.all(q[:,1:]==q[0,1:]) and np.all(q[:,6]==-.025) and np.all(q[:,7]==.025)
 assert np.array_equal(q[0],q[-1]) and np.array_equal(q[0],bindings['reference_q8'])
 assert np.allclose(q[[76,170],0]-q[0,0],[.00015,-.00015],rtol=0,atol=3e-16)
assert domain['n_pairs']==85 and domain['unresolved_cells']==domain['unresolved_geom_pairs']==0
assert len(bindings['mesh_hash'])==10 and not domain['motion_permission']
files_map={'a':['bench_trajectory/bench_path.npz','bench_trajectory/bench_path.csv','bench_trajectory/bench_path_manifest.json','local_safe_domain/local_safe_domain_certificate.json','local_safe_domain/local_safe_domain.json','reachable_sets/stop_reachable_set_certificate.json','reachable_sets/reachable_set_model.json','reachable_sets/zero_step_dynamics.json','tests/legacy_replay/result.json','tests/current_local_cases/summary.json','tests/step0_capability.json','tests/hold_protocol.json','admission/first_integration.json','admission/试验预算与停机条件.json','admission/start_87z9c4y_/start_vectors.npz','controller_integration/preflight_index.json'],
'prep':[base+'scene_contract.json',base+'model.xml','geometry/joint_limits.csv','geometry/pair_roster.csv','source/stop_owner.py','configs/planning_limit_provenance.json']+[base+'assets/'+x for x in bindings['mesh_hash']],
'05':['results/停止决策.json','raw_index/history_summary.json'],'04a':['results/decision.json','certificate_binding/coverage.json'],'03a':['api_audit/upstream_origin.json','api_audit/api_receipt.json'],'02':['results/decision.json']}
rows=[]
for version,names in files_map.items():
 for name in names:
  p=verified(version,name);rows.append(dict(version=V[version],name=name,sha256=sha(p),source=str(p),manifest_hash=sha(p.parents[len(Path(name).parts)-1]/'SHA256SUMS')))
write_rows('audit/parent_sources.csv',rows)
save('local_geometry_binding/binding.json',dict(status='PASS',predecessor=V['a'],predecessor_manifest=sha(A/'SHA256SUMS'),
 parent_files_read_back=len(idx),model_sha256=domain['model_sha256'],scene_sha256=domain['scene_sha256'],roster_sha256=domain['roster_sha256'],
 trajectory_sha256=route['files']['bench_path.npz'],mesh_sha256=bindings['mesh_hash'],joint_limits_sha256=bindings['joint_limit_hash'],
 box=domain['actual_q8_bounds'],limiting_pair=domain['limiting_geoms'],lower_m=domain['minimum_clearance_conservative_m'],
 all_85_original_pairs=True,recomputed_geometry=False,nonresolved=0,reference_rows=247,intervals=246,sim_reference_span_s=.492,
 six_axis_variable='Joint1 only',waypoint_index=[76,170],fingers_m=q[0,6:].tolist(),initial_q8=q[0].tolist(),motion_permission=False))
print(len(idx),'sealed parent files and',len(rows),'named sources checked')
