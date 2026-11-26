"""Read only selected sealed bytes. Do not import MuJoCo or any parent module."""
import csv
import hashlib
import io
import json
from collections import Counter
from functools import lru_cache
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parent
VERSIONS = OUT.parent.parent
VERS = {
    'P':'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315',
    'A':'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20',
    'C':'SIM-VT-ROBUST-06C_20261124T051440Z_5bc589',
    'D':'SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c',
    'E':'SIM-VT-ROBUST-06E_20261124T065303Z_32d678',
    'F':'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f',
    'H':'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06',
    'I':'SIM-VT-ROBUST-06I_20261124T124347Z_aadca7'
}
checked = []
def sha(b):
    return hashlib.sha256(b).hexdigest()
@lru_cache(None)
def pins(ver):
    p=(VERSIONS/VERS[ver]/'SHA256SUMS').read_bytes()
    return dict((name,h) for h,name in (s.split('  ',1) for s in p.decode('utf-8-sig').splitlines())),sha(p)
@lru_cache(None)
def raw(key):
    ver,name=key.split('/',1)
    path=VERSIONS/VERS[ver]/name
    b=path.read_bytes()
    hashes,manifest_sha=pins(ver)
    assert hashes[name]==sha(b),str(path)
    checked.append(dict(key=key,relative_to_versions=str(path.relative_to(VERSIONS)),size=len(b),sha256=sha(b),parent_sums_sha256=manifest_sha))
    return b
def obj(k):return json.loads(raw(k))
def rows(k):return list(csv.DictReader(io.StringIO(raw(k).decode('utf-8-sig'))))
def output(n,x):
    (OUT/n).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
def main():
    ids=obj('F/native_launcher_06f/identity_receipt.json')['identities']
    fixed=obj('H/inputs/freeze.json')
    term=obj('E/terminal_candidates/selected_shape_definition.json')
    fold=obj('F/prefix_rebinding/final_binding.json')
    proof=obj('F/strip5_branch_bound/full_inclusion.json')
    assert proof['radii'][0]['radius_den']==32
    r32=proof['radii'][0]
    cells=[x for x in rows('F/strip5_branch_bound/strip5_cells.csv') if int(x['radius_den'])==32]
    leaves=[x for x in cells if x['is_leaf']=='True']
    assert len(cells)==63 and len(leaves)==32 and all(x['status_A']==x['status_B']=='PASS' for x in leaves)
    assert r32['C_unresolved']==0 and r32['B_P_norm_upper']<1/32 and term['squared_radius_exact']=='1/1024'
    assert ids==fixed['identities'] and fold['proof_sha256']==sha(raw('F/strip5_branch_bound/full_inclusion.json'))
    dpolicy=raw('D/settling_criteria/policy.json')
    frames=[rows('F/prefix_rebinding/'+f) for f in ('247_prefix.csv','493_timing.csv','986_inflight.csv')]
    assert [len(x) for x in frames]==[247,493,986]
    assert all(x['terminal_proof_sha256']==fold['proof_sha256'] and x['path_sha256']==ids['bench_path_hash']
               and x['policy_sha256']==sha(dpolicy) and x['finite_and_same_fiber_invariance']=='True' for group in frames for x in group)
    assert all(sorted(int(x['id']) for x in y)==list(range(len(y))) for y in frames[:2])
    branches=frames[2]
    ids3={(int(x['prefix']),int(x['branch']),int(x['offset'])) for x in branches}
    assert len(ids3)==986 and {i for i,j,k in ids3}==set(range(247)) and {j for i,j,k in ids3}==set(range(493))
    per_branch=Counter((i,j) for i,j,k in ids3)
    assert set(per_branch.values())=={2} and {k for i,j,k in ids3}=={0,1}
    path=raw('C/equilibrium_search/bench_path.npz')
    assert path==raw('E/bench_single_axis/bench_path.npz') and sha(path)==ids['bench_path_hash']
    ref_csv='C/equilibrium_search/bench_path.csv'
    with np.load(io.BytesIO(path),allow_pickle=False) as data:
        q,t=data['ref'],data['t_s']
    assert q.shape==(247,8) and q.dtype.str=='<f8' and t.shape==(247,) and np.array_equal(t,np.arange(247)*.002)
    fields=['q%d_rad'%i for i in range(1,7)]+['left_m','right_m']
    csv_q=np.array([[float(row[k]) for k in fields] for row in rows(ref_csv)],dtype='<f8')
    assert q.tobytes()==csv_q.tobytes()
    assert np.all(q[:,1:]==q[0,1:]) and q[0].tolist()==fixed['reference']
    assert np.ptp(q[:,0])>0 and q[0,6:].tolist()==[-.02499,.02499]
    (OUT/'reference_247.csv').write_bytes(raw(ref_csv))
    binding=obj('C/geometry_binding/binding.json')
    roster=rows('P/geometry/pair_roster.csv')
    required=[(r['a'],r['b']) for r in roster if r['relation']=='must_check']
    cont=rows('C/geometry_binding/pair_interval_separators.csv')
    refs=rows('I/same_state_fcl/pair_reference.csv')
    assert [(x['body_a'],x['body_b']) for x in refs]==required
    assert set(required)=={(x['geom_i'],x['geom_j']) for x in cont}
    assert len(required)==len(cont)==85 and all(r['status']=='CERTIFIED' for r in cont)
    assert all(not r['final_one_observation_m'] and not r['final_zero_observation_m'] for r in refs)
    limiting=min(cont,key=lambda x:float(x['continuous_distance_lower_m']))
    assert float(limiting['continuous_distance_lower_m'])==binding['continuous_lower_m']==fold['full_geometry_lower_m']
    state=raw('F/native_launcher_06f/initial.bin')
    assert sha(state)==ids['initial_state_hash'] and state==bytes.fromhex(fixed['initial_hex'])==raw('H/inputs/initial.bin')
    layout=rows('I/final_elf_preflight/frozen_slots.csv')
    assert len(layout)==108 and b''.join(bytes.fromhex(x['signed_source_hex']) for x in layout)==state
    values=np.frombuffer(state,dtype='<f8')
    by_component={name:[float(values[int(x['slot'])]) for x in layout if x['component']==name] for name in {x['component'] for x in layout}}
    assert by_component['ctrl']==q[0].tolist() and by_component['time']==[0.0] and by_component['qpos']==obj('C/equilibrium/bound_candidate.json')['q8']
    binding_rows=[('P/source/stop_owner.py','stop_owner_hash'),('C/geometry_binding/local_safe_domain.json','local_domain_hash'),
                  ('E/terminal_candidates/selected_shape_definition.json','terminal_set_hash'),('C/equilibrium/bound_candidate.json','equilibrium_hash')]
    for path,key in binding_rows:assert sha(raw(path))==ids[key]
    for key in ('F/native_launcher_06f/ownership.py','F/watchdog/monitor.py','F/watchdog/receipt.json','E/bench_single_axis/plan_phases.csv',
                'F/terminal_invariance/strip5_constraint_map.json','H/release_candidate/native/native.cpp','H/inputs/watchdog_policy.json',
                'H/release_candidate/RELEASE_CANDIDATE_MANIFEST.json','H/admission/ONE_SHOT_RELEASE_CONTRACT.json',
                'H/independent_observer/verify.py','H/independent_observer/frozen_numeric.py','I/parent_child_handshake/summary.json',
                'I/off_guest_witness/deployment_status.json','I/admission/decision.json','H/persistent_ledger/budget.py',
                'H/trust_anchor/authority.py','C/geometry_binding/geometry_proof.json','F/single_axis_preflight/receipt.json','A/bench_trajectory/bench_path.npz'):
        raw(key)
    min_static=min(refs,key=lambda x:float(x['signed_reference_m']))
    assert ids['bench_path_hash']!=sha(raw('A/bench_trajectory/bench_path.npz'))
    result=dict(evidence_scope='archived input and archived results only',new_model_sha256=None,old_ids=ids,
                reference=dict(source_npz_sha256=ids['bench_path_hash'],source_csv_sha256=sha(raw(ref_csv)),source_rows=247,intervals=246,span_s=float(t[-1]),delta_s=.002,axes=fields,
                               index0=q[0].tolist(),j1_min=float(q[:,0].min()),j1_max=float(q[:,0].max()),fixed_columns=7,actual_initial_qpos=by_component['qpos']),
                homogeneous_cases=dict(prefixes=247,timings=493,inflight=986,offsets=[0,1],last_reference_indices=sorted({int(x['last_reference_row']) for x in branches}),old_latest_entry_s=max(float(x['final_entry_s']) for x in branches),old_latest_finite_end_s=max(float(x['finite_end_s']) for x in branches)),
                terminal=dict(state_components=['q8','v8','warm8'],radius=1/32,squared_radius=1/1024,source_sha256=fold['proof_sha256'],nodes=63,leaves=32,unresolved=0,old_successor_upper=r32['B_P_norm_upper'],assumptions=proof['conditions']),
                geometry=dict(roster_relation_counts=dict(Counter(x['relation'] for x in roster)),pairs_must_check=85,old_local_min_lower_m=binding['continuous_lower_m'],
                              local_limiting_pair=binding['limiting_pair'],old_static_min_m=float(min_static['signed_reference_m']),static_limiting_pair=[min_static['body_a'],min_static['body_b']],new_static_measurements=None),
                state=dict(bytes=len(state),slots=len(layout),spec=obj('F/single_axis_preflight/receipt.json')['state_spec'],by_component_counts={k:len(v) for k,v in sorted(by_component.items())}),
                historical_budget=obj('I/admission/decision.json')['effective_step_budget'],
                current_work=dict(model_loads=0,model_compiles=0,mj_step_calls=0,worker_launches=0,new_software_trials=0,official_authorizations=0))
    output('bench_binding.json',result)
    output('source_hashes.json',dict(parent_versions=VERS,files=sorted(checked,key=lambda x:x['key'])))
    print(json.dumps(dict(verified_files=len(checked),rows=247,prefixes=len(frames[0]),timings=len(frames[1]),inflight=len(ids3),pairs=len(required),leaves=len(leaves))))
if __name__=='__main__': main()
