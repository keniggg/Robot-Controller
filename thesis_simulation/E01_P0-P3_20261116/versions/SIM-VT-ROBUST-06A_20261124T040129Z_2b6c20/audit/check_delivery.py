"""Independent readback of sources, native pair rosters, reference, admissions and figure lineage."""
import argparse
import csv
import hashlib
import json
import math
import re
import struct
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def read(rel):
    return json.loads((ROOT / rel).read_bytes())


def csv_rows(rel):
    with (ROOT / rel).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def sha(rel):
    h = hashlib.sha256()
    with (ROOT / rel).open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def check_hashes(rows, prefix=Path()):
    for name, expected in rows.items():
        assert sha(prefix / name) == expected, name


def verify():
    parents = subprocess.run([sys.executable,'-B',str(ROOT/'audit/freeze_inputs.py'),'--readback'],
                             text=True,capture_output=True,check=True).stdout.strip()
    geom = read('local_safe_domain/local_safe_domain_certificate.json')
    check_hashes(geom['files_sha256'],Path('local_safe_domain'))
    small=read('local_safe_domain/initial_domain/geometry_proof.json')
    check_hashes(small['input_hashes'], Path('local_safe_domain/initial_domain'))
    assert small['cell_pair_certificates'] == geom['n_pairs'] == 85
    assert geom['unresolved_cells'] == geom['unresolved_geom_pairs'] == 0 and min(geom['actual_half_width'])>0
    assert geom['minimum_clearance_conservative_m']>0 and geom['all_pair_certificates_cover_box_interior']
    states=csv_rows('local_safe_domain/local_static_states.csv')
    interior = {s['native_query_id'] for s in states if s['inside']=='True'}
    out = {s['native_query_id'] for s in states if s['inside']=='False'}
    assert len(interior) == 473 and len(out)==1 and not(out & interior)
    queries = defaultdict(set)
    hits = Counter()
    sampled_min = float('inf')
    for row in csv_rows('local_safe_domain/all_native_pairs.csv'):
        q = row['pose']
        pair = (row['geom_i'],row['geom_j'])
        assert pair not in queries[q]
        queries[q].add(pair)
        hits[q] += int(row['collision'])
        if q in interior:
            sampled_min=min(sampled_min,float(row['distance_m']))
    template = next(iter(queries.values()))
    assert set(queries)==interior|out and len(template)==85 and all(x==template for x in queries.values())
    assert not sum(hits[q] for q in interior) and sum(hits[q] for q in out)==6
    assert math.isclose(sampled_min, geom['local_sampled_minimum_clearance_m'],abs_tol=1e-12)
    example_pairs=csv_rows('local_safe_domain/local_collision_counterexamples.csv')
    assert len(example_pairs)==6 and all(r['is_in_local_domain']=='False' for r in example_pairs)

    path=read('bench_trajectory/bench_path_manifest.json')
    check_hashes(path['files'],Path('bench_trajectory'))
    check_hashes(path['input_hashes'])
    with np.load(ROOT/'bench_trajectory/bench_path.npz',allow_pickle=False) as z:
        t,q=z['t_s'],z['ref']
    assert q.shape==(247,8) and np.array_equal(t,np.arange(247)*.002)
    cr=csv_rows('bench_trajectory/bench_path.csv')
    assert [int(r['index']) for r in cr]==list(range(len(t)))
    assert np.array_equal(t,[float(r['time_s']) for r in cr])
    assert np.array_equal(q,np.array([[float(r[k]) for k in path['axis_order']] for r in cr]))
    box=np.asarray(geom['actual_q8_bounds'])
    assert np.all((q>=box[:,0]) & (q<=box[:,1])) and np.all(q[:,1:]==q[0,1:])
    assert np.array_equal(q[0],q[1]) and np.array_equal(q[0],q[-2]) and np.array_equal(q[0],q[-1])
    for leg in path['legs']:
        i,j=leg['start_index'],leg['end_index']
        u=np.linspace(0.,1.,j-i+1)
        ref=q[i,0]+(q[j,0]-q[i,0])*(10*u**3-15*u**4+6*u**5)
        assert np.max(np.abs(q[i:j+1,0]-ref))<9e-16
    assert np.allclose(q[[76,170],0]-q[0,0],[.00015,-.00015],rtol=0,atol=3e-16)
    assert np.all(q[:,6]==-.025) and np.all(q[:,7]==.025)

    s=read('reachable_sets/stop_reachable_set_certificate.json')
    check_hashes(s['provenance'])
    assert s['frozen_path']['sha256']==path['files']['bench_path.npz'] and s['status']=='BLOCKED'
    assert s['native_nonideal_energy_upper_J'] is None and s['actual_post_stop_clearance_bound_m'] is None
    assert s['min_nonideal_budget_remaining_J']>0 and np.all(np.array(s['ideal_coordinate_max_deviation'])<np.array(geom['actual_half_width']))
    phases=Counter(r['phase'] for r in csv_rows('reachable_sets/stop_reachable_set.csv'))
    assert len(phases)==7 and set(phases.values())=={8}
    targets=read('reachable_sets/native_error_budget_target.json')
    assert float(targets['first_positive_sample_whose_equality_storage_slice_exceeds_remaining']['position_storage_slice_J'])>targets['remaining_J']
    gate=read('admission/first_integration.json')
    matrix=csv_rows('admission/首次积分准入矩阵.csv')
    assert matrix==gate['matrix']
    assert {r['id']:r['status'] for r in matrix if r['status']!='PASS'}=={'C':'BLOCKED','D':'PARTIAL','N':'BLOCKED','O':'PARTIAL'}
    output=subprocess.run([sys.executable,'-B',str(ROOT/'admission/review.py')],check=True,capture_output=True,text=True).stdout.strip()
    assert output.startswith('BLOCKED')
    start_path=Path(gate['local_start_evidence'])
    initial=read(start_path)
    with np.load(ROOT/start_path.parent/'start_vectors.npz',allow_pickle=False) as z:
        for name,field in [('intended_initial_state','source_state_hash'),('native_static_q_with_ctrl_zero','actual_private_state_hash')]:
            assert hashlib.sha256(z[name].astype('<f8').tobytes()).hexdigest()==initial[field] and len(z[name])==108
        assert np.array_equal(z['r8'],q[0])
    assert initial['source_state_hash']!=initial['actual_private_state_hash']
    assert initial['steps']==0 and not initial['intended_state_installed']
    port_index=read('controller_integration/preflight_index.json')
    check_hashes(port_index['source_files'])
    check_hashes(port_index['evidence_sha256'])
    probe=read(port_index['latest_receipt'])
    assert probe['source_state_sha256']==probe['full_state_after_sha256']
    assert probe['observed_pairs']==85 and probe['ctrl_writes']==probe['native_commits']==probe['physics_steps']==0
    refusal=read('admission/native_denial.json')
    assert refusal['gate_sha256']==sha('admission/first_integration.json')
    assert [c['rejection'] for c in refusal['checks']]==['integration_blocked','no_bound_admission']
    ended=read('dynamic_trials/未启动回执.json')
    assert ended['decision_sha256']==refusal['gate_sha256']
    assert all(n==0 for n in ended['actual'].values()) and all(n is None for n in ended['dynamic_measurements'].values())

    figures=read('figures/figure_manifest.json')
    assert len(figures)==5
    sizes=[]
    for f in figures:
        check_hashes(f['files'])
        stem='F%02d'%f['figure']
        numeric=read('figures/numerical_sources/'+stem+'.json')
        check_hashes(numeric['upstream'])
        a=(ROOT/('figures/thesis_png/'+stem+'.png')).read_bytes()
        b=(ROOT/('figures/thesis_pdf/'+stem+'.pdf')).read_bytes()
        assert a.startswith(b'\x89PNG\r\n\x1a\n') and b.startswith(b'%PDF-') and b'%%EOF' in b[-100:]
        sizes.append(struct.unpack('>II',a[16:24]))
        assert min(sizes[-1])>=440
    for name in ('SIM-VT-ROBUST-06A_总报告.md','复现与交接.md'):
        report=ROOT/'reports'/name
        for ref in re.findall(r'\]\(([^)]+)\)',report.read_text()):
            assert (report.parent/ref).is_file(),ref
    return dict(status='PASS_OFFLINE_DELIVERY',parent_readback=parents,geometry_pairs=85,unique_tested_inside_poses=len(interior),
                static_queries_inside=len(interior)*len(template),external_positive_controls=6,
                continuous_bound_m=geom['minimum_clearance_conservative_m'],unresolved=geom['unresolved_cells'],path_rows=len(q),
                q8_static_start_checked=True,original_stop_gate_replayed=True,gate_result=output,
                native_denials_verified=True,physical_trials=0,physical_steps=0,figure_dimensions=sizes,
                wall_measurement_scope='one static and software isolation evidence only',method_B='NOT_STARTED',M0_M6='HOLD')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--archive',action='store_true')
    args=parser.parse_args()
    receipt=verify()
    if args.archive:
        with (ROOT/'audit/final_readback.json').open('x',encoding='utf-8') as f:
            json.dump(receipt,f,ensure_ascii=False,indent=2)
    print(json.dumps(receipt,ensure_ascii=False))
