"""Final cross-check against the archived experiment; no physics or actuator APIs."""
from pathlib import Path
from collections import Counter, defaultdict
import hashlib, json, re, subprocess, sys
import numpy as np
from io06c import ROOT, VERS, NAMES, index, verified, records, sha, get, dump
sys.path.insert(0, str(ROOT / 'admission'))
from assess import evaluate

def check():
    for path in index('06B'):
        verified('06B', path)
    frozen = records(ROOT/'audit/frozen_sources.csv')
    for row in frozen:
        assert sha(row['path']) == row['sha256']
        assert sha(VERS/row['version']/'SHA256SUMS') == row['parent_manifest_sha256']
    portable = records(ROOT/'audit/可移交的冻结输入.csv')
    for row in portable:
        assert sha(row['origin']) == sha(ROOT/row['relative']) == row['sha256']
    eq = get(ROOT/'equilibrium/bound_candidate.json')
    bound = get(ROOT/'geometry_binding/binding.json')
    vec = np.load(ROOT/'equilibrium/new_initial_108.npy', allow_pickle=False)
    assert vec.shape == (108,) and hashlib.sha256(vec.tobytes()).hexdigest() == bound['source_state_hash']
    assert sha(ROOT/'equilibrium/new_initial_108.npy') == eq['initial_state_file_sha256']
    old = verified('06A','bench_trajectory/bench_path.npz')
    assert sha(old) == bound['old_path_hash']
    with np.load(old) as p, np.load(ROOT/'equilibrium_search/bench_path.npz') as q:
        refs = q['ref']
        assert q['t_s'].tobytes()==p['t_s'].tobytes() and refs[:,0].tobytes()==p['ref'][:,0].tobytes()
        assert refs.shape==(247,8) and all(len(set(refs[:,i]))==1 for i in range(1,8))
        assert all(refs[0,i]!=p['ref'][0,i] for i in range(1,8))
    fcl = records(ROOT/'geometry_binding/native_pairs.csv')
    groups=defaultdict(set)
    for r in fcl:
        assert int(r['collision'])==0 and float(r['distance_m'])>0
        groups[r['pose']].add((r['i'],r['j']))
    assert len(fcl)==425 and len(groups)==5 and all(len(g)==85 for g in groups.values())
    assert len({frozenset(g) for g in groups.values()})==1
    graph = get(ROOT/'interval_transition/finite_coverage.json')
    paths={'state_hash':'finite_states.npz','interval_hash':'finite_enclosures.npz','force_static_solver_data_hash':'finite_coefficients.npz'}
    for field,p in paths.items():
        assert sha(ROOT/'interval_transition'/p)==graph[field]
    domain=get(ROOT/'geometry_binding/local_safe_domain.json')
    count=0
    with np.load(ROOT/'interval_transition/finite_states.npz') as x, np.load(ROOT/'interval_transition/finite_enclosures.npz') as e, np.load(ROOT/'interval_transition/inflight_extra.npz') as extra:
        assert np.array_equal(x['frozen'][:,0,:],x['normal']) and np.array_equal(x['frozen'][:,-1,:],extra['source'])
        assert np.array_equal(x['references'],refs)
        for y,z in [(x['normal'][1:],e['normal']),(x['frozen'][:,1:,:],e['frozen']),(extra['destination'],extra['enclosures'])]:
            assert np.isfinite(y).all() and np.isfinite(z).all()
            assert np.all(z[...,0] <= y[...,:8]) and np.all(y[...,:8] <= z[...,1])
            assert np.all(z[...,2] <= y[...,8:16]) and np.all(y[...,8:16] <= z[...,3])
            assert np.all(z[...,0] >= domain['lower']) and np.all(z[...,1] <= domain['upper'])
            count += y[...,0].size
    assert count==61255
    with np.load(ROOT/'terminal_invariant/finite_membership.npz') as m:
        inside=m['contained']
        assert inside.shape==(247,248) and np.all(inside[:,-1])
        assert int(inside[:,0].sum())==39 and np.all(inside[:,1:]>=inside[:,:-1])
        assert np.array_equal(inside.argmax(axis=1),m['first_final_suffix']) and int(m['first_final_suffix'].max())==142
    entry=get(ROOT/'terminal_invariant/finite_entry_certificate.json')
    all_cert=get(ROOT/'stop_reachable_sets/combined_certificate.json')
    assert all_cert['finite_entry']==entry and entry['number_of_tested_points']==inside.size
    for p,h in all_cert['named_certificates'].items():
        assert sha(ROOT/p)==h
    for script in ['soft_constraint_energy/verify_results.py','supervisor_tests/test_review.py']:
        subprocess.run([sys.executable,'-B',str(ROOT/script)],cwd=ROOT,check=True)
    ids,decision,matrix=evaluate()
    record=get(ROOT/'admission/decision.json')
    assert matrix==records(ROOT/'admission/准入矩阵.csv') and record['source_binding']==ids
    assert decision['result']=='BLOCKED' and record['result']=='FIRST_INTEGRATION_BLOCKED'
    assert dict(Counter(r['status'] for r in matrix))==record['matrix_counts']
    assert not any(record['actual_counts'].values())
    assert get(ROOT/'admission/首次积分预算.json')['permitted_native_steps']==0
    figs=get(ROOT/'figure_manifest.json')
    for row in figs:
        for p,h in row['files'].items():
            assert sha(ROOT/p)==h
        num=get(ROOT/f"figures/numerical_sources/{row['id']}.json")
        for p,h in num['inputs'].items():
            assert sha(ROOT/p)==h
        assert (ROOT/f"figures/thesis_png/{row['id']}.png").read_bytes()[:8]==b'\x89PNG\r\n\x1a\n'
        assert (ROOT/f"figures/thesis_pdf/{row['id']}.pdf").read_bytes()[:5]==b'%PDF-'
    for r in (ROOT/'reports').glob('*.md'):
        for target in re.findall(r'\]\(([^)]+)\)',r.read_text()):
            assert (r.parent/target).is_file(),(r,target)
    return dict(status='PASS',meaning='bytes, bounded mathematical graph and negative admission result are consistent',
                predecessor_manifest_files=len(index('06B')),frozen_sources=len(frozen),portable_inputs=len(portable),
                physical_sources_created=0,static_FCL_pairs_verified=len(fcl),finite_edges_in_geometry=count,
                terminal_memberships_checked=int(inside.size),terminal_prefixes_entered=247,
                physically_qualified_prefixes=0,diagnostic_cases=23,figures=len(figs),budget_steps=0,
                admission=record['result'],actual_counts=record['actual_counts'])

if __name__=='__main__':
    result=check()
    if '--archive' in sys.argv:
        dump('audit/final_readback.json',result)
        names=['admission/decision.json','admission/准入矩阵.csv','admission/首次积分预算.json','audit/任务原文.txt',
               'audit/opening.json','audit/final_readback.json','audit/frozen_sources.csv','audit/可移交的冻结输入.csv',
               'geometry_binding/binding.json','stop_reachable_sets/combined_certificate.json','figure_manifest.json',
               'thesis_summary/第一阶段写作提纲与正文.md','thesis_summary/历史来源与论点.csv','reports/SIM-VT-ROBUST-06C_总报告.md']
        dump('experiment_manifest.json',dict(version=ROOT.name,source='frozen simulation bench; full original control ownership; offline only',
             parent=NAMES['06B'],result=result,receipts={p:sha(ROOT/p) for p in names},M0_M6='HOLD',
             package_manifest='handoff/HANDOFF_SHA256SUMS',package_verification='handoff/双包独立解压回执.json'))
    print(json.dumps(result,ensure_ascii=False))
