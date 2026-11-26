"""Check the previous sealed payload, cross-bind new inputs and identify ongoing limitations."""
import hashlib, os, shutil, subprocess, sys
import numpy as np
from io06d import *
def check():
    c=V/names['C']
    hashes={p:sha(verified('C',p)) for p in listing('C')}
    for entry in get(c/'stop_reachable_sets/combined_certificate.json')['named_certificates'].items():
        assert hashes[entry[0]]==entry[1]
    entries=[]
    for k,fs in {'C':['geometry_binding/binding.json','equilibrium/bound_candidate.json','equilibrium/new_initial_108.npy','equilibrium_search/bench_path.npz','geometry_binding/pair_interval_separators.csv','discrete_stability/jacobians.npz','interval_transition/finite_states.npz','interval_transition/finite_enclosures.npz','interval_transition/inflight_extra.npz','soft_constraint_energy/final_energy_certificate.json','terminal_invariant/ellipsoid_parameters.npz','terminal_invariant/finite_membership.npz','terminal_invariant/finite_entry_certificate.json','prefix_coverage/493_branches.csv','supervisor_tests/receipt.json','admission/准入矩阵.csv'],'A':['bench_trajectory/bench_path.npz','admission/wall_watchdog.py','tests/current_local_cases/summary.json','tests/legacy_replay/result.json','controller_integration/native_port.py','controller_integration/boundary.py'],'PREP':['source/stop_owner.py','source/stop_owner_adapter.py','models/stop_bench/model.xml','models/stop_bench/scene_contract.json'],'B':['stop_reachable_sets/combined_certificate.json']}.items():
        for f in fs:entries.append(dict(version=names[k],file=f,source=str(verified(k,f)),sha256=listing(k)[f]))
    parents={k:sha(V/n/'SHA256SUMS') for k,n in names.items()}
    bind=get(c/'geometry_binding/binding.json')
    eq=get(c/'equilibrium/bound_candidate.json')
    state=np.load(c/'equilibrium/new_initial_108.npy')
    assert state.shape==(108,) and hashlib.sha256(state.astype('<f8').tobytes()).hexdigest()==bind['source_state_hash']==eq['state_vector_sha256']
    assert eq['path_sha256']==bind['path_hash']==hashes['equilibrium_search/bench_path.npz']
    with np.load(c/'equilibrium_search/bench_path.npz') as p, np.load(verified('A','bench_trajectory/bench_path.npz')) as old:
        assert np.array_equal(p['ref'][0],eq['reference_q8'])
        assert len(set(map(tuple,p['ref'])))==243 and len(p['t_s'])==247
        assert p['t_s'].tobytes()==old['t_s'].tobytes() and p['ref'][:,0].tobytes()==old['ref'][:,0].tobytes()
        assert all(np.all(p['ref'][:,j]!=old['ref'][:,j]) and np.all(p['ref'][:,j]==p['ref'][0,j]) for j in range(1,8))
    assert bind['equilibrium_hash']==hashes['equilibrium/bound_candidate.json'] and bind['interval_pairs']==85 and not bind['unresolved']
    ell=get(c/'terminal_invariant/ellipsoid_certificate.json')
    assert len(ell['state_scale'])==24 and eq['eq_active'] and ell['equilibrium_identities']['path_sha256']==bind['path_hash']
    e=get(c/'soft_constraint_energy/final_energy_certificate.json')
    ent=get(c/'terminal_invariant/finite_entry_certificate.json')
    assert e['total_proved_finite_edges']==61255 and ent['inside_at_last_boundary']==247 and ent['timing_histories']==493
    assert ent['actual_SETTLED_or_HOLD_time'] is None
    tests=get(c/'supervisor_tests/receipt.json')
    sizes={k:get(verified('A',f)) for k,f in [('new','tests/current_local_cases/summary.json'),('old','tests/legacy_replay/result.json')]}
    assert sizes['new']['passed']==19 and sum(sizes['old'][x] for x in ['owner_tests','pending_tests','measurement_tests'])==50 and tests['new_passes']==23
    data=dict(parent=names['C'],primary_files=len(hashes),parent_manifest_hashes=parents,geometry_binding=bind,
              state_slots=108,state_coordinates=ell['state'],controls='frozen per accepted reference; eq_active and stop latch are fixed modes; time is an index',reference_rows=247,distinct_control_values=243,changed_constant_columns=7,
              native_math_edges=61255,timing_cases=493,finite_vertices=ent['number_of_tested_points'],finite_entry_upper_s=ent['latest_final_suffix_entry_nominal_sim_s'],
              finite_energy_upper_J=e['cumulative_positive_including_extra_upper_J'],original_complete_physical_branches=0,
              predecessor_hold_duration_after_actual_all_settled=None,predecessor_tests=[50,19,23],reintegrations=0)
    return data,entries
if __name__=='__main__':
    d,files=check()
    if '--archive' in sys.argv:
        put('audit/baseline.json',d);table('audit/primary_sources.csv',files)
        shutil.copyfile(verified('C','audit/verify_package.py'),ROOT/'audit/verify_package.py')
        task=Path('/home/zhuyupei/.codex/attachments/4c57f837-f598-462b-8a71-68a38caaf6f4/已粘贴的文本.txt')
        shutil.copyfile(task,ROOT/'audit/任务原文.txt')
        ident=subprocess.check_output(['findmnt','--noheadings','--target',str(ROOT),'--output','SOURCE,TARGET,FSTYPE'],text=True).strip()
        assert '/home/zhuyupei/ssd_data' in ident
        put('audit/opening.json',dict(attachment_sha256=sha(task),storage=ident,free_bytes=shutil.disk_usage(ROOT).free,cpu_affinity=len(os.sched_getaffinity(0)),load_average=os.getloadavg(),mode='offline; bounded concurrency; no device or ROS access'))
    print(d['primary_files'],len(files),d['parent'])
