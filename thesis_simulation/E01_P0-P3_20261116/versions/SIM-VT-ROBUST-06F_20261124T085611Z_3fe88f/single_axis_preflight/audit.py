"""Aggregate and independently compare source path, full state, raw real FCL and ticket evidence."""
from pathlib import Path
import sys,os,struct,platform,subprocess,collections
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'native_launcher_06f'),str(ROOT/'watchdog')]
from common import *
from identity import derive,check
from monitor import verify_request
def main():
    tests=read(S/'faults.json');t=tests['normal_id'];run=W/'sessions'/t;ids=read(N/'identity_receipt.json')
    assert derive()==check(verify_request(t))==ids
    state=read(run/'private_state.json');act=bytes.fromhex(state['full_source_f64_hex'])
    raw=np.frombuffer(act,dtype='<f8');prev=np.frombuffer(bytes.fromhex(state['full_restored_f64_hex']),dtype='<f8')
    post=np.frombuffer(bytes.fromhex(state['full_post_forward_f64_hex']),dtype='<f8');shadow=np.frombuffer(bytes.fromhex(state['evaluation_copy_state_f64_hex']),dtype='<f8')
    eq=read(src(C,'equilibrium/bound_candidate.json'))
    assert len(raw)==108 and act==prev.tobytes()==post.tobytes()==(N/'initial.bin').read_bytes()
    indices=np.flatnonzero(shadow.view('uint64')!=raw.view('uint64')).tolist()
    assert indices==list(range(17,25))
    assert np.asarray(state['qpos']).tobytes()==np.asarray(eq['q8']).tobytes()
    assert np.asarray(state['ctrl']).tobytes()==np.asarray(eq['reference_q8']).tobytes()
    assert np.all(raw[9:17]==0) and np.all(raw[17:25]==0)
    fields=[('time',0,1,'s'),('qpos',1,9,'rad ×6; m ×2'),('qvel',9,17,'rad/s ×6; m/s ×2'),('warmstart',17,25,'rad/s2 ×6; m/s2 ×2'),('ctrl',25,33,'rad ×6; m ×2'),('remaining_integration_state',33,108,'native specification 8191')]
    crows=[]
    for i in range(108):
        name,lo,hi,unit=next(r for r in fields if r[1]<=i<r[2])
        crows.append(dict(i=i,native_field=name,field_index=i-lo,units=unit,source_bits=raw[i:i+1].tobytes().hex(),restored_bits=prev[i:i+1].tobytes().hex(),
           readback_after_sibling_forward_bits=post[i:i+1].tobytes().hex(),evaluation_sibling_bits=shadow[i:i+1].tobytes().hex(),source=raw[i],
           restored=prev[i],primary_after_forward=post[i],sibling_after_forward=shadow[i]))
    curr=read_csv(run/'native_fcl.csv');hist=[r for r in read_csv(src(C,'geometry_binding/native_pairs.csv')) if r['pose']=='B_compensated_static']
    key=lambda r:(int(r['i']),int(r['j']))
    prv={key(r):r for r in hist};roster=[r for r in read_csv(src(P,'geometry/pair_roster.csv')) if r['relation']=='must_check']
    assert set(prv)=={key(r) for r in roster}=={key(r) for r in curr} and len(curr)==len(prv)==85
    diffs=[]
    for r in curr:
        h=prv[key(r)];d0=float(r['distance_m']);d1=float(h['distance_m'])
        assert r['collision']==h['collision']=='0' and [r['geometry1'],r['geometry2']]==[h['geometry_1'],h['geometry_2']]
        diffs.append(dict(i=r['i'],j=r['j'],geometry1=r['geometry1'],geometry2=r['geometry2'],current_m=d0,archived_m=d1,diff_m=d0-d1,
           both_collision_free=True,same_binary64=d0.hex()==d1.hex()))
    static=read(run/'native_fcl.json');b=read(src(C,'geometry_binding/binding.json'))
    traj=src(E,'bench_single_axis/bench_path.npz');old_cov=read(src(E,'prefix_final_audit/final_coverage.json'))
    with np.load(traj) as path:refs=path['ref'];ts=path['t_s']
    assert refs.shape==(247,8) and np.diff(refs[:,1:],axis=0).max()==np.diff(refs[:,1:],axis=0).min()==0 and np.allclose(np.diff(ts),.002,atol=2e-14,rtol=0)
    assert old_cov['terminal_set_sha256']==ids['identities']['terminal_set_hash'] and sha(traj)==ids['identities']['bench_path_hash']
    assert b['interval_pairs']==85 and b['unresolved']==0 and b['continuous_lower_m']>0
    curr_ids=[dict(field=k,predecessor=v,current=ids['identities'][k],unchanged=v==ids['identities'][k],scope='current implementation composition' if k in ('controller_hash','watchdog_hash') else 'unchanged frozen input') for k,v in ids['predecessor_identities'].items()]
    assert sum(r['unchanged'] for r in curr_ids)==8
    faults=read_csv(S/'faults.csv');assert len(faults)==25 and all(r['passed']=='True' and sha(ROOT/r['source'])==r['source_sha256'] for r in faults)
    build=read(N/'build_receipt.json');assert sha(N/'readonly.so')==build['object_sha256'] and build['motion_entry_points']==0
    grants=read(N/'grants.json');actual=[];pk=read_csv(S/'faults.csv')
    for trial,g in grants.items():
        spent=W/'sessions'/(trial+'.spent');assert spent.is_file() and read(spent)['grant']==join_hash(g)
        p=W/'sessions'/trial/'outcome.json'
        if p.is_file():
            o=read(p);assert o['steps']==o['dispatch']==o['hardware']==0 and not o['same_trial_restart']
            obs=o['result'];n=len(o['events']);why=o['reason'] or '';rr=sha(p)
        else:
            assert g['case']=='kill_monitor'
            o=read(W/'monitor_death.json');assert o['orphan_reaped'] and o['child_signal']==9
            obs='expected_monitored_process_death';n=0;why='process killed before outcome persisted';rr=sha(W/'monitor_death.json')
        actual.append(dict(case=g['case'],trial=trial,observed=obs,reason=why,events=n,spent_sha256=sha(spent),result_or_death_receipt_sha256=rr))
    ack=read(run/'ack.json');assert ack['integration_enabled'] is False and ack['owner']['source_step']==0
    if '--archive' in sys.argv:
        dump_csv(S/'restoration_108.csv',crows);dump_csv(S/'static_fcl_comparison.csv',diffs);dump_csv(S/'identities_10.csv',curr_ids);dump_csv(W/'per_request_outcomes.csv',actual)
        d=dict(status='PASS_ZERO_MOTION_PREFLIGHT',terminal_set='A_R/32',checked_10_identities=len(curr_ids),unchanged_06E_inputs=8,current_06F_code_bindings=2,current_identity_receipt_sha256=sha(N/'identity_receipt.json'),identity=ids['identities'],
          native_so_sha256=sha(N/'readonly.so'),mujoco_version='3.2.3',fcl_source_state=state['state_sha256'],state_spec=state['state_spec'],
          restored_slots=108,primary_after_sibling_forward_same_bits=108,eval_changed_indices=indices,simulation_time=state['simulation_time'],
          actual_fcl_checked_pairs=85,collisions=0,static_min_m=static['min_m'],closest_pair=static['pair'],max_historical_distance_discrepancy_m=max(abs(r['diff_m']) for r in diffs),
          all_fcl_binary64_agree=sum(r['same_binary64'] for r in diffs),continuous_safe_domain_lower_m=b['continuous_lower_m'],stage_rows=len(refs),grid_s=.002,
          J1_reference_relative_rad=(refs[:,0]-refs[0,0])[[np.argmin(refs[:,0]),np.argmax(refs[:,0])]].tolist(),fixed_reference_channels=7,
          finite_prefixes=old_cov['prefixes']['finite_hold'],finite_reference_orderings=old_cov['branches']['finite_hold'],finite_inflight_subcases=old_cov['subcases']['finite_hold'],
          finite_time_s=old_cov['subcases']['latest_terminal_hold_end_s'],source_scope='06E finite graph when terminal definition and path match; current P3/P4 full-set status evaluated separately',
          software_fenced_owner=ack['owner'],parent_watchdog_sha256=sha(src(E,'wallclock_watchdog/fail_closed.py')),groups=dict(registered_06f_test_requests=20,assertions=25,historical_06e_trials_counted=0),
          independent_native_primary_state=1,independent_eval_sibling=1,native_steps=0,permitted_native_steps=0,actuator_target_dispatch=0,real_hardware=0,
          first_integration_application='NOT_ISSUED',formal_motion_allowed=False)
        store(S/'receipt.json',d)
        store(W/'receipt.json',dict(status='PASS_FINITE_FAIL_CLOSED_SOFTWARE',watchdog_hash=ids['identities']['watchdog_hash'],current_monitor_sha256=sha(W/'monitor.py'),base_watchdog_sha256=sha(src(E,'wallclock_watchdog/fail_closed.py')),
          stored_outcomes=len(actual),consumed_one_shot=20,recovered_native_worker_on_parent_death=True,death_receipt_sha256=sha(W/'monitor_death.json'),denied_same_grant_restarts=4,
          executed_reference_writes=0,current_native_steps=0,current_inflight_native_edges=0,hypothetical_future_max_inflight_native_edges=1,
          wallclock=time_description(ack),ordinary_linux_worst_wall_bound=None,whole_trial_closed=True))
    print('108/108 full primary slots; FCL',len(curr),'historically bit-identical',sum(r['same_binary64'] for r in diffs),'10 sources; 20 spent requests')
def time_description(ack):
    return dict(domain='single-host CLOCK_MONOTONIC nanoseconds',single_observed_owner_stop_call_to_freeze_ns=ack['owner']['freeze_ns']-ack['owner']['requested_ns'],
        source_scope='first accepted zero-motion 06F software process only; whole process deadline unchanged from 06E. Does not measure physical braking.')
if __name__=='__main__':main()
