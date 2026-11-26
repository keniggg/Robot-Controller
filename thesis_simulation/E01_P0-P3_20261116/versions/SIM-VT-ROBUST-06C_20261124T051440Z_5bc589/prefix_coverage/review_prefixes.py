"""Replay reference ownership and the missing physical settling policy for all legal STOP positions.
Every feedback input in this file is synthetic. No native library, trajectory writer or device is used.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'soft_constraint_energy'))
from shared import *

def main():
    eq,path=design()
    owner_src=sealed(PREP,'source/stop_owner.py')
    adapter=sealed(PREP,'source/stop_owner_adapter.py')
    probe=sealed(A,'controller_integration/static_probe.py')
    assert 'policy=None' in probe.read_text() and 'physical_settling_criteria_unbound' in owner_src.read_text()
    sys.path.insert(0,str(owner_src.parent))
    from stop_owner import Clock,EightAxisOwner
    from stop_owner_adapter import ReferenceSchedule
    sc=ReferenceSchedule.from_frozen_path(path,sha(path))
    with sealed(B,'interval_transition/stop_prefix_coverage.csv').open() as src:
        hypoth=list(csv.DictReader(src))
    assert len(hypoth)==493 and len(sc)==247
    graph=read(ROOT/'interval_transition/new_edges.json')
    assert graph['path_sha256']==eq['path_sha256'] and graph['source_state_sha256']==eq['state_vector_sha256']
    result=[]
    for no,rec in enumerate(hypoth):
        k=int(rec['stop_after_accepted_reference'])
        pending=int(rec['adversarial_inflight_rows'])
        last=int(rec['last_accepted_row'])
        assert last==k+pending
        trial='inert-proof-06c-'+str(k)+'-'+str(pending)
        ident=dict(model_hash=eq['model_sha256'],scene_hash=eq['scene_sha256'],path_hash=eq['path_sha256'],source_state_hash=eq['state_vector_sha256'],trial_id=trial)
        auth=dict(scope='software_dry_run',trial_id=trial,path_hash=sc.path_hash)
        dt=2000000
        clk=lambda i,j=0:Clock(i,dt*i,dt*i+j)
        owner=EightAxisOwner(ident,sc,clk(0),policy=None,authorization=auth)
        lease=owner.lease()
        for ix in range(last+1):
            if ix:assert owner.advance(lease,clk(ix),ident)['state']=='RUNNING'
            assert owner.observe(clk(ix,1),ident,q=eq['q8'],dq=[0]*8,reference_echo=sc.at(ix))['state']=='RUNNING'
        observed=owner.request_stop('S','all',clk(last,2),ident)
        assert observed['state']=='STOP_REQUESTED' and owner.lease() is None
        wall=iter([dt*last+3,dt*last+4])
        frozen=owner.accept_stop('S',clk(last,2),ident,wall_reader=lambda:next(wall))
        stale=owner.advance(lease,clk(last,5),ident)
        assert frozen['state']=='REFERENCE_FROZEN' and frozen['reference_index']==last and tuple(frozen['q_reference8'])==sc.at(last)
        assert stale['event']=='stale_reference'
        # Give the owner perfect synthetic stillness and consistent echo even for
        # late branches; failure cannot then be attributed to motion or latency.
        fault=owner.observe(clk(last+1),ident,q=eq['q8'],dq=[0]*8,reference_echo=sc.at(last))
        fail_hold=owner.end_hold(clk(last+1),ident)
        assert fault['state']=='FAULT' and fault['reason']=='physical_settling_criteria_unbound'
        assert fail_hold['state']=='FAULT' and fail_hold['reason']=='latched_fault'
        result.append(dict(request_after_row=k,at_most_one_inflight_row=pending,last_reference_row=last,
            freeze_event=frozen['event'],expired_ticket_event=stale['event'],software_feedback_source='synthetic still state',
            observed_postfreeze_event=fault['reason'],hold_end_attempt=fail_hold['reason'],terminal_event='cannot_emit_ALL_SETTLED_with_policy_None',
            new_equilibrium_state_sha256=eq['state_vector_sha256'],path_sha256=sha(path),actuator_dispatch=0,
            complete_physical_stop_proof=False,arm_settle_upper_sim_s=None,finger_settle_upper_sim_s=None,
            ALL_SETTLED_upper_sim_s=None,finite_hold_end_upper_s=None,wall_upper_s=None))
    rows('prefix_coverage/493_branches.csv',result)
    for k in range(len(sc)):
        subset=[x for x in result if x['request_after_row']==k]
        assert [x['at_most_one_inflight_row'] for x in subset]==([0,1] if k<246 else [0])
    rows('prefix_coverage/247_prefixes.csv',[dict(prefix=k,timing_count=2 if k<246 else 1,full_stop_and_hold_count=0,
         reason='physical_settling_criteria_unbound',physical_sim_time_upper_s=None,actual_wall_deadline_s=None) for k in range(247)])
    save('prefix_coverage/policy_counterexample.json',dict(identities=ids(eq),owner_sha256=sha(owner_src),adapter_sha256=sha(adapter),binding_probe_sha256=sha(probe),
        owner_methods=['EightAxisOwner.request_stop','EightAxisOwner.accept_stop','EightAxisOwner.observe','EightAxisOwner.end_hold'],
        unique_prefixes=247,unique_finite_timing_choices=493,passed_software_expected_refusals=493,
        physically_covered_stop_prefixes=0,physically_covered_timing_branches=0,
        symbolic_argument='If policy is None, the first valid current post-freeze feedback is unconditionally FAULT, before any velocity/dwell comparison. If no feedback arrives, ALL_SETTLED likewise cannot be emitted. All 493 lawful accepted-reference histories satisfy this case split.',
        wall_counterexample='For every proposed finite T, the host process may be descheduled T+1 ns immediately after STOP publication; the clock/state protocol has no bounded scheduling/dispatch guarantee. This example changes no simulation step. A sampled watchdog timeout only applies when the watchdog gets CPU time.',
        unbound_items=['arm_speed','finger_speed','gap_speed','dwell_ns','ack_timeout_ns','feedback_timeout_ns','hold_drift_arm','hold_drift_finger','qualified_hold_end_horizon'],
        real_policy=None,software_test_thresholds_are_physical_thresholds=False,new_physical_trials=0,state_integrations=0,native_forwards=0))
    print('All',len(result),'disjoint software timing choices tested; 0/247 attained ALL_SETTLED with actual unbound policy')
if __name__=='__main__':
    main()
