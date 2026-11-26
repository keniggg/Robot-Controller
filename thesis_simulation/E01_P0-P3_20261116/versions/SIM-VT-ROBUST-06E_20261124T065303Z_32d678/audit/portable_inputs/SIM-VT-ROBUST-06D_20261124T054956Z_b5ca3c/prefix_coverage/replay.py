"""Replay the exact, sealed binary64 state streams with the original reference owner.
Wall values in the replay are test clocks. Each arm/finger velocity is the archived model value.
"""
import sys, csv, json, math, os, time
from pathlib import Path
from multiprocessing import Pool
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'settling_criteria'),str(ROOT/'supervisor_integration')]
from common import *
from finite_hold import DiagnosticHold,terminal_window
from validated_feedback import DomainEvidence,receive
def prepare():
    global policy,binding,ids,schedule,states,nominal,branches,limits,DT,Owner,Clock,Policy,energy,geometry
    binding=read(sealed(C,'geometry_binding/binding.json'))
    policy=read(ROOT/'settling_criteria/policy.json');DT=policy['dt_ns']
    model=read(sealed(C,'geometry_binding/local_safe_domain.json'))
    domain=sealed(C,'geometry_binding/local_safe_domain.json')
    assert sha(domain)==binding['local_domain_hash'] and binding['interval_pairs']==85 and binding['unresolved']==0
    for path,key in [('equilibrium/bound_candidate.json','equilibrium_hash'),('equilibrium_search/bench_path.npz','path_hash'),('geometry_binding/geometry_proof.json','continuous_certificate_hash')]:
        assert sha(sealed(C,path))==binding[key]
    for mod in ('stop_owner.py','stop_owner_adapter.py'):
        assert sha(sealed(PREP,'source/'+mod))==binding['controller_files'][mod]
    sys.path.insert(0,str(PREP/'source'))
    from stop_owner import EightAxisOwner,Clock as ClockType,Policy as PolicyType
    from stop_owner_adapter import ReferenceSchedule
    Owner,Clock,Policy=EightAxisOwner,ClockType,PolicyType
    schedule=ReferenceSchedule.from_frozen_path(sealed(C,'equilibrium_search/bench_path.npz'),binding['path_hash'])
    ids={key:binding[key] for key in ['model_hash','scene_hash','path_hash','equilibrium_hash','local_domain_hash','controller_hash','source_state_hash','continuous_certificate_hash','roster_hash']}
    ids['policy_hash']=sha(ROOT/'settling_criteria/policy.json')
    limits=list(zip(model['lower'],model['upper']))
    geometry=DomainEvidence(binding,model,csvrows(sealed(C,'geometry_binding/native_pairs.csv')),read(sealed(C,'geometry_binding/fcl_readback.json')),sha(sealed(C,'geometry_binding/geometry_proof.json')))
    graph=read(sealed(C,'interval_transition/finite_coverage.json')); inflight=read(sealed(C,'interval_transition/inflight.json'))
    assert sha(sealed(C,'interval_transition/finite_states.npz'))==graph['state_hash']
    assert sha(sealed(C,'interval_transition/inflight_extra.npz'))==inflight['extra_npz_sha256']
    with np.load(C/'interval_transition/finite_states.npz') as d,np.load(C/'interval_transition/inflight_extra.npz') as e:
        nominal=d['normal']; states=np.concatenate([d['frozen'],e['destination'][:,None,:]],axis=1)
        assert np.array_equal(d['frozen'][:,-1],e['source']) and np.array_equal(d['frozen'][:,0],nominal)
    assert states.shape==(247,248,24) and np.isfinite(states).all()
    branches=csvrows(sealed(C,'prefix_coverage/493_branches.csv'))
    energy=csvrows(sealed(C,'soft_constraint_energy/final_defect_by_prefix.csv'))
def one(task):
    ix,offset=task
    row=branches[ix];k=int(row['request_after_row']);pending=int(row['at_most_one_inflight_row']);j=int(row['last_reference_row'])
    assert j==k+pending
    trial='06D-math-'+str(ix)+'-'+str(offset)
    ident={key:ids[key] for key in ('model_hash','scene_hash','path_hash','source_state_hash')}
    ident['trial_id']=trial
    clock=lambda i,l=0:Clock(i,DT*i,i*DT+l)
    p=policy
    original=Policy(max(p['arm_speed_rad_s']),max(p['finger_speed_m_s']),p['relative_slider_speed_m_s'],p['dwell_ns'],
        p['ack_timeout_ns'],p['feedback_timeout_ns'],max(p['maximum_drift_by_axis'][:6]),max(p['maximum_drift_by_axis'][6:]),ids['policy_hash'])
    owner=Owner(ident,schedule,clock(0),policy=original,authorization=dict(scope='software_dry_run',trial_id=trial,path_hash=ids['path_hash']))
    ticket=owner.lease()
    for i in range(j+1):
        if i:assert owner.advance(ticket,clock(i),ident)['state']=='RUNNING'
        fb=owner.observe(clock(i,1),ident,q=nominal[i,:8],dq=nominal[i,8:16],reference_echo=schedule.at(i))
        assert fb['state']=='RUNNING'
    if offset:
        # The last accepted ctrl was reused by an already committed edge; the observation is included before freezing.
        i=j+1; x=states[j,1]
        assert owner.observe(clock(i,1),ident,q=x[:8],dq=x[8:16],reference_echo=schedule.at(j))['state']=='RUNNING'
    f=j+offset
    assert owner.request_stop('stop','all',clock(f,2),ident)['state']=='STOP_REQUESTED'
    times=iter([DT*f+3,DT*f+4])
    frozen=owner.accept_stop('stop',clock(f,2),ident,wall_reader=lambda:next(times))
    assert frozen['reference_index']==j and tuple(frozen['q_reference8'])==schedule.at(j)
    assert owner.advance(ticket,clock(f,5),ident)['event']=='stale_reference'
    gate=DiagnosticHold(policy,ids,f,states[j,offset,:8],limits)
    native_set=native_hold=native_end=None
    for h in range(offset+1,248):
        x=states[j,h]
        cursor=len(owner._events);clock_at=clock(j+h,1);frozen_reference=schedule.at(j)
        e=owner.observe(clock_at,ident,q=x[:8],dq=x[8:16],reference_echo=frozen_reference)
        assert receive(owner,cursor,e,ident,j,frozen_reference,clock_at,x)
        if e['event']=='all_settled':native_set=h
        if e['event']=='hold_start':native_hold=h
        result=gate.sample(j+h,x,e,ids,frame_step=j+h,current_step=j+h,fcl_valid=geometry.covers(ids,x))
        if result=='BLOCKED':break
        if native_end is None and result=='DIAGNOSTIC_ALL_SETTLED':
            ended=owner.end_hold(clock(j+h,2),ident)
            assert ended['event']=='hold_end'
            native_end=h
    delta=lambda val:None if val is None else int(val-j)
    hist=lambda val:None if val is None else int(val)
    start=delta(gate.start);end=delta(gate.end)
    drift=None if start is None or end is None else np.ptp(states[j,start:end+1,:8],axis=0).tolist()
    return dict(branch_index=ix,request_after_row=k,inflight_reference=pending,last_reference_row=j,
       freeze_native_offset=offset,freeze_source_boundary=f,model_horizon_last_boundary=j+247,
       arm_dwell_boundary=delta(gate.arm_dwell),finger_dwell_boundary=delta(gate.finger_dwell),
       native_owner_all_settled_boundary=hist(native_set),native_owner_hold_start_boundary=hist(native_hold),
       hold_start_boundary=start,diagnostic_end_boundary=end,owner_end_hold_boundary=hist(native_end),
       latched_through_last_boundary=owner.lease() is None,stale_ticket_rejected=True,
       wait_order='one pending allocation may commit before STOP publication' if pending else 'request before next allocation commits',
       freeze_source_boundaries='fixed_reference_row plus in-flight native offset',
       conditional_result='PASS' if end is not None and gate.fault is None else 'UNRESOLVED',
       fault=gate.fault,drift_at_diagnostic_completion=drift,
       geometry_certificate_lower_m=binding['continuous_lower_m'],
       finite_defect_upper_J=float(energy[j]['total_with_extra_J']),
       request_accept_worst_wall_s=None,all_sim_times_derived_from='archive mathematical graph, 2 ms/boundary')
def main():
    prepare();start=time.perf_counter()
    tasks=[(k,b) for k in range(493) for b in (0,1)]
    # Copy-on-write read-only arrays. Maximum three workers leaves capacity for independent static proofs.
    workers=min(3,len(os.sched_getaffinity(0)))
    with Pool(workers) as pool: out=pool.map(one,tasks,chunksize=12)
    assert len(out)==len({(r['branch_index'],r['freeze_native_offset']) for r in out})==986
    if '--verify-bound' in sys.argv:
        stream=ROOT/'prefix_coverage/raw_subcases.jsonl'
        observed=[json.loads(s) for s in stream.read_bytes().splitlines()]
        assert out==observed
        dump('prefix_coverage/bound_feedback_replay.json',dict(raw_replay_sha256=sha(stream),subcases_compared=len(out),
            owner_receipt='current emitted feedback event; source step and both clocks, bound trial, all eight q/dq and echo, all three cursors, lock, original lease',
            geometry='identity-bound 85-pair full-domain positive certificate and current q inside domain, 425 original FCL rows; no per-frame FCL query',
            replay_script_sha256=sha(Path(__file__)),validator_sha256=sha(ROOT/'supervisor_integration/validated_feedback.py'),
            all_results_byte_equivalent=True,integrations=0,dispatches=0))
        print('PASS',len(out),'strict geometry + owner feedback row reconciliations, raw artifact retained')
        return
    with (ROOT/'prefix_coverage/raw_subcases.jsonl').open('x') as f:
        for r in out:f.write(json.dumps(r,allow_nan=False,separators=(',',':'))+'\n')
    dump('prefix_coverage/owner_replay.json',dict(subcases=len(out),all_finite_diagnostic=sum(r['conditional_result']=='PASS' for r in out),
        reference_orderings=493,distinct_freeze_rows=247,source_graph=sha(C/'interval_transition/finite_states.npz'),
        correct_source_step_feedback=True, wall_ages_are_injected=True, measured_model_wall_latency_s=None,
        integration_steps=0,dispatches=0,scope='conditional finite simulation-clock evidence',
        workers=workers,computation_wall_s=time.perf_counter()-start,bindings=ids))
    print('Replayed',len(out),'finite cases',sum(r['conditional_result']=='PASS' for r in out),'diagnostic passes')
if __name__=='__main__':main()
