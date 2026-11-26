"""06E P7 cases 16–25; real software owner, no physical process or reference transport."""
from pathlib import Path
from uuid import uuid4
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'controller_integration'),str(ROOT/'prefix_final_audit')]
from source06e import *
from bench_contract import compare_identity,ClosedTrial
from boundary_criteria import Bounds
def main(archive):
    for n in ('source/stop_owner.py','source/stop_owner_adapter.py'):source(P,n)
    source(D,'supervisor_integration/validated_feedback.py')
    sys.path[:0]=[str(P/'source'),str(D/'supervisor_integration')]
    from stop_owner import EightAxisOwner,Policy,Clock,AXES
    from stop_owner_adapter import ReferenceSchedule
    from validated_feedback import DomainEvidence
    b=read(source(C,'geometry_binding/binding.json'));cfg=read(source(D,'settling_criteria/policy.json'))
    q=read(source(C,'equilibrium/bound_candidate.json'))['q8'];zero=[0.]*8
    sched=ReferenceSchedule.from_frozen_path(ROOT/'bench_single_axis/bench_path.npz',b['path_hash'])
    policy=Policy(max(cfg['arm_speed_rad_s']),max(cfg['finger_speed_m_s']),cfg['relative_slider_speed_m_s'],cfg['dwell_ns'],
        cfg['ack_timeout_ns'],cfg['feedback_timeout_ns'],max(cfg['maximum_drift_by_axis'][:6]),max(cfg['maximum_drift_by_axis'][6:]),'sealed '+digest(D/'settling_criteria/policy.json'))
    dt=cfg['dt_ns'];clock=lambda n,t=0:Clock(n,n*dt,n*dt+t)
    def fresh():
        actual={k:b[k] for k in ['model_hash','scene_hash','path_hash','source_state_hash']};actual['trial_id']='06E-fault-'+uuid4().hex
        o=EightAxisOwner(actual,sched,clock(0),policy=policy,authorization=dict(scope='software_dry_run',trial_id=actual['trial_id'],path_hash=actual['path_hash']))
        o.observe(clock(0,1),actual,q=q,dq=zero,reference_echo=sched.at(0))
        old=o.lease();o.request_stop('stop','all',clock(0,2),actual)
        times=iter([3,4]);o.accept_stop('stop',clock(0,2),actual,wall_reader=lambda:next(times))
        return o,actual,old
    cases=[]
    def verify(kind,case,actual,wanted):
        if actual!=wanted:raise AssertionError((kind,case,actual,wanted))
        cases.append(dict(category=kind,case=case,observed=actual,expected=wanted,result='PASS'))
    o,ids,old=fresh()
    for k in range(1,102):
        ev=o.observe(clock(k),ids,q=q,dq=zero,reference_echo=sched.at(0))
    assert ev['state']=='HOLDING'
    shifted=list(q);shifted[6]+=.000055
    verify(16,'left slider HOLD drift',o.observe(clock(102),ids,q=shifted,dq=zero,reference_echo=sched.at(0))['reason'],'post_settle_motion_or_drift')
    for cat,keep,lab in [(17,slice(0,6),'dual finger'),(18,slice(6,8),'six arm')]:
        o,ids,_=fresh()
        verify(cat,lab+' feedback channels missing',o.observe(clock(1),ids,q=q[keep],dq=zero[keep],axes=AXES[keep],reference_echo=sched.at(0))['reason'],'feedback_invalid_or_axis_mismatch')
    o,ids,_=fresh();o.observe(clock(1),ids,q=q,dq=zero,reference_echo=sched.at(0))
    verify(19,'clock rolling back',o.poll(clock(0,8),ids)['reason'],'clock_discontinuity')
    fcl=read(source(C,'geometry_binding/fcl_readback.json'));domain=read(source(C,'geometry_binding/local_safe_domain.json'))
    pairs=rows(source(C,'geometry_binding/native_pairs.csv'))
    try:DomainEvidence(b,domain,pairs[:-1],fcl,b['continuous_certificate_hash']);result='ACCEPT'
    except ValueError:result='BLOCKED'
    verify(20,'missing one original FCL pair query',result,'BLOCKED')
    evidence=dict(terminal_set_hash='e'*64,controller_hash=b['controller_hash'],bench_path_hash=b['path_hash'])
    for cat,key in [(21,'terminal_set_hash'),(22,'controller_hash'),(23,'bench_path_hash')]:
        bad=dict(evidence);bad[key]='0'*64
        verify(cat,key+' drift',compare_identity(evidence,bad)['changed'],[key])
    o,ids,_=fresh()
    for k in range(1,101):e=o.observe(clock(k),ids,q=q,dq=zero,reference_echo=sched.at(0))
    assert e['state']=='ALL_SETTLED'
    # Original event ends dwell; the public 06E finite-qualification event follows another 100 intervals and current feedback.
    from stage_contract import hold_finished
    verify(24,'early original-owner ALL_SETTLED',hold_finished(100,101,100,True,True,True),False)
    verify(25,'request recovery before HOLD ends',ClosedTrial().request_resume(False),'BLOCKED_NEW_INDEPENDENT_TRIAL_REQUIRED')
    verify(25,'self-declared new authorization',ClosedTrial().request_resume(False,'ALLOW'),'BLOCKED_NEW_INDEPENDENT_TRIAL_REQUIRED')
    verify(24,'stale completion callback',hold_finished(201,101,100,False,True,True),False)
    verify(24,'qualified final feedback at window end',hold_finished(201,101,100,True,True,True),True)
    if archive:
        csvtable('tests/policy_faults.csv',cases)
        stamp('tests/policy_receipt.json',dict(categories=sorted({c['category'] for c in cases}),passes=len(cases),
          original_owner_sha=digest(source(P,'source/stop_owner.py')),case_inputs='inert synthetic owner + sealed geometry receipts',
          actuator_writes=0,native_steps=0))
    print('PASS',len(cases),'policy faults for numbered categories 16–25')
if __name__=='__main__':main('--archive' in sys.argv)
