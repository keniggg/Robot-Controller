"""Negative controls on the source-bound read-only interface used by the 986-subcase replay."""
import sys,uuid
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'settling_criteria'),str(ROOT/'supervisor_integration')]
from common import *
import numpy as np
from validated_feedback import DomainEvidence,receive
def run(archive=False):
    sys.path.insert(0,str(PREP/'source'))
    from stop_owner import EightAxisOwner,Clock,Policy
    from stop_owner_adapter import ReferenceSchedule
    bound=read(sealed(C,'geometry_binding/binding.json'))
    domain=read(sealed(C,'geometry_binding/local_safe_domain.json'));fcl=read(sealed(C,'geometry_binding/fcl_readback.json'))
    raw=csvrows(sealed(C,'geometry_binding/native_pairs.csv'))
    proof=read(sealed(C,'geometry_binding/geometry_proof.json'))
    assert fcl['scene_sha256']==bound['scene_hash'] and fcl['roster_sha256']==bound['roster_hash'] and fcl['bindings_sha256']==bound['model_hash']
    assert proof['input_hashes']['pair_interval_separators.csv']==sha(sealed(C,'geometry_binding/pair_interval_separators.csv'))
    assert proof['input_hashes']['local_safe_domain.json']==bound['local_domain_hash']
    assert len(fcl['poses'])==5 and all(x['checked']==85 and x['collisions']==0 for x in fcl['poses'].values())
    good=DomainEvidence(bound,domain,raw,fcl,bound['continuous_certificate_hash'])
    checks=[]
    def check(name,v):
        if not v:raise AssertionError(name)
        checks.append(dict(case=name,result='PASS'))
    try:DomainEvidence(bound,domain,raw[:-1],fcl,bound['continuous_certificate_hash'])
    except ValueError:check('missing one of 425 bound pair query records',True)
    else:raise AssertionError('missing row not rejected')
    with np.load(sealed(C,'interval_transition/finite_states.npz')) as s:x=s['frozen'][0,1]
    check('archived position certified',good.covers(bound,x))
    bad=x.copy();bad[0]=domain['upper'][0]+.001
    check('outside certified geometry refused',not good.covers(bound,bad))
    check('switched FCL roster refused',not good.covers(dict(bound,roster_hash='a'*64),x))
    sch=ReferenceSchedule.from_frozen_path(sealed(C,'equilibrium_search/bench_path.npz'),bound['path_hash'])
    ids={k:bound[k] for k in ('model_hash','scene_hash','path_hash','source_state_hash')};ids['trial_id']='strict-'+uuid.uuid4().hex
    p=read(ROOT/'settling_criteria/policy.json')
    policy=Policy(.01,.00025,.0005,p['dwell_ns'],p['ack_timeout_ns'],p['feedback_timeout_ns'],.002,.00005,'06D targeted software test')
    owner=EightAxisOwner(ids,sch,Clock(0,0,0),policy=policy,authorization=dict(scope='software_dry_run',trial_id=ids['trial_id'],path_hash=ids['path_hash']))
    owner.observe(Clock(0,0,1),ids,q=x[:8],dq=x[8:16],reference_echo=sch.at(0));owner.request_stop('S','all',Clock(0,0,2),ids)
    wall=iter([3,4]);owner.accept_stop('S',Clock(0,0,2),ids,wall_reader=lambda:next(wall))
    n=len(owner._events);clock=Clock(1,2000000,2000100)
    e=owner.observe(clock,ids,q=x[:8],dq=x[8:16],reference_echo=sch.at(0))
    def ok(event=e,identity=ids,row=0,ref=sch.at(0),c=clock,val=x,cursor=n):return receive(owner,cursor,event,identity,row,ref,c,val)
    check('feedback with exact owner source reconciled',ok())
    check('wrong index rejected',not ok(row=1))
    check('changed 8-channel echo rejected',not ok(ref=[0]*8))
    check('switched trial rejected',not ok(identity=dict(ids,trial_id='different')))
    check('stale source step rejected',not ok(c=Clock(2,4000000,2000100)))
    check('old reference event rejected',not ok(event=dict(e,event_index=e['event_index']-1)))
    check('released stop latch refused',not ok(event=dict(e,stop_latched=False)))
    check('actual velocity mismatch rejected',not ok(val=x.copy()+1e-12))
    if archive:dump('tests/bound_feedback_receipt.json',dict(passed=len(checks),cases=checks,source_sha256=sha(ROOT/'supervisor_integration/validated_feedback.py'),native_integrations=0))
    print('PASS',len(checks),'geometry and actual owner feedback checks')
if __name__=='__main__':run('--archive' in sys.argv)
