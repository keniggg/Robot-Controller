"""Deterministic failures for 06D diagnostic reference ownership and terminal evidence."""
import sys,time,uuid
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'settling_criteria'),str(ROOT/'supervisor_integration'),str(ROOT/'prefix_coverage')]
from common import *
from finite_hold import DiagnosticHold,terminal_window
from terminal_gate import SourceBoundTerminal
p=read(ROOT/'settling_criteria/policy.json')
domain=read(sealed(C,'geometry_binding/local_safe_domain.json'))
limits=list(zip(domain['lower'],domain['upper']))
q=np.asarray(domain['center']); x=np.concatenate([q,np.zeros(16)])
ids={'model_hash':'a'*64,'terminal_certificate_hash':'c'*64,'terminal_membership_hash':'b'*64,'continuous_certificate_hash':'f'*64}
e={'stop_latched':True,'state':'HOLDING'}
def passive():
    return DiagnosticHold(p,ids,0,q,limits)
def step(g,k,xx=x,**kw):
    return g.sample(k,xx,e,kw.get('identity',ids),frame_step=kw.get('frame_step',k),current_step=kw.get('current_step',k),fcl_valid=kw.get('fcl_valid',True))
def go(n):
    g=passive()
    for k in range(1,n+1):step(g,k)
    return g
def term(inv=False):
    m=np.array([[False,True]])
    return SourceBoundTerminal('c'*64,'b'*64,ids,inv,m)
def f(t,i=1,xx=x,**kw):
    return t.verify_frame(0,i,xx,x,kw.get('identity',ids),kw.get('source',i),i,kw.get('fcl','f'*64))
cases=[]
def check(name,assertion,group):
    if not assertion:raise AssertionError(name)
    cases.append(dict(case=name,requested_category=group,result='PASS',scope='offline targeted fault or boundary'))
def run():
    g=go(99);check('pre-dwell no completion',g.start is None and g.end is None,'dwell')
    check('no publication at dwell completion',step(g,100)=='HOLDING' and g.end is None,'dwell_hold_order')
    for i in range(101,200):step(g,i)
    check('no early hold end',g.end is None,'dwell_hold_order')
    check('exact endpoint of second diagnostic window',step(g,200)=='DIAGNOSTIC_ALL_SETTLED' and g.end==200,'dwell_hold_order')
    g=go(99);bad=x.copy();bad[8]=p['arm_speed_rad_s'][0]+1e-6
    check('individual hinge above limit breaks dwell',step(g,100,bad)=='DWELL' and g.arm_quiet==0,'arm_speed')
    for i in range(101,200):step(g,i)
    check('interrupted dwell begins anew',g.start is None and g.arm_quiet==99,'dwell_interruption')
    g=go(100);bad=x.copy();bad[15]=.00026
    check('single slider exceeds frozen limit',step(g,101,bad)=='BLOCKED','finger_speed')
    for mode,pair in [('common',(.00026,.00026)),('differential',(-.00026,.00026))]:
        g=go(100);bad=x.copy();bad[14:16]=pair
        check('both slider '+mode+' excursions',step(g,101,bad)=='BLOCKED','finger_'+mode)
    # Isolate the modal predicates from per-axis speed in a synthetic test fixture.
    for mode,pair in [('common',(.00021,.00021)),('differential',(-.00021,.00021))]:
        config=dict(p);config[mode+'_speed_m_s']=.00020
        g=DiagnosticHold(config,ids,0,q,limits)
        for i in range(1,101):step(g,i)
        bad=x.copy();bad[14:16]=pair
        check(mode+' predicate independently enforced',step(g,101,bad)=='BLOCKED','finger_'+mode)
    g=go(100);bad=x.copy();bad[0]+=.0021
    check('discontinuous actual position during HOLD',step(g,101,bad)=='BLOCKED','hold_drift')
    cfg=dict(p);cfg['maximum_drift_by_axis']=[.000001]*6+p['maximum_drift_by_axis'][6:]
    g=DiagnosticHold(cfg,ids,0,q,limits)
    for i in range(1,101):step(g,i)
    bad=x.copy();bad[0]+=.000002;bad[8]=.001
    check('span alone catches slow drift',step(g,101,bad)=='BLOCKED' and g.fault=='hold_span_exceeded','hold_drift')
    for label,kwargs in [('stale',{'frame_step':0}),('future',{'frame_step':2}),('decision mismatch',{'current_step':2})]:
        g=passive();check(label+' feedback rejected',step(g,1,**kwargs)=='BLOCKED','timestamp')
    g=passive();wrong=dict(ids,model_hash='0'*64)
    check('model hash mismatch',step(g,1,identity=wrong)=='BLOCKED','model_hash')
    check('no automatic recovery',step(g,1)=='BLOCKED','fault_latch')
    g=passive();check('FCL certificate unavailable',step(g,1,fcl_valid=False)=='BLOCKED','fcl_missing')
    bad=x.copy();bad[6]+=.001
    check('absolute mimic residual enforced',step(passive(),1,bad)=='BLOCKED','linkage')
    t=term()
    check('up to inclusive membership at registered point',f(t)['status']=='IN' and f(t,0)['status']=='OUT','terminal_boundary')
    check('candidate global proof missing stays blocked',not t.finish(True,True,True,True)['complete'],'nonlinear_inclusion')
    t=term(True);check('caller-set true flag cannot sign even a complete test case',not t.finish(True,True,True,True)['complete'],'terminal_transition')
    t=term(True);check('membership window incomplete',not t.finish(True,False,True,True)['complete'],'terminal_transition')
    t=term();changed=x.copy();changed[16]=np.nextafter(0.,1.)
    check('one-ULP warmstart change rejected',f(t,xx=changed)['reason']=='unverified_q_v_or_warmstart','warmstart')
    check('terminal shape hash drift',f(term(),identity=dict(ids,terminal_certificate_hash='d'*64))['reason']=='identity_mismatch','terminal_hash')
    check('unused source index rejected',f(term(),i=2)['reason']=='uncertified_boundary','terminal_boundary')
    check('source clock mismatch',f(term(),source=2)['reason']=='frame_association','timestamp')
    check('FCL proof hash mismatch',f(term(),fcl='e'*64)['reason']=='missing_fcl_coverage','fcl_missing')
    m=np.ones(8,dtype=bool);m[3]=False
    out=terminal_window(m,1,0,3,np.zeros((8,8)),np.ones(8))
    check('lost membership interrupts whole-candidate hold',out[:2]==(4,7),'terminal_transition')
    # Original owner itself must fence an expired ticket, keep both channels frozen on duplicate STOP and reject stale feedback.
    sys.path.insert(0,str(PREP/'source'))
    from stop_owner import EightAxisOwner,Clock,Policy
    from stop_owner_adapter import ReferenceSchedule
    bind=read(sealed(C,'geometry_binding/binding.json'));policy_path=sealed(C,'equilibrium_search/bench_path.npz')
    schedule=ReferenceSchedule.from_frozen_path(policy_path,bind['path_hash'])
    ident={k:bind[k] for k in ('model_hash','scene_hash','path_hash','source_state_hash')}
    ident['trial_id']='synthetic06d-'+uuid.uuid4().hex
    owner=EightAxisOwner(ident,schedule,Clock(0,0,0),policy=Policy(.01,.00025,.0005,200000000,2000000000,5000000000,.002,.00005,'derived 06D software injection'),
        authorization=dict(scope='software_dry_run',trial_id=ident['trial_id'],path_hash=ident['path_hash']))
    tic=owner.lease();owner.request_stop('S','arm',Clock(0,0,1),ident)
    it=iter([2,3]);frozen=owner.accept_stop('S',Clock(0,0,1),ident,wall_reader=lambda:next(it))
    check('duplicate STOP remains latched',owner.request_stop('R','fingers',Clock(0,0,4),ident)['event']=='duplicate_stop','duplicate_stop')
    rejected=owner.advance(tic,Clock(0,0,5),ident,producer='arm')
    check('original owner fences old references',rejected['event']=='stale_reference' and rejected['q_reference8']==frozen['q_reference8'],'stale_ticket')
    dead=owner.poll(Clock(0,0,5000000004),ident)
    check('real owner feedback watchdog faults',dead['reason']=='feedback_watchdog','watchdog')
    print('PASS',len(cases),'software assertions')
    if '--archive' in sys.argv:
        table('tests/policy_cases.csv',cases)
        dump('tests/policy_receipt.json',dict(passed=len(cases),failed=0,categories=sorted({r['requested_category'] for r in cases}),
            original_owner_sha256=sha(sealed(PREP,'source/stop_owner.py')),physical_steps=0,dispatches=0))
if __name__=='__main__':run()
