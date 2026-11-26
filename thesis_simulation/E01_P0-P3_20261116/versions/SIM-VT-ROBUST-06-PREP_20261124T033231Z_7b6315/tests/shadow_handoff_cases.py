"""Test a prepared ticket specifically across STOP, without any plant or control transport."""
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'source'))
from stop_owner import Clock,EightAxisOwner
from stop_owner_adapter import ReferenceSchedule
from shadow_handoff import ShadowHandoff
def hashdata(data):return hashlib.sha256(data).hexdigest()
def time(k,w=0):return Clock(k,2000000*k,100000000+k*2000000+w)
def run(n):
    sc=ReferenceSchedule([[0.]*8,[.001]*6+[-.001,.001]])
    ids=dict(model_hash=hashdata((ROOT/'models/stop_bench/model.xml').read_bytes()),scene_hash=hashdata((ROOT/'models/stop_bench/scene_contract.json').read_bytes()),path_hash=sc.path_hash,source_state_hash=hashdata(b'synthetic zero vectors'),trial_id='shadow-'+n)
    o=EightAxisOwner(ids,sc,time(0),policy=None,authorization=dict(scope='software_dry_run',trial_id=ids['trial_id'],path_hash=sc.path_hash))
    p=ShadowHandoff(o);t=p.prepare(time(1),ids)
    assert t is not None
    if n=='stop_between_prepare_and_commit':
        o.request_stop('stop','all',time(1,5),ids)
        iterator=iter([time(1,8).wall_ns,time(1,10).wall_ns])
        o.accept_stop('stop',time(1,6),ids,wall_reader=lambda:next(iterator))
    if n=='foreign_ticket':
        assert p.commit_to_owner_log(object(),time(1,16),ids)['action']=='BLOCKED'
    changed=dict(ids,trial_id='foreign') if n=='wrong_trial' else ids
    r=p.commit_to_owner_log(t,time(2 if n=='wrong_step' else 1,20),changed)
    second=p.commit_to_owner_log(t,time(1,22),ids)
    if n=='stop_between_prepare_and_commit':
        assert r['event']=='stale_reference' and r['reference_index']==0 and r['action']=='STOP'
    elif n in ['wrong_trial','wrong_step']:
        assert r['action']=='BLOCKED' and len(o.events)==1
    else:
        assert r['event']=='advance' and r['reference_index']==1 and list(r['q_reference8'])==list(sc.at(1))
    assert second['action']=='BLOCKED'
    return dict(case=n,result='PASS',receipt=r,last_owner_state=o.events[-1]['state'],replayed_ticket=second,actuator_target_writes=0)
if __name__=='__main__':
    cases=[run(n) for n in ('normal_single_commit','stop_between_prepare_and_commit','foreign_ticket','wrong_trial','wrong_step')]
    if '--archive' in sys.argv:
        with (ROOT/'tests/shadow_handoff_results.json').open('x') as f:json.dump(cases,f,indent=2)
    print('PASS',len(cases))
