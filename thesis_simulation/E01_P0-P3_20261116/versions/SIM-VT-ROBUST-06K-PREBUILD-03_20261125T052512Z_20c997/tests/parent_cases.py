"""Each test uses an isolated test authority/domain. No production private key exists here."""
import argparse,csv,json,os,sys,uuid
from pathlib import Path
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'parent_supervisor'))
from identity import base_environment,canonical,cpu,pid_identity,REQ,sha
from approval import formal,FIXTURE_DOMAIN,fixture_check
from supervisor import FixtureParent,write_new,ns

def issue(env,trial,nonce,edit=None):
    key=Ed25519PrivateKey.generate()
    c={'domain':FIXTURE_DOMAIN,'identity':dict(env),'request_id':REQ,'trial_id':trial,'nonce':nonce,
       'limits':{'fixture_build':1,'fixture_edge':1,'production':0}}
    if edit:edit(c)
    pub=key.public_key().public_bytes(serialization.Encoding.Raw,serialization.PublicFormat.Raw)
    return {'claim':c,'signature':key.sign(canonical(c)).hex()},pub

def exercise(case,d):
    d.mkdir(parents=True);trial=str(uuid.uuid4());nonce=uuid.uuid4().hex
    env=base_environment()
    def alter(claim):
        if case==3:claim['request_id']='unrelated-request'
        if case==7:claim['identity']['cpu']=sha(b'different CPU')
        if case==8:claim['identity']['float']=dict(claim['identity']['float'],ftz=1)
    envlp,pub=issue(env,trial,nonce,alter)
    proof={'case':case,'fixture_authority_domain':FIXTURE_DOMAIN,'trial':trial,'real_grants':0}
    if case==1:
        proof['raw']=formal(); reason=proof['raw']['review_status']
    elif case==2:
        f=d/'fixture_signature.json';write_new(f,envlp)
        proof['raw']=formal(f);reason=proof['raw']['review_status']
    elif case in (4,5,6):
        k={4:'xml',5:'recipe',6:'sdk'}[case];f=d/'replaced.bytes';f.write_bytes(b'changed identity '+k.encode())
        try:base_environment({k:f});reason='ALLOWED'
        except ValueError as ex:reason=str(ex)
        proof.update(role=k,replaced_sha256=sha(f.read_bytes()))
    elif case in (3,7,8):
        try:fixture_check(envlp,pub,env,trial,nonce);reason='ALLOWED'
        except ValueError as ex:reason=str(ex)
        proof.update(test_public_key=pub.hex(),signed_claim=envlp)
    else:
        def injector(stage,obj,ev):
            if case==9 and stage=='READY':obj.owner=dict(obj.owner,start_ticks=obj.owner['start_ticks']+1)
            if case==10 and stage=='READY':ev['start_ticks']=int(ev['start_ticks'])+1
            if case==24 and stage=='BEFORE_ACK':raise ValueError('PARENT_ACK_NOT_DELIVERED')
            if case==25 and stage=='AFTER_ACK':obj.tx.record('PARENT_ACK',{'challenge':obj.challenge})
            if case==26 and stage=='BEFORE_GRANT':obj.deadline=ns()-1
            if case==27 and stage=='FINAL_CHECK':obj.deadline=ns()-1
            if case==40 and stage=='EXIT_RECEIPT':ev.pop('child_exit',None)
        o=FixtureParent(d,envlp,pub,trial,nonce,json.loads((ROOT/'counter_integration/profile.json').read_bytes()),inject=injector)
        if case in (41,42,43):
            forward=o.callback
            def alter_reply(kind,event):
                from copy import deepcopy
                answer=deepcopy(forward(kind,event))
                if case==41 and kind=='READY':
                    h=answer['fixture_child_proof']['event']['observer_signature']
                    answer['fixture_child_proof']['event']['observer_signature']=('a' if h[0]!='a' else 'b')+h[1:]
                if case==42 and kind=='FINAL_CHECK':
                    answer['fixture_child_proof']={'event':o.ack}
                if case==43 and kind=='READY':
                    del answer['fixture_child_proof']
                return answer
            o.callback=alter_reply
        rr=o.run();reason=rr['reason'] or rr['status']
        proof['raw_result']=(d/'parent_result.json').relative_to(ROOT).as_posix()
        proof['outcome']=rr['status']
    proof['observation']=reason
    write_new(d/'case.json',proof)
    return reason
NAMES={0:'native no-model integrated normal',1:'missing independent approval',2:'software signature as formal approval',
 3:'wrong application',4:'changed XML bytes',5:'changed recipe bytes',6:'changed SDK bytes',7:'different CPU identity',8:'nonmatching floating environment',
 9:'wrong parent start identity',10:'wrong child start identity',24:'ACK withheld',25:'duplicate ACK',
 26:'expired GRANT',27:'final software deadline exceeded',40:'incomplete exit receipt',41:'wrong observer signature at the child',42:'stale ACK used for final grant',43:'missing first signed child proof'}
EXPECT={0:'COMPLETED_SOFTWARE_FIXTURE',1:'NOT_FOUND',2:'REJECTED',3:'REQUEST_ID',4:'XML_IDENTITY',5:'RECIPE_IDENTITY',
 6:'SDK_IDENTITY',7:'CPU_IDENTITY',8:'FLOAT_ENVIRONMENT',9:'PARENT_IDENTITY',10:'CHILD_IDENTITY',24:'PARENT_ACK_NOT_DELIVERED',
 25:'WITNESS_ORDER',26:'GRANT_EXPIRED',27:'FINAL_CHECK_TIMEOUT',40:'EXIT_RECEIPT_INCOMPLETE',41:'CHILD_WITNESS_SIGNATURE',42:'SIGNED_EVENT_DOMAIN',43:'CHILD_FINAL_PROOF_MISSING'}
def main():
    p=argparse.ArgumentParser();p.add_argument('directory',type=Path);p.add_argument('ids',nargs='+',type=int)
    args=p.parse_args();out=args.directory.resolve();out.mkdir(parents=True,exist_ok=False)
    rows=[]
    for i in args.ids:
        obs=exercise(i,out/str(i));exp=EXPECT[i]
        passed=obs==exp or (i==25 and ('ORDER' in obs or 'TRANSITION' in obs))
        rows.append(dict(id=i,name=NAMES[i],expected=exp,observed=obs,**{'pass':passed},raw=(out/str(i)/'case.json').relative_to(ROOT).as_posix()))
        print(i,obs,passed,flush=True)
    write_new(out/'results.json',{'cases':rows,'model_calls':0})
    return int(not all(r['pass'] for r in rows))
if __name__=='__main__':raise SystemExit(main())
