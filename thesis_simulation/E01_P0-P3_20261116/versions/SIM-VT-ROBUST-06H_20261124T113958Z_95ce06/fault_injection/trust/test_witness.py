"""Cross-process TEST-domain qualification; creates no native execution tickets."""
import copy,hashlib,json,os,secrets,socket,struct,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from trust_anchor.codec import *
from independent_observer.client import WitnessClient,send_worker_event,TEST_PIN,RELEASE_PIN,native_public
from independent_observer.verify import readback,events_check,packet_metrics
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from trust_anchor.authority import connect
def makepacket(f):
    pre=f['initial_hex'];post=list(struct.unpack('<108d',bytes.fromhex(pre)))
    post[0]=.002;post[1:9]=f['q1'];post[9:17]=f['v1'];post[17:25]=f['warm1']
    r=[dict(x,collision=False) for x in f['pairs']]
    return dict(pre_hex=pre,post_hex=struct.pack('<108d',*post).hex(),pre_fcl=r,post_fcl=copy.deepcopy(r),identities=f['identities'],reference=f['reference'],stop_latched=True,queue_depth=0,calls_entered=1,calls_returned=1)
def run_case(base,name,f,mode='ok'):
    dest=base/name;trial=name+'_'+base.name;nonce=secrets.token_hex(16);ticket=sha(nonce.encode());edge=trial
    w=WitnessClient(dest,ROOT/'inputs/freeze.json',dest/'writer',trial,ticket,nonce=nonce,edge_id=edge)
    p=makepacket(f); pre=dict(pre_state_sha256=sha(bytes.fromhex(p['pre_hex'])),pre_fcl_sha256=sha(canonical(p['pre_fcl'])))
    pr,cr=socket.socketpair();pid=os.fork()
    if pid==0:
        try:
            pr.close();w.s.close();fd=w.worker_fd
            send_worker_event(fd,'PREPARED',dict(pre,prepared_ns=time.monotonic_ns()));cr.sendall(b'P');assert cr.recv(1)==b'A'
            if mode=='crash_after_ack':os._exit(19)
            stamp=time.monotonic_ns();e=dict(step_enter_ns=stamp,final_gate_ns=stamp,ticket_verified_ns=stamp)
            send_worker_event(fd,'NATIVE_STEP_ENTERED',e)
            if mode=='no_return':os._exit(31)
            if mode=='duplicate':send_worker_event(fd,'NATIVE_STEP_ENTERED',e)
            send_worker_event(fd,'STEP_RETURNED',dict(step_return_ns=time.monotonic_ns()))
            send_worker_event(fd,'STOP_LATCHED',dict(stop_latched_ns=time.monotonic_ns()))
            send_worker_event(fd,'POST_AUDITED',dict(packet_sha256=sha(canonical(p))))
            os._exit(11 if mode=='exit_nonzero' else 0)
        except BaseException:os._exit(23)
    cr.close();pr.settimeout(15);failed=''
    try:
        w.bind_child(pid);assert pr.recv(1)==b'P'
        w.record('PARENT_ACKED',dict(pre,parent_ack_ns=time.monotonic_ns()));pr.sendall(b'A')
        _,status=os.waitpid(pid,0);exitcode=os.WEXITSTATUS(status)
        if mode=='packet_replaced':p['queue_depth']=1
        w.finish(exitcode,p)
    except Exception as e:failed=repr(e)
    finally:w.close();pr.close()
    try:os.waitpid(pid,0)
    except ChildProcessError:pass
    obs=dest/'witness'
    for _ in range(40):
        if (obs/'attestation.json').is_file() or (obs/'failure.json').is_file():break
        time.sleep(.025)
    passed=(obs/'attestation.json').is_file() and not failed if mode=='ok' else bool(failed) and (obs/'failure.json').is_file()
    return dict(name=name,passed=passed,error=failed,evidence=str(obs.relative_to(ROOT)),trial_id=trial,nonce=nonce,ticket_sha256=ticket,edge_id=edge)
def main():
    base=ROOT/'fault_injection/trust'/('sw_'+secrets.token_hex(5));base.mkdir()
    f=read_json((ROOT/'inputs/freeze.json').read_bytes());pk=(ROOT/'trust_anchor/test_witness.pub').read_bytes()
    cases=[]
    def neg(name,fn):
        try:fn();cases.append(dict(name=name,passed=False,observed='unexpected acceptance'))
        except Exception as e:cases.append(dict(name=name,passed=True,observed=type(e).__name__+': '+str(e)))
    for name in ('ok','crash_after_ack','no_return','duplicate','exit_nonzero','packet_replaced'):
        row=run_case(base,name,f,name);cases.append(row)
        if name=='ok':normal=row
    d=ROOT/normal['evidence'];result=readback(d,ROOT/'inputs/freeze.json',pk,TEST_PIN);cases.append(dict(name='independent_signature_and_full_readback',passed=result['native_calls']==0 and result['events']==7))
    env=read_json((d/'attestation.json').read_bytes());claim=env['claim']
    neg('wrong_domain',lambda:verify(env,pk,TEST_PIN,PROD_RESERVE))
    neg('wrong_public_key',lambda:verify(env,(ROOT/'trust_anchor/release_candidate.pub').read_bytes(),TEST_PIN,TEST))
    neg('wrong_signature',lambda:verify(dict(env,signature_hex='00'*64),pk,TEST_PIN,TEST))
    neg('tampered_claim',lambda:verify(dict(env,claim=dict(claim,native_calls=1)),pk,TEST_PIN,TEST))
    p=read_json((d/'packet.json').read_bytes())
    for name,updates in [('missing_pair',{'pre_fcl':p['pre_fcl'][:-1]}),('wrong_pair',{'post_fcl':[p['post_fcl'][0]]*85}),('false_stop',{'stop_latched':False}),('nonempty_queue',{'queue_depth':1}),('second_enter',{'calls_entered':2}),('bad_post_time',{'post_hex':p['pre_hex']}),('wrong_state_length',{'pre_hex':p['pre_hex'][:-16]})]:
        neg(name,lambda:packet_metrics(dict(p,**updates),f))
    for k in ('nonce','trial_id','ticket_sha256','edge_id'):
        args=dict(nonce=secrets.token_hex(16),trial_id=secrets.token_hex(8),ticket_sha256=sha(os.urandom(16)),edge_id=secrets.token_hex(16));args[k]=normal[k]
        neg('independent_permanent_'+k,lambda:WitnessClient(base/('replay_'+k),ROOT/'inputs/freeze.json',base/('rollback_'+k),**args))
    writer=d.parent/'writer'
    marker=writer/'WITNESS_ENROLLED'
    marker.rename(writer/'MOVED_MARKER')
    try:neg('local_ledger_snapshot_lost_marker',lambda:WitnessClient(base/'snapshot_removed',ROOT/'inputs/freeze.json',writer,secrets.token_hex(8),sha(os.urandom(32))))
    finally:(writer/'MOVED_MARKER').rename(marker)
    # A fresh observer process still reads the durable independent namespace.
    neg('production_witness_not_provisioned',native_public)
    def forbidden_production_request():
        with connect('witness') as s:
            send(s,{'action':'start','mode':'NATIVE'});x=recv(s);must(x.get('ok'),x.get('reason'))
    neg('local_witness_refuses_production',forbidden_production_request)
    out=dict(scope='software substitute exclusively',native_calls=0,physical_steps=0,full_vm_rollback='NOT_OBSERVED; off-VM witness required',normal=normal['evidence'],total=len(cases),passed=sum(x['passed'] for x in cases),cases=cases)
    save(base/'results.json',out)
    print(json.dumps({'path':str(base),'total':out['total'],'passed':out['passed'],'failed':[x for x in cases if not x['passed']]}))
    if out['passed']!=out['total']:sys.exit(1)
if __name__=='__main__':main()
