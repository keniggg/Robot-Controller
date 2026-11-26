"""Only test-domain credentials and byte-vector substitutes. Each row exercises the shipping parent/worker transaction."""
import argparse,json,os,shutil,socket,subprocess,sys,time,uuid
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.serialization import Encoding,PublicFormat
from parent_child_handshake.checks import TEST,frozen
from parent_child_handshake.supervisor import supervisor
from parent_child_handshake.wire import exact_expiry,peer
from persistent_ledger.store import encode,sha,append_once

CASES=[
('normal','COMPLETE'),('prepared_no_ack','NO_ACK_NO_ADVANCE'),('parent_refuses','PARENT_DENIED'),
('parent_ack_delay','COMPLETE'),('parent_ack_timeout','MONOTONIC_DEADLINE'),('slow_after_reserve','MONOTONIC_DEADLINE'),
('expire_after_verify','TICKET_EXPIRED_AT_FINAL'),('exact_expiry','EXACT_BOUND_DENIED'),('expired','TICKET_TIME_WINDOW'),
('state_changed','STATE_CHANGED'),('fcl_changed','FCL_CHANGED'),('queue_added','EXECUTOR_CHANGED'),
('writer_lost','EXECUTOR_CHANGED'),('stop_preempts','EXECUTOR_CHANGED'),('old_ticket','TICKET_DOMAIN'),
('duplicate_nonce','NONCE'),('wrong_key','TICKET_SIGNATURE'),('wrong_signature','TICKET_SIGNATURE'),
('manifest_changed','RELEASE_MANIFEST_CHANGED'),('elf_changed','RELEASE_MEMBER_CHANGED:worker.elf'),
('mujoco_changed','RELEASE_MEMBER_CHANGED:libmujoco'),('libm_changed','RELEASE_MEMBER_CHANGED:libm'),
('cpu_changed','RELEASE_MEMBER_CHANGED:cpu'),('fp_changed','FLOAT_ENV_CHANGED'),
('parent_disconnect','PARENT_DISCONNECTED'),('crash_before_parent_ack','CRASH'),('crash_after_parent_ack','CRASH'),
('crash_before_final','CRASH'),('crash_after_final_check','CRASH'),('crash_after_reserve','CRASH'),
('crash_after_entry','CRASH'),('crash_after_return','CRASH'),('crash_after_stop','CRASH'),
('observer_disconnect','OBSERVER_DISCONNECT'),('observer_signature_failure','WITNESS_SIG'),
('ledger_write_error','BUDGET_WRITE_FAILURE'),('post_audit_disk_failure','POST_AUDIT_DISK_FAULT'),
('ledger_rollback','WITNESS_REPLAY'),('ledger_replace','WITNESS_REPLAY'),('ledger_delete','WITNESS_REPLAY'),
('vm_snapshot_restore','WITNESS_REPLAY'),('second_call','SECOND_BUDGET_DENIED'),('automatic_restart','EDGE_ALREADY_ATTEMPTED'),
('parent_competition','ANOTHER_OWNER'),('child_competition','WRONG_KERNEL_PEER'),
('bad_child_pid','PREPARED_PID'),('bad_fcl_roster','fcl_count'),('bad_reported_nonce','PREPARED_ID'),
('future_prepare','PREPARED_CLOCK'),('changed_pre_state','PREPARED_STATE'),('parent_death_after_ack','KERNEL_PDEATHSIG'),('global_edge_after_reissue','INDEPENDENT_EDGE_BURNED')]
def fixture(base,case):
    base.mkdir(mode=0o700)
    ledger=base/'ledger';ledger.mkdir(mode=0o700)
    files={'worker.elf':b'domain: software image','libmujoco':b'model fixture','libm':b'math fixture','cpu':b'CPU fixture'}
    for n,v in files.items():(base/n).write_bytes(v)
    m=base/'test_release.json'
    m.write_bytes(encode({n:sha(v) for n,v in files.items()}))
    priv=Ed25519PrivateKey.generate();pub=priv.public_key().public_bytes(Encoding.Raw,PublicFormat.Raw)
    ids=frozen()['identities']; now=time.time_ns(); trial='t_'+uuid.uuid4().hex
    claims=dict(domain=TEST,trial_id=trial,nonce=uuid.uuid4().hex,identities=ids,bundle_hash=sha(m.read_bytes()),step_count=1,step_size=.002,
                reference_index=0,issued_at_ns=now-100000000,expires_at_ns=now+60000000000)
    if case=='expired':claims['expires_at_ns']=now-1
    if case=='expire_after_verify':claims['expires_at_ns']=now+900000000
    if case=='old_ticket':claims['domain']='SIM-VT-ROBUST-06G/TEST_ONLY/v1'
    ticket=dict(claims=claims,signature_hex=priv.sign(encode(claims)).hex())
    if case=='wrong_signature':ticket['signature_hex']='00'*64
    if case=='wrong_key':pub=bytes(32)
    if case=='manifest_changed':m.write_bytes(m.read_bytes()+b' ')
    for c,filename in [('elf_changed','worker.elf'),('mujoco_changed','libmujoco'),('libm_changed','libm'),('cpu_changed','cpu')]:
        if case==c:(base/filename).write_bytes(b'changed software fixture')
    return dict(mode='SOFTWARE_SUBSTITUTE',trial_id=trial,issuer_public_hex=pub.hex(),bundle_hash=claims['bundle_hash'],fault=case,
                ticket=ticket,fixture_manifest=str(m),attempt_dir=str(base),ledger_dir=str(ledger),edge_id='h06_'+uuid.uuid4().hex)
def classify(result):
    if result['status']=='COMPLETED_SOFTWARE_SUBSTITUTE' and result.get('witness_result',{}).get('verdict')=='SOFTWARE_SUBSTITUTE_WITNESSED':
        return 'COMPLETE'
    return str(result)
def read(path):return json.loads(path.read_bytes())
def test_case(out,case,expected):
    base=out/case
    ctx=fixture(base,case)
    led=Path(ctx['ledger_dir'])
    if case=='exact_expiry':
        try: exact_expiry(1234,1234)
        except ValueError as err:return dict(observed='EXACT_BOUND_DENIED',native=False,detail=str(err))
        return dict(observed='INCORRECT_EQUALITY')
    if case=='child_competition':
        name='\0h06_kernel_'+uuid.uuid4().hex
        listener=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);listener.bind(name);listener.listen(1);listener.settimeout(1)
        release_r,release_w=os.pipe()
        expected=os.fork()
        if not expected:
            listener.close();os.close(release_w);os.read(release_r,1)
            ss=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);ss.connect(name);os._exit(0)
        os.close(release_r)
        challenger=os.fork()
        if not challenger:
            listener.close();os.close(release_w)
            ss=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);ss.connect(name);os._exit(0)
        conn,_=listener.accept()
        try:peer(conn,expected)
        except ValueError as error:msg=str(error)
        else:msg='UNBOUND_PEER_ACCEPTED'
        conn.close();os.write(release_w,b'x');os.close(release_w)
        authorized,_=listener.accept();peer(authorized,expected);authorized.close()
        listener.close();os.waitpid(challenger,0);os.waitpid(expected,0)
        return dict(observed=msg,actual_impostor_pid=challenger,expected_worker_pid=expected,grants_issued=0)
    if case=='parent_competition':
        from crash_protection.ledger import Ledger
        with Ledger(led,'parent1','SOFTWARE_SUBSTITUTE'):
            pid=os.fork()
            if pid==0:
                r=supervisor(ctx);append_once(base/'challenger.json',r);os._exit(0)
            os.waitpid(pid,0)
        r=read(base/'challenger.json')
        return dict(observed=classify(r),challenger=r)
    if case=='parent_death_after_ack':
        pid=os.fork()
        if pid==0:
            supervisor(ctx);os._exit(2)
        _,st=os.waitpid(pid,0)
        row=led/'by_trial'/ctx['trial_id']
        worker=read(row/'PARENT_ACKED.json')['child_pid'] if (row/'PARENT_ACKED.json').exists() else 0
        end=time.monotonic()+1;exited=False
        while worker and time.monotonic()<end:
            try: text=(Path('/proc')/str(worker)/'stat').read_text()
            except FileNotFoundError:exited=True;break
            if text.rsplit(')',1)[1].split()[0]=='Z':exited=True;break
            time.sleep(.01)
        return dict(observed='KERNEL_PDEATHSIG' if os.WEXITSTATUS(st)==77 and exited and not (row/'CONSUMED.json').exists() else 'PROCESS_NOT_CLOSED',
                    parent_pid=pid,worker_pid=worker,worker_gone=exited)
    if case=='global_edge_after_reissue':
        ctx['fault']=None
        baseline=supervisor(ctx)
        replacement=fixture(base/'new_trial_new_nonce','normal')
        replacement['edge_id']=ctx['edge_id']
        replay=supervisor(replacement)
        observed=replay.get('reason','')
        ok=classify(baseline)=='COMPLETE' and not replay['peer_verified'] and 'edge_id' in observed and 'reservation' in observed
        return dict(observed='INDEPENDENT_EDGE_BURNED' if ok else 'UNEXPECTED:'+observed,replay=replay)
    if case=='duplicate_nonce':
        (led/'by_nonce').mkdir()
        append_once(led/'by_nonce'/ctx['ticket']['claims']['nonce'],{'previous_test_edge':True})
    if case in ('ledger_rollback','ledger_replace','ledger_delete','vm_snapshot_restore','automatic_restart'):
        ctx['fault']=None
        baseline=supervisor(ctx)
        if classify(baseline)!='COMPLETE':return dict(observed='BASELINE_FAILED',baseline=baseline)
        if case!='automatic_restart':
            replay_outputs=base/'new_observer_outputs';replay_outputs.mkdir()
            ctx['attempt_dir']=str(replay_outputs)
            # Preserve original files. Expose a fresh replacement (or an explicitly empty pre-attempt snapshot)
            # to the new process at the same path, while the independent service retains its reserved edge.
            led.rename(base/'closed_local_ledger')
            if case!='ledger_delete':led.mkdir(mode=0o700)
            if case=='ledger_delete':
                missing=supervisor(ctx)
                led.mkdir(mode=0o700)
            if case=='vm_snapshot_restore':
                append_once(base/'scope.json',{'restored':'all runner/attempt ledger state before first claim',
                      'hardware_VM_snapshot_executed':False,'independent_witness_preserved':True})
        replay=supervisor(ctx)
        if case=='automatic_restart':return dict(observed=classify(replay),retry=replay)
        ok=not replay.get('peer_verified') and replay['status']=='PERMANENTLY_CLOSED' and replay.get('reason')=='writer ledger deleted, reverted or replaced'
        return dict(observed='WITNESS_REPLAY' if ok else 'UNEXPECTED_BLOCK',first=baseline['status'],retry=replay,
                    scope='runner-only snapshot simulation; no hypervisor snapshot')
    r=supervisor(ctx)
    msg=classify(r);row=led/'by_trial'/ctx['trial_id']
    if case.startswith('crash_') and r.get('child_exitcode')==72 and r['status']=='PERMANENTLY_CLOSED':
        again=supervisor(ctx)
        if 'EDGE_ALREADY_ATTEMPTED' in str(again):msg='CRASH';r['repeat_rejection']=again['reason']
    if case=='duplicate_nonce' and (r.get('child_failure',{}).get('reason','').startswith('ALREADY_CONSUMED:by_nonce')):msg='NONCE'
    if case=='second_call' and r['status']=='PERMANENTLY_CLOSED' and r.get('child_failure',{}).get('reason','')=='SECOND_STEP_FORBIDDEN':
        msg='SECOND_BUDGET_DENIED'
    if case=='observer_signature_failure' and r.get('child_exitcode')==0 and r['status']=='PERMANENTLY_CLOSED' and r.get('witness_signature_rejected'):
        msg='WITNESS_SIG'
    return dict(observed=msg,result=r)
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('run_name');parser.add_argument('--cases',nargs='*');a=parser.parse_args()
    out=Path(__file__).resolve().parent/a.run_name;out.mkdir(mode=0o700)
    summary=[]
    use=[(c,e) for c,e in CASES if not a.cases or c in a.cases]
    for case,expected in use:
        try: detail=test_case(out,case,expected)
        except Exception as e:detail={'observed':'HARNESS_EXCEPTION:'+repr(e)}
        passed=expected in detail['observed']
        entry={'case':case,'expected':expected,'passed':passed,**detail}
        append_once(out/(case+'.json'),entry)
        summary.append({'case':case,'passed':passed,'expected':expected,'observed':detail['observed'][:280]})
        print(case,passed,detail['observed'][:125],flush=True)
    append_once(out/'summary.json',{'passed':sum(x['passed'] for x in summary),'total':len(use),'rows':summary,
        'actual_mj_step_calls':0,'software_only':True})
    return int(not all(x['passed'] for x in summary))
if __name__=='__main__':sys.exit(main())
