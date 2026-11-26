"""One worker, one IPC connection, no event loop and no retries. Software-only faults cannot select the native backend."""
import json
import os
import socket
import sys
import time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from persistent_ledger.store import append_once, encode, need, sha
from parent_child_handshake.checks import check_ticket, check_prepared, fcl_hash, frozen, post_packet
from parent_child_handshake.wire import now, arm_parent, before, read, send, recv_json, peer, grant_request, grant, exact_expiry
from independent_observer.client import send_worker_event


def run(ctx, sock, observer):
    mode=ctx['mode']
    if mode=='SOFTWARE_SUBSTITUTE':
        from parent_child_handshake.software_plant import SoftwarePlant
        plant=SoftwarePlant(frozen(),ctx['fault'])
    else:
        from release_candidate.driver_native import NativePlant
        need(mode=='NATIVE' and ctx.get('fault') is None,'PRODUCTION_FAULT_INJECTION_DENIED')
        plant=NativePlant(ctx)
    row=Path(ctx['row'])
    fault=ctx.get('fault')
    ticket=ctx['ticket']
    f=frozen()
    ticket_hash=check_ticket(ctx,ticket)
    before_state=bytes.fromhex(f['initial_hex'])
    plant.restore(before_state)
    ids=plant.identity()
    pre=plant.snapshot()
    need(pre==before_state and list(plant.ctrl())==f['reference'],'PRIVATE_STATE_RESTORE')
    rows=plant.fcl()['pairs']
    need(pre==plant.snapshot(),'FCL_CHANGED_MASTER')
    prepared=now()
    p=dict(type='PREPARED',protocol='06H-v1',trial_id=ctx['trial_id'],nonce=ticket['claims']['nonce'],
           ticket_sha256=ticket_hash,child_pid=os.getpid(),parent_pid=ctx['parent_pid'],state_sha256=sha(pre),
           fcl_sha256=fcl_hash(rows),fcl_rows=rows,identities=ids,executor=plant.status(),prepared_ns=prepared,
           deadline_mono_ns=prepared+350000000,expires_at_ns=ticket['claims']['expires_at_ns'],
           reference=list(plant.ctrl()),environment=plant.environment(),budget=1)
    if mode=='NATIVE':
        plant.bind_prepared(encode(p))
    def event(label,payload):
        send_worker_event(observer,label,payload)
    def crash(where):
        if fault==where: os._exit(72)
    def mark(label,payload):
        append_once(row/(label+'.json'),payload)
    mark('PREPARED',p)
    event('PREPARED',dict(prepared_ns=prepared,pre_state_sha256=sha(pre),pre_fcl_sha256=sha(encode(rows))))
    crash('crash_before_parent_ack')
    if fault=='bad_child_pid': p['child_pid']+=1
    if fault=='bad_fcl_roster': p['fcl_rows']=p['fcl_rows'][:-1]
    if fault=='bad_reported_nonce': p['nonce']='f'*32
    if fault=='future_prepare': p['prepared_ns']+=350000000
    if fault=='changed_pre_state': p['state_sha256']='0'*64
    send(sock,encode(p))
    ack=recv_json(sock,p['deadline_mono_ns'])
    need(ack['type']=='ACK' and ack['prepared_sha256']==sha(encode(p)) and ack['ticket_sha256']==ticket_hash and
         ack['parent_pid']==ctx['parent_pid'] and ack['child_pid']==os.getpid() and
         prepared<=ack['parent_ack_ns']<=now()<p['deadline_mono_ns'] and
         ack['deadline_mono_ns']==p['deadline_mono_ns'] and ack['expires_at_ns']==p['expires_at_ns'], 'BAD_PARENT_ACK')
    crash('crash_after_parent_ack')
    crash('crash_before_final')
    before(p['deadline_mono_ns'])
    exact_expiry(p['expires_at_ns'],time.time_ns())
    t_verify=now()
    check_ticket(ctx,ticket)
    mark('TICKET_VALIDATED',dict(ticket_verified_ns=t_verify))
    crash('crash_after_final_check')
    if mode=='SOFTWARE_SUBSTITUTE':
        plant.inject_final()
        need(plant.snapshot()==pre,'STATE_CHANGED')
        need(encode(plant.fcl()['pairs'])==encode(rows),'FCL_CHANGED')
        need(encode(plant.status())==encode(p['executor']),'EXECUTOR_CHANGED')
        need(plant.environment()==p['environment'],'FLOAT_ENV_CHANGED')
        send(sock,grant_request(p))
        answer=read(sock,p['deadline_mono_ns'])
        need(answer==grant(p,ack),'GRANT_INVALID')
        if fault=='ledger_write_error': raise OSError('BUDGET_WRITE_FAILURE')
        from persistent_ledger.budget import consume
        consume(row,ctx,p)
        mark('BUDGET_RESERVED',dict(prepared_sha256=sha(encode(p)),budget_before=1,budget_after=0))
        crash('crash_after_reserve')
        if fault in ('expire_after_verify','slow_after_reserve'):
            deadline=p['expires_at_ns'] if fault=='expire_after_verify' else p['deadline_mono_ns']
            clock=time.time_ns if fault=='expire_after_verify' else now
            time.sleep(max(0,deadline-clock())/1e9+.002)
        peer(sock,ctx['parent_pid'])
        need(os.getppid()==ctx['parent_pid'], 'PARENT_EXITED')
        exact_expiry(p['expires_at_ns'],time.time_ns());before(p['deadline_mono_ns'])
        gate=now()
        # Entry below labels the independent software model exclusively. It has no simulator or dynamics.
        def report_enter(enter):
            event('NATIVE_STEP_ENTERED',dict(ticket_verified_ns=t_verify,final_gate_ns=gate,step_enter_ns=enter))
            crash('crash_after_entry')
        plant.advance_fixture(report_enter,p['expires_at_ns'],p['deadline_mono_ns'])
        returned=now()
        event('STEP_RETURNED',dict(step_return_ns=returned))
        crash('crash_after_return')
        plant.stop()
        event('STOP_LATCHED',dict(stop_latched_ns=now()))
        crash('crash_after_stop')
    else:
        # Native runtime validates the independent signed reservation, then performs its own final handshake.
        from persistent_ledger.budget import consume
        consume(row,ctx,p)
        plant.commit(ctx,p,sock,observer)
    packet=post_packet(plant,f,pre,rows)
    if fault=='post_audit_disk_failure': raise OSError('POST_AUDIT_DISK_FAULT')
    mark('PACKET',packet)
    event('POST_AUDITED',{'packet_sha256':sha(encode(packet))})
    send(sock,encode(dict(type='RESULT',packet_sha256=sha(encode(packet)))))
    if fault=='second_call':
        # The same durable budget record cannot be consumed on this edge a second time.
        plant.advance_fixture(lambda stamp: None,p['expires_at_ns'],p['deadline_mono_ns'])
    plant.close()


def main():
    ctx=json.loads(Path(sys.argv[1]).read_bytes())
    parent=ctx['parent_pid']; arm_parent(parent)
    sock=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    sock.connect('\0'+ctx['address']);peer(sock,parent)
    try:
        run(ctx,sock,int(sys.argv[2]))
    except Exception as exc:
        try: append_once(Path(ctx['row'])/'CHILD_FAILURE.json',{'reason':str(exc),'error_type':type(exc).__name__})
        except Exception: pass
        try: send(sock,encode({'type':'BLOCKED','reason':str(exc)}))
        except OSError: pass
        return 4
    finally:
        sock.close()
    return 0

if __name__=='__main__':
    sys.exit(main())
