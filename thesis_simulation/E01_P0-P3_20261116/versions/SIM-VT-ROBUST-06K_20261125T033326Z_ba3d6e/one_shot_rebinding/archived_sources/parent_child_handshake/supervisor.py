"""Single-attempt Linux parent; never retries an uncertain child. Holds the exclusive one-edge ownership lock through exit."""
import json
import os
import select
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path
from persistent_ledger.store import encode, append_once, need, sha
from parent_child_handshake.checks import ROOT, FREEZE, frozen, check_prepared, check_ticket
from parent_child_handshake.wire import now, NS, STARTUP_NS, EXIT_NS, before, exact_expiry, peer, recv_json, send, read, grant_request, grant
from crash_protection.ledger import Ledger


def observe(ctx,ledger):
    from independent_observer.client import WitnessClient
    return WitnessClient(Path(ctx['attempt_dir'])/'observer',FREEZE,Path(ctx['ledger_dir']),ctx['trial_id'],
                         sha(encode(ctx['ticket'])),mode=ctx['mode'],nonce=ctx['ticket']['claims']['nonce'],edge_id=ctx['edge_id'],release_manifest_sha256=ctx['bundle_hash'])


def reap(child,force=False):
    if child is None: return None
    if child.poll() is None:
        if not force:
            try: return child.wait(1.0)
            except subprocess.TimeoutExpired: pass
        child.terminate()
        try: child.wait(0.1)
        except subprocess.TimeoutExpired:
            child.kill();child.wait()
    return child.returncode


def supervisor(ctx):
    attempt=Path(ctx['attempt_dir'])
    ledger_dir=Path(ctx['ledger_dir'])
    trial=ctx['trial_id']
    close_reason=None
    child=None; witness=None; conn=None; listener=None; row=None
    result={'mode':ctx['mode'],'trial_id':trial,'real_mj_step_calls':0 if ctx['mode']=='SOFTWARE_SUBSTITUTE' else None,'automatic_retry':False,
            'peer_verified':False,'parent_acknowledged':False,'grant_sent':False,'packet_verified':False}
    try:
        if ctx['mode']=='SOFTWARE_SUBSTITUTE':
            from parent_child_handshake.software_inputs import check_release_fixture
            check_release_fixture(ctx)
        if ctx['mode']=='NATIVE':
            from release_candidate.driver_native import check_deployment
            check_deployment(ctx)
        else: need(ctx['mode']=='SOFTWARE_SUBSTITUTE','MODE')
        check_ticket(ctx,ctx['ticket'])
        with Ledger(ledger_dir,trial,ctx['mode']) as ledger:
            row=ledger.folder
            try:
                witness=observe(ctx,ledger)
                address='h06-'+uuid.uuid4().hex
                parent=os.getpid()
                listener=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
                listener.bind('\0'+address);listener.listen(2)
                context=dict(ctx,row=str(row),parent_pid=parent,address=address)
                append_once(row/'WORKER.json',context)
                cmd=[sys.executable,'-I','-B',str(ROOT/'release_candidate/driver_worker.py'),str(row/'WORKER.json'),str(witness.worker_fd)]
                launch=now()
                with (row/'child.stderr').open('xb') as err:
                    child=subprocess.Popen(cmd,pass_fds=(witness.worker_fd,),close_fds=True,stdin=subprocess.DEVNULL,
                                           stdout=subprocess.DEVNULL,stderr=err,cwd=str(ROOT),
                                           env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','PYTHONDONTWRITEBYTECODE':'1'})
                result['child_pid']=child.pid
                reservation=witness.bind_child(child.pid)
                append_once(row/'WITNESS_RESERVED.json',reservation)
                before(launch+STARTUP_NS)
                need(select.select([listener],[],[],(launch+STARTUP_NS-now())/NS)[0],'STARTUP_DEADLINE')
                conn,_=listener.accept();peer(conn,child.pid)
                result['peer_verified']=True
                listener.close();listener=None
                p=recv_json(conn,launch+STARTUP_NS)
                need(p['type']!='BLOCKED',p.get('reason','EARLY_CHILD_FAILURE'))
                check_prepared(p,ctx,ctx['ticket'],child.pid,parent,now(),time.time_ns(),launch,frozen())
                deadline=p['deadline_mono_ns']
                expiry=p['expires_at_ns']
                result.update(prepared_ns=p['prepared_ns'],deadline_mono_ns=deadline,expires_at_ns=expiry)
                fault=ctx.get('fault')
                if fault=='parent_refuses': raise ValueError('PARENT_DENIED')
                if fault=='parent_disconnect':
                    conn.close();conn=None;raise ValueError('PARENT_DISCONNECTED')
                if fault=='prepared_no_ack':
                    need(not select.select([conn],[],[],min(.05,(deadline-now())/NS))[0],'CHILD_ADVANCED_WITHOUT_ACK')
                    raise ValueError('NO_ACK_NO_ADVANCE')
                if fault in ('parent_ack_delay','parent_ack_timeout'):
                    if fault=='parent_ack_delay': time.sleep(.025)
                    else: time.sleep(max(0,(deadline-now())/NS)+.002)
                before(deadline)
                exact_expiry(expiry,time.time_ns())
                need(child.poll() is None and not (row/'CONSUMED.json').exists(),'BUDGET_OR_CHILD_NOT_FRESH')
                ack=dict(type='ACK',prepared_sha256=sha(encode(p)),ticket_sha256=p['ticket_sha256'],
                         deadline_mono_ns=deadline,expires_at_ns=expiry,parent_ack_ns=now(),child_pid=child.pid,parent_pid=parent)
                witness.record('PARENT_ACKED',dict(parent_ack_ns=ack['parent_ack_ns'],pre_state_sha256=p['state_sha256'],
                                                   pre_fcl_sha256=sha(encode(p['fcl_rows']))))
                append_once(row/'PARENT_ACKED.json',ack)
                if fault=='observer_disconnect': witness.close();raise ValueError('OBSERVER_DISCONNECT')
                before(deadline);exact_expiry(expiry,time.time_ns())
                send(conn,encode(ack))
                if fault=='parent_death_after_ack': os._exit(77)
                result.update(parent_acknowledged=True,parent_ack_ns=ack['parent_ack_ns'])
                final=read(conn,deadline)
                if final.startswith(b'{'):
                    raise ValueError('CHILD_BEFORE_GRANT:'+str(json.loads(final)))
                need(final==grant_request(p),'BAD_FINAL_REQUEST')
                peer(conn,child.pid)
                need(child.poll() is None,'CHILD_EXITED_BEFORE_GRANT')
                before(deadline);exact_expiry(expiry,time.time_ns())
                send(conn,grant(p,ack))
                result['grant_sent']=True
                reply=recv_json(conn,now()+EXIT_NS)
                need(reply['type']=='RESULT',reply.get('reason','UNEXPECTED_POST'))
                rc=reap(child)
                need(rc==0,'CHILD_EXIT_'+str(rc))
                packet=json.loads((row/'PACKET.json').read_bytes())
                need(sha(encode(packet))==reply['packet_sha256'],'POST_PACKET_DIGEST')
                witness_result=witness.finish(rc,packet)
                need(isinstance(witness_result,dict),'NO_WITNESS_RESULT')
                from trust_anchor.codec import verify,TEST as TEST_WITNESS
                final_envelope=dict(witness_result['attestation'])
                if fault=='observer_signature_failure':
                    sig=bytes.fromhex(final_envelope['signature_hex']);final_envelope['signature_hex']=(bytes([sig[0]^1])+sig[1:]).hex()
                try:
                    verify(final_envelope,witness.key,witness.pin,TEST_WITNESS if ctx['mode']=='SOFTWARE_SUBSTITUTE' else 'SIM-VT-ROBUST-06H/PRODUCTION_WITNESS/v1')
                except Exception:
                    result['witness_signature_rejected']=True
                    raise ValueError('WITNESS_FINAL_SIGNATURE_INVALID')
                result.update(packet_verified=True,witness_result=witness_result)
                if ctx['mode']=='NATIVE': result['real_mj_step_calls']=packet['calls_entered']
                result['status']='COMPLETED_SOFTWARE_SUBSTITUTE' if ctx['mode']=='SOFTWARE_SUBSTITUTE' else 'COMPLETED_NATIVE'
            finally:
                if conn is not None: conn.close()
                if listener is not None: listener.close()
                result['child_exitcode']=reap(child,True)
                if witness is not None:
                    try: witness.close()
                    except Exception as err: result['witness_close_reason']=str(err)
    except Exception as e:
        close_reason=str(e)
        result.update(status='PERMANENTLY_CLOSED',reason=close_reason)
    if row is not None:
        # Reservation marks possible entry even when the final return/event was never durably delivered.
        result['budget_reserved']=(row/'CONSUMED.json').is_file() or (row/'BUDGET_RESERVED.json').is_file()
        result['outcome']='OUTCOME_UNKNOWN' if close_reason and (result['grant_sent'] or result['budget_reserved']) else result['status']
        child_error=row/'CHILD_FAILURE.json'
        if child_error.exists(): result['child_failure']=json.loads(child_error.read_bytes())
        append_once(row/'PARENT_RESULT.json',result)
    return result
