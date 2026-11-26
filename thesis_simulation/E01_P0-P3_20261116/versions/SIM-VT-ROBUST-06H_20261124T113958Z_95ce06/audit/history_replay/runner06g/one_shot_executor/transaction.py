"""Serial one-edge transaction. Default deployment has no native permission or signed execution ticket."""
import ctypes
import math
import os
from pathlib import Path
import signal
import struct
import time
from authorization.ticket import Blocked, TEST_DOMAIN, NATIVE_DOMAIN, canonical, sha, require, verify
from crash_protection.ledger import Ledger, put
from post_step_audit.check import check_successor, fcl_report

STATE = struct.Struct('<108d')
EIGHT = struct.Struct('<8d')
ROOT = Path(__file__).resolve().parents[1]
FROZEN_MANIFEST_HASH = '5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833'


class OneCall:
    """Reserve irrevocably before entering backend. Exceptions never refund the budget."""
    def __init__(self):
        self.entered = 0
        self.returned = 0
        self.after_return_ns = None

    def reserve(self):
        require(not self.entered, 'SECOND_STEP_FORBIDDEN')
        self.entered = 1

    def invoke(self, backend, receipt, ticket):
        require(self.entered == 1 and not hasattr(self, '_invoked'), 'SECOND_STEP_FORBIDDEN')
        self._invoked = True
        backend.integrate_once(dict(receipt,ticket=ticket))
        self.after_return_ns = time.monotonic_ns()
        self.returned = 1
        backend.stop()  # No fsync or other slow work between return and the stop latch.
        return time.monotonic_ns()


class ParentLease:
    """Native child binds its launching reviewer process. Kernel kills on parent death including a fork race."""
    def __init__(self, expected_pid, arm_kernel=False):
        self.expected_pid=expected_pid
        if arm_kernel:
            libc=ctypes.CDLL(None,use_errno=True)
            require(libc.prctl(1, signal.SIGKILL,0,0,0)==0, 'PARENT_LEASE_SETUP')
        self.check()

    def check(self):
        require(os.getppid()==self.expected_pid and self.expected_pid>1, 'PARENT_LOST')


def inputs():
    import json
    data=(ROOT/'source_inputs/freeze.json').read_bytes()
    require(sha(data)==FROZEN_MANIFEST_HASH,'FREEZE_FILE_IDENTITY')
    return json.loads(data)


def test_bundle_hash():
    # Changing any executable control or audit implementation invalidates software-test tickets.
    files=['one_shot_executor/transaction.py','one_shot_executor/release.py','one_shot_executor/substitute.py',
           'authorization/ticket.py','crash_protection/ledger.py','post_step_audit/check.py','source_inputs/freeze.json']
    return sha(canonical({p:sha((ROOT/p).read_bytes()) for p in files}))


def validate_fcl(result,state_hash,config,pre):
    try:
        checked=fcl_report(result,state_hash,config,original=pre)
        require(checked['minimum_m']>=config['local_clearance_lower_m'],'FCL_BELOW_LOCAL_ENVELOPE')
        return checked
    except (TypeError,KeyError,ValueError) as exc:
        raise Blocked('FCL_'+str(exc))


def native_diagnostics(b, raw, post):
    diag=b.diagnostics()
    mode='last_mj_step_solver_evaluation_at_source_step_0' if post else 'not_evaluated'
    require(diag['state_hex']==raw.hex() and diag['state_sha256']==sha(raw),'NATIVE_DIAGNOSTIC_INPUT')
    values=STATE.unpack(raw)
    require(diag['sim_time']==values[0] and diag['qpos']==list(values[1:9]) and
            diag['qvel']==list(values[9:17]) and diag['warmstart']==list(values[17:25]) and
            diag['ctrl']==list(values[25:33]),'NATIVE_DIAGNOSTIC_COMPONENT')
    wrench=[x for row in diag['cartesian_applied_wrench'] for x in row]
    require(diag['generalized_applied_force']==[0.]*8 and len(diag['cartesian_applied_wrench'])==11 and
            all(len(row)==6 for row in diag['cartesian_applied_wrench']) and wrench==[0.]*66,
            'NATIVE_EXTERNAL_FORCE')
    require(diag['equality_id']==0 and diag['equality_name']=='A_urdf_finger_mimic' and
            diag['equality_active'] is True and diag['faulted'] is False,'NATIVE_EQUALITY_OR_FAULT')
    require(diag['warning_counts_and_lastinfo'] and all(len(row)==2 and row[0]==0
            for row in diag['warning_counts_and_lastinfo']),'NATIVE_SOLVER_WARNING')
    require(diag['solver_outputs_phase']==mode and
            (diag['solver_evaluated_at_s'],diag['ncon'],diag['nefc'])==
            ((0.,0,1) if post else (None,None,None)),'NATIVE_SOLVER_EVALUATION_PHASE')
    n=int(post)
    require((diag['native_entry_count'],diag['native_return_count'])==(n,n)
            and diag['stop_latched'] is post, 'NATIVE_DIAGNOSTIC_COUNTER')
    return diag


def check_parent_and_owner(b, parent):
    parent.check()
    require(b.queue_depth()==0,'CONTROL_QUEUE_NOT_EMPTY')
    require(b.owner_ok() is True,'OWNER_LOST')


def execute_once(b, parent, ledger_root, trial_id, ticket, key, bundle_hash, mode, fault_hook=None):
    # The only actual caller allowed to inject a hook uses a pure-Python substitute.
    from one_shot_executor.substitute import Substitute
    require((mode=='SOFTWARE_SUBSTITUTE' and type(b) is Substitute) or
            (mode=='NATIVE' and fault_hook is None and b.__class__.__module__=='one_shot_executor.native.backend'),
            'MODE_BACKEND')
    def checkpoint(name):
        if fault_hook is not None:
            fault_hook(name)
    config=inputs()
    domain=TEST_DOMAIN if mode=='SOFTWARE_SUBSTITUTE' else NATIVE_DOMAIN
    ids=config['identities']
    verify(ticket,key,domain,trial_id,ids,bundle_hash,time.time_ns())
    one=OneCall()
    with Ledger(ledger_root,trial_id,mode) as ledger:
        folder=ledger.folder
        log=ledger.journal
        try:
            def emit(name,**fields):
                log.append(name,**fields)
                checkpoint(name)
            def save(name,obj):
                return put(folder/name,obj)
            save('ticket.json',ticket)
            if mode=='SOFTWARE_SUBSTITUTE':
                save('test_authority_public.hex',key.hex().encode()+b'\n')
            require(b.identity()==ids,'BACKEND_IDENTITY')
            source=bytes.fromhex(config['initial_hex'])
            b.restore(source)
            emit('SOURCE_LOADED')
            pre=b.snapshot()
            require(isinstance(pre,bytes) and len(pre)==STATE.size and pre==source and
                    sha(pre)==ids['initial_state_hash'], 'FULL_STATE_IDENTITY')
            emit('STATE_108_VERIFIED',state_sha256=sha(pre))
            control=EIGHT.pack(*b.ctrl())
            emit('CTRL_READ')
            require(pre[25*8:33*8]==control==EIGHT.pack(*config['reference']),'ROW0_REFERENCE')
            emit('ROW0_VERIFIED',reference_index=0)
            require(control[-16:]==struct.pack('<2d',-0.02499,0.02499),'FINGER_REFERENCE')
            emit('FINGERS_VERIFIED')
            require(b.queue_depth()==0,'CONTROL_QUEUE_NOT_EMPTY')
            emit('QUEUE_EMPTY')
            require(b.owner_ok() is True,'OWNER_LOST')
            emit('SINGLE_OWNER')
            fp=b.environment()
            require(fp==config['float_env'],'FP_OR_LIBRARY_MISMATCH')
            save('fp_pre.json',fp)
            emit('FP_PRE_VERIFIED')
            require(pre[:8]==struct.pack('<d',0.),'SOURCE_TIME')
            emit('TIME_ZERO')
            save('pre.bin',pre)
            if mode=='NATIVE':
                save('pre_native_diagnostics.json',native_diagnostics(b,pre,False))
            emit('PRE_SAVED',state_sha256=sha(pre))
            pre_fcl=b.fcl()
            save('pre_fcl.json',pre_fcl)
            validate_fcl(pre_fcl,sha(pre),config,True)
            emit('PRE_FCL',state_sha256=sha(pre),pairs=85,collisions=0)
            require(b.snapshot()==pre,'PRE_STATE_CHANGED')
            emit('PRE_REREAD_EQUAL')
            check_parent_and_owner(b,parent)
            save('PRE_LOCK.json',dict(state_sha256=sha(pre),reference_index=0,mode=mode))
            emit('PRE_LOCKED',state_sha256=sha(pre))
            log.validate()
            require(b.identity()==ids,'PREFREEZE_IDENTITY_CHANGED')
            if mode=='NATIVE':
                from one_shot_executor.parent_watch import notify_ready
                notify_ready()
            verify(ticket,key,domain,trial_id,ids,bundle_hash,time.time_ns())  # Recheck expiry after native FCL.
            receipt=ledger.consume(ticket,ids,sha(pre),bundle_hash)
            checkpoint('CONSUMED')
            check_parent_and_owner(b,parent)
            require(b.call_counts()==(0,0),'PRE_BACKEND_COUNTER')
            one.reserve()
            emit('BUDGET_RESERVED',remaining=0)
            # Native library images are pinned on restore; rehash on PRE_LOCKED before starting the response clock.
            require(b.environment()==fp,'LAST_MOMENT_FP_IDENTITY')
            require(b.snapshot()==pre,'PRE_STATE_CHANGED')
            verify(ticket,key,domain,trial_id,ids,bundle_hash,time.time_ns())
            emit('STEP_ENTER',state_sha256=sha(pre),sequence=1)
            log.validate()
            check_parent_and_owner(b,parent)
            stop_ns=one.invoke(b,receipt,ticket)
            emit('STEP_RETURN',call_return_ns=one.after_return_ns,sequence=1)
            emit('STOP_LATCHED',actual_latch_ns=stop_ns,queue_depth=b.queue_depth())
            check_parent_and_owner(b,parent)
            require(b.stop_latched() is True and EIGHT.pack(*b.ctrl())==control,'POST_REFERENCE_FREEZE')
            post=b.snapshot()
            save('post.bin',post)
            if mode=='NATIVE':
                save('post_native_diagnostics.json',native_diagnostics(b,post,True))
            emit('POST_SAVED',state_sha256=sha(post))
            post_fcl=b.fcl()
            save('post_fcl.json',post_fcl)
            validate_fcl(post_fcl,sha(post),config,False)
            emit('POST_FCL',state_sha256=sha(post),pairs=85,collisions=0)
            require(b.snapshot()==post,'POST_STATE_CHANGED')
            cert=check_successor(config,pre,post)
            save('successor.json',cert)
            require(cert['passed'],'POST_SUCCESSOR_'+','.join(cert['errors']))
            fp_after=b.environment()
            save('fp_post.json',fp_after)
            require(fp_after==fp,'POST_FP_MISMATCH')
            require(one.returned==one.entered==1 and b.call_counts()==(1,1),'COUNTER_FAILURE')
            emit('AUDIT_PASS')
            check_parent_and_owner(b,parent)
            emit('EXIT')
            log.validate()
            checkpoint('BEFORE_FINAL')
            files={p.name:sha(p.read_bytes()) for p in sorted(folder.iterdir()) if p.is_file()}
            result=dict(mode=mode,trial_id=trial_id,identities=ids,status='COMPLETED',
                        source='simulated test vectors' if mode=='SOFTWARE_SUBSTITUTE' else 'isolated native',
                        call_entries=one.entered,call_returns=one.returned,
                        queue_depth=0,stop_latched=True,owner_ok=True,dispatches=0,
                        native_mj_step_calls=b.call_counts()[0] if mode=='NATIVE' else 0,
                        backend_call_entries=b.call_counts()[0],backend_call_returns=b.call_counts()[1],pre_state_sha256=sha(pre),
                        post_state_sha256=sha(post),reference=config['reference'],reference_index=0,
                        closure_curve_frozen=True,rearm_enabled=False,events_sha256=files['events.jsonl'],
                        files=files,real_braking_measured=False)
            save('final.json',result)
            return result
        except BaseException as exc:
            # Crash may preclude writing more evidence. Existing edge tombstone is sufficient for no retry.
            try:
                b.stop()
            except BaseException:
                pass
            if mode=='NATIVE':
                try:
                    put(folder/'native_failure_readback.json',b.diagnostics())
                except BaseException:
                    pass
            try:
                status=('RETURN_OBSERVED' if one.returned else
                        'ENTRY_POSSIBLE_OUTCOME_UNKNOWN' if hasattr(one,'_invoked') else 'NO_CALL_IN_THIS_PROCESS')
                put(folder/'FAULT.json',dict(reason=str(exc),mode=mode,trial_id=trial_id,
                    call_outcome=status,permanently_closed=True,automatic_retry=False))
            except (OSError,ValueError):
                pass
            raise
