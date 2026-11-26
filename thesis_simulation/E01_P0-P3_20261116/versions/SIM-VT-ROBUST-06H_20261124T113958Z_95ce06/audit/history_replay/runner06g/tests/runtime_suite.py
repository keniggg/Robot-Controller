"""Synthetic-only integration and fault tests. Every signing key is ephemeral and test-domain only."""
import argparse
from contextlib import redirect_stdout
from copy import deepcopy
import errno
import io
import json
import os
from pathlib import Path
import signal
import sys
import time
import traceback
from unittest.mock import patch
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from authorization.ticket import Blocked, TEST_DOMAIN, canonical, sha
from crash_protection.ledger import put, journal_rows
from one_shot_executor import transaction, release
from one_shot_executor.transaction import ParentLease, execute_once, inputs, test_bundle_hash
from one_shot_executor.substitute import Substitute


def check(ok, reason):
    if not ok:
        raise AssertionError(reason)


def expect(fn, expected):
    try:
        fn()
    except (Blocked,OSError,ValueError) as exc:
        check(expected in str(exc), 'expected '+expected+'; got '+repr(exc))
        return str(exc)
    raise AssertionError('expected rejection '+expected)


def read(path):
    return json.loads(path.read_bytes())


def signed(key, claim):
    check(claim['domain']==TEST_DOMAIN,'signer limited to test domain')
    return {'claims':claim,'signature_hex':key.sign(canonical(claim)).hex()}


class Case:
    def __init__(self,out,trial,key,pub,config,bundle):
        self.trial=trial
        self.out=out
        out.mkdir()
        self.ledger=out/'ledger'
        self.ledger.mkdir(mode=0o700)
        self.key=key
        self.pub=pub
        self.config=config
        self.bundle=bundle
        now=time.time_ns()
        self.claim={'domain':TEST_DOMAIN,'trial_id':trial,'nonce':os.urandom(16).hex(),
             'identities':deepcopy(config['identities']),'bundle_hash':bundle,'step_count':1,
             'step_size':.002,'reference_index':0,'issued_at_ns':now-10**9,'expires_at_ns':now+600*10**9}
        self.b=Substitute(config)
        self.ticket=signed(key,self.claim)
        self.folder=self.ledger/'by_trial'/trial

    def run(self, hook=None):
        return execute_once(self.b,ParentLease(os.getppid()),self.ledger,self.trial,self.ticket,
                            self.pub,self.bundle,'SOFTWARE_SUBSTITUTE',fault_hook=hook)

    def resign(self):
        self.ticket=signed(self.key,self.claim)

    def rollback(self):
        # Reconstruct a brand-new controller/plant process state, keeping the durable volume.
        self.b=Substitute(self.config)

    def fail_then_reopen(self, code, hook=None):
        reason=expect(lambda:self.run(hook),code)
        before=self.b.call_counts()
        self.rollback()
        retry=expect(self.run,'EDGE_ALREADY_ATTEMPTED')
        return {'first_reason':reason,'first_substitute_counts':before,'restart_reason':retry}

    def attempt_files(self):
        if not self.folder.exists():
            return []
        return sorted(p.name for p in self.folder.iterdir() if p.is_file())


def hard_crash(ctx, boundary):
    pid=os.fork()
    if pid==0:
        try:
            ctx.run(lambda event: os._exit(73) if event==boundary else None)
        finally:
            os._exit(91)
    _,status=os.waitpid(pid,0)
    check(os.WIFEXITED(status) and os.WEXITSTATUS(status)==73,'child did not die at requested boundary')
    check(not (ctx.folder/'final.json').exists(),'incomplete run marked final')
    names=[x['event'] for x in journal_rows(ctx.folder/'events.jsonl')]
    check(names[-1]==boundary,'unexpected last durable event')
    reason=expect(ctx.run,'EDGE_ALREADY_ATTEMPTED')
    return dict(crash_exit=73,last_durable_event=names[-1],final_present=False,restart=reason,
                consumed=(ctx.folder/'CONSUMED.json').exists(),
                observable_calls='possible, outcome unconfirmed' if boundary=='STEP_ENTER' else
                'one substitute return observed' if 'STEP_RETURN' in names else 'no recorded call entry')


def disconnect(ctx):
    """A test-owned grandchild gets real Linux parent-death SIGKILL while holding the transaction lock."""
    ready_r,ready_w=os.pipe()
    info_r,info_w=os.pipe()
    intermediary=os.fork()
    if intermediary==0:
        os.close(info_r)
        parent_pid=os.getpid()
        child=os.fork()
        if child==0:
            os.close(ready_r)
            os.close(info_w)
            lease=ParentLease(parent_pid,arm_kernel=True)
            def pause_at(name):
                if name=='PRE_LOCKED':
                    os.write(ready_w,b'1')
                    signal.pause()
            try:
                execute_once(ctx.b,lease,ctx.ledger,ctx.trial,ctx.ticket,ctx.pub,ctx.bundle,
                             'SOFTWARE_SUBSTITUTE',pause_at)
            finally:
                os._exit(93)
        os.close(ready_w)
        os.write(info_w,str(child).encode())
        os.close(info_w)
        ok=os.read(ready_r,1)
        os._exit(0 if ok==b'1' else 94)
    os.close(info_w)
    os.close(ready_r)
    os.close(ready_w)
    child=int(os.read(info_r,32));os.close(info_r)
    _,status=os.waitpid(intermediary,0)
    check(os.WIFEXITED(status) and os.WEXITSTATUS(status)==0,'parent did not reach PRE_LOCKED')
    for _ in range(100):
        try:
            state=Path('/proc',str(child),'stat').read_text().rsplit(')',1)[1].split()[0]
        except FileNotFoundError:
            state='gone'
        if state in ('Z','gone'):
            break
        time.sleep(.005)
    check(state in ('Z','gone'),'child survived parent death')
    names=[x['event'] for x in journal_rows(ctx.folder/'events.jsonl')]
    check(names[-1]=='PRE_LOCKED' and 'STEP_ENTER' not in names,'unexpected last event')
    return dict(parent_exit=True,child_state=state,last_durable_event=names[-1],
                restart=expect(ctx.run,'EDGE_ALREADY_ATTEMPTED'))


def concurrent(ctx):
    children=[]
    gate_r,gate_w=os.pipe()
    for _ in range(2):
        pid=os.fork()
        if pid==0:
            os.close(gate_w)
            os.read(gate_r,1)
            try:
                ctx.run()
                os._exit(0)
            except Blocked as exc:
                os._exit(6 if str(exc) in ('ANOTHER_OWNER','EDGE_ALREADY_ATTEMPTED') else 7)
            except BaseException:
                os._exit(8)
        children.append(pid)
    os.close(gate_r);os.write(gate_w,b'11');os.close(gate_w)
    codes=sorted(os.WEXITSTATUS(os.waitpid(p,0)[1]) for p in children)
    check(codes==[0,6],'multiple writers or unexpected exit: '+str(codes))
    return {'worker_exit_codes':codes,'durable_entries':read(ctx.folder/'final.json')['call_entries']}


def cases():
    out=[]
    def add(key,kind,arg=None,expected=None):
        out.append((key,kind,arg,expected))
    add('NORMAL','ok')
    add('DUPLICATE_TICKET','restart')
    add('EXPIRED','claim','expires_at_ns','TICKET_TIME_WINDOW')
    add('WRONG_TRIAL','claim','trial_id','TRIAL_ID_MISMATCH')
    for k in ('model_hash','scene_hash','initial_state_hash','terminal_set_hash','controller_hash'):
        add('WRONG_'+k.upper(),'id',k,'TICKET_IDENTITY_MISMATCH')
    add('STEP_COUNT','claim','step_count','INVALID_STEP_COUNT')
    add('STEP_SIZE','claim','step_size','INVALID_STEP_SIZE')
    add('MISSING_FCL_PAIR','fault','missing_pair','FCL_fcl_count')
    add('CHANGED_PRIMARY','fault','fcl_changes_state','PRE_STATE_CHANGED')
    add('QUEUE_NONEMPTY','fault','busy_queue','CONTROL_QUEUE_NOT_EMPTY')
    add('OWNER_LOST','fault','no_owner','OWNER_LOST')
    add('STOP_IDEMPOTENT','stop')
    add('OLD_TICKET_RESTORE','spent_nonce')
    add('PARENT_DISCONNECT','disconnect')
    add('CHILD_CRASH','crash','CONSUMED')
    add('DISK_FULL','disk','CONSUMED.json')
    add('TRUNCATED_LOG','truncate')
    add('ROUNDING_CHANGED','fault','bad_fp','FP_OR_LIBRARY_MISMATCH')
    add('MUJOCO_CHANGED','fault','wrong_library','FP_OR_LIBRARY_MISMATCH')
    add('RESTART_AFTER_FAULT','restart_fault')
    add('SECOND_STEP','second')
    add('ZERO_BUDGET_STATUS','zero')
    add('NO_TICKET','none')
    add('SIGNED_TEST_TICKET_NATIVE_REFUSED','native_disabled')
    add('BAD_SIGNATURE','tamper')
    add('CONCURRENT_OWNERS','race')
    add('DISK_FAIL_AFTER_STEP','disk','final.json')
    add('CRASH_POSSIBLE_ENTRY','crash','STEP_ENTER')
    add('CRASH_AFTER_RETURN','crash','STEP_RETURN')
    add('NON_HASH_MATCHING_BUNDLE','claim','bundle_hash','BUNDLE_HASH')
    add('WRONG_ROW','claim','reference_index','INVALID_REFERENCE_INDEX')
    for k in ('stop_owner_hash','watchdog_hash','bench_path_hash','equilibrium_hash','local_domain_hash'):
        add('WRONG_'+k.upper(),'id',k,'TICKET_IDENTITY_MISMATCH')
    for k,e in [('post_local','FCL_BELOW_LOCAL_ENVELOPE'),('post_collides','FCL_fcl_collision'),('wrong_fcl_binding','FCL_fcl_wrong_state'),
                ('wrong_pair','FCL_fcl_pair_roster'),('wrong_state','FULL_STATE_IDENTITY'),
                ('reported_ctrl','ROW0_REFERENCE'),('reported_model','BACKEND_IDENTITY'),
                ('bad_warm','POST_SUCCESSOR'),('wrong_time','POST_SUCCESSOR'),
                ('late_fp','POST_FP_MISMATCH'),('changed_ctrl','POST_REFERENCE_FREEZE'),
                ('exogenous_change','POST_SUCCESSOR'),('during_call','SUBSTITUTE_CALL_INTERRUPTED')]:
        add(k.upper(),'fault',k,e)
    add('FRESH_TICKET_SAME_EDGE','new_id')
    add('DISK_FAIL_BEFORE_LOCK','disk','pre.bin')
    return out


def evaluate(name,kind,arg,expected,c):
    if kind=='ok':
        result=c.run()
        check(result['call_entries']==result['call_returns']==1 and result['native_mj_step_calls']==0,'count')
        return dict(status=result['status'],reread_digest=sha((c.folder/'final.json').read_bytes()))
    if kind=='claim':
        bad_value={'expires_at_ns':time.time_ns()-1,'trial_id':'OTHER','step_count':2,
                   'step_size':.004,'bundle_hash':'f'*64,'reference_index':1}
        c.claim[arg]=bad_value[arg];c.resign()
        return {'reason':expect(c.run,expected)}
    if kind=='id':
        c.claim['identities'][arg]='0'*64;c.resign()
        return {'reason':expect(c.run,expected)}
    if kind=='fault':
        c.b.fault=arg
        return c.fail_then_reopen(expected)
    if kind=='restart':
        c.run();c.rollback()
        return {'reason':expect(c.run,'EDGE_ALREADY_ATTEMPTED')}
    if kind=='spent_nonce':
        (c.ledger/'by_nonce').mkdir(mode=0o700)
        put(c.ledger/'by_nonce'/c.claim['nonce'],dict(trial_id='ARCHIVED',ticket_sha256='a'*64))
        return c.fail_then_reopen('NONCE_ALREADY_SPENT')
    if kind=='new_id':
        c.run()
        c.trial='OTHER_TRIAL';c.claim['trial_id']=c.trial;c.claim['nonce']=os.urandom(16).hex();c.resign();c.rollback()
        return {'reason':expect(c.run,'EDGE_ALREADY_ATTEMPTED'),'distinct_signed_test_ticket':True}
    if kind=='stop':
        c.run()
        c.b.stop();c.b.stop()
        check(c.b.stop_latched() and c.b.queue_depth()==0 and c.b.call_counts()==(1,1),'stop duplicate')
        return {'latched':True,'stale_command':expect(lambda:c.b.enqueue('OLD_CLOSE'),'OLD_REFERENCE_REJECTED')}
    if kind=='second':
        c.run()
        from one_shot_executor.transaction import OneCall
        budget=OneCall();budget.reserve()
        rc=expect(budget.reserve,'SECOND_STEP_FORBIDDEN')
        receipt=dict(read(c.folder/'CONSUMED.json'),ticket=c.ticket)
        reason=expect(lambda:c.b.integrate_once(receipt),'SUBSTITUTE_INPUT_CHANGED')
        check(c.b.call_counts()==(1,1),'second step was taken')
        return {'internal_budget_double_reserve':rc,'backend_refusal':reason,'call_counts':[1,1]}
    if kind=='disk':
        from crash_protection import ledger
        original=ledger.put
        def fail_write(path,data):
            if path.name==arg:
                raise OSError(errno.ENOSPC,'injected ENOSPC writing '+arg)
            return original(path,data)
        with patch.object(ledger,'put',fail_write),patch.object(transaction,'put',fail_write):
            result=c.fail_then_reopen('injected ENOSPC')
        check(not (c.folder/'final.json').exists(),'disk failure marked successful')
        result['durable_fault']=read(c.folder/'FAULT.json')
        return result
    if kind=='crash':
        return hard_crash(c,arg)
    if kind=='disconnect':
        return disconnect(c)
    if kind=='race':
        return concurrent(c)
    if kind=='truncate':
        def hook(event):
            if event=='PRE_LOCKED':
                log=c.folder/'events.jsonl'
                with log.open('r+b') as stream:
                    stream.seek(-12,2);stream.truncate();stream.flush();os.fsync(stream.fileno())
        return c.fail_then_reopen('JOURNAL_TRUNCATED',hook)
    if kind=='restart_fault':
        c.b.fault='during_call'
        result=c.fail_then_reopen('SUBSTITUTE_CALL_INTERRUPTED')
        result['durable_fault']=read(c.folder/'FAULT.json')
        return result
    if kind=='none':
        c.ticket=None
        return {'reason':expect(c.run,'MISSING_TICKET')}
    if kind=='tamper':
        c.ticket['claims']['step_count']=2
        return {'reason':expect(c.run,'TICKET_SIGNATURE')}
    if kind=='zero':
        stream=io.StringIO()
        with redirect_stdout(stream):
            check(release.main([])==0,'zero-budget CLI status')
        result=json.loads(stream.getvalue())
        check(result['native_budget']==0 and result['native_mj_step_calls']==0,'zero policy')
        check('one_shot_executor.native.backend' not in sys.modules,'native backend loaded in software tests')
        return result
    if kind=='native_disabled':
        path=c.out/'test_ticket_only.json'
        put(path,c.ticket)
        stream=io.StringIO()
        with redirect_stdout(stream):
            check(release.main(['--ticket',str(path)])==4,'production accepted test ticket')
        result=json.loads(stream.getvalue())
        check(result['reason']=='ZERO_NATIVE_BUDGET' and not(c.ledger/'EDGE_ATTEMPTED.json').exists()
              and 'one_shot_executor.native.backend' not in sys.modules,'native policy gate')
        return result
    raise ValueError('unknown test: '+name)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--results',type=Path,required=True)
    parser.add_argument('--work',type=Path,required=True)
    parser.add_argument('--normal',type=Path,required=True)
    args=parser.parse_args()
    for output in [args.results,args.work,args.normal]:
        check(not output.exists() and (ROOT/'tests').resolve() in output.resolve().parents,'refuse overwrite/escape')
    args.work.mkdir()
    key=Ed25519PrivateKey.generate()
    pub=key.public_key().public_bytes(serialization.Encoding.Raw,serialization.PublicFormat.Raw)
    cfg,bundle=inputs(),test_bundle_hash()
    rows=[]
    for index,(name,kind,arg,expected) in enumerate(cases(),1):
        out=args.normal if name=='NORMAL' else args.work/name
        out=out.resolve()
        c=Case(out,name,key,pub,cfg,bundle)
        try:
            result=evaluate(name,kind,arg,expected,c)
            passed=True
        except Exception as exc:
            result={'error':repr(exc),'traceback':traceback.format_exc()}
            passed=False
        saved=dict(test_id=index,name=name,passed=passed,observed=result,evidence_files=c.attempt_files(),
                   case_path=str(out.relative_to(ROOT)),mode='SOFTWARE_SUBSTITUTE',native_mj_step_calls=0)
        put(out/'TEST_RECEIPT.json',saved)
        rows.append(saved)
    summary={'mode':'SOFTWARE_SUBSTITUTE','test_count':len(rows),'passed':sum(r['passed'] for r in rows),
             'fault_categories_required':25,'real_grants_created':0,'real_grants_consumed':0,
             'native_mj_step_calls':0,'real_integrations':0,'bundle_hash':bundle,'tests':rows}
    put(args.results,summary)
    print(json.dumps({k:v for k,v in summary.items() if k!='tests'}))
    for row in rows:
        if not row['passed']:
            print(row['name'],row['observed']['error'])
    return int(len(rows)!=summary['passed'])


if __name__=='__main__':
    raise SystemExit(main())
