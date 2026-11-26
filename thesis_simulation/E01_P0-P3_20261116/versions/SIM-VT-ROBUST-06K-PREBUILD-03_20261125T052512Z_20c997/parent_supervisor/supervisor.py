"""Build supervisor. Its only positive protocol backend is a pinned SDK-free native fixture."""
import json,os,sys,time,uuid
from pathlib import Path
from identity import ROOT,REQ,P2,base_environment,maps,pid_identity,must,canonical,sha,filehash
from approval import fixture_check,formal

sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'counter_integration'))
from persistent_ledger.transaction import FixtureTransaction,reconcile

def ns():return time.monotonic_ns()
def write_new(path,obj):
    with path.open('x',encoding='utf8') as f:
        json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())

class FixtureParent:
    """One parent, one child, one measured release, one event journal. Never accepts a formal ticket here."""
    def __init__(self,out,envelope,key,trial,nonce,fixture_profile,*,inject=None):
        self.out=out; self.env=base_environment()
        self.trial=trial;self.nonce=nonce;self.envelope=envelope;self.key=key
        self.ticket=fixture_check(envelope,key,self.env,trial,nonce)
        self.owner=pid_identity(os.getpid())
        profile_path=ROOT/'counter_integration/profile.json'
        must(filehash(profile_path)=='c269863789c1475978632ce3a61fdf0b6c608172fa5679567c9de81aca872c39' and
             fixture_profile==json.loads(profile_path.read_bytes()),'COUNTER_PROFILE_PIN')
        self.profile=fixture_profile
        self.pinned_elf=fixture_profile['fixture_sha256']
        must(filehash(ROOT/'counter_integration/build/register_fixture')==self.pinned_elf,'FIXTURE_ELF_HASH')
        self.registered={k:v for k,v in fixture_profile['sites'].items() if k not in ('step_end','main_data')}
        self.tx=None;self.events=[];self.child=None;self.mapping=None;self.challenge=None
        self.step_id=None;self.stage='INIT';self.deadline=None;self.failure=None;self.inject=inject
    def before(self,label,ev):
        if self.inject:self.inject(label,self,ev)
    def note(self,stage,detail=None):
        self.stage=stage
        self.events.append({'sequence':len(self.events)+1,'state':stage,'monotonic_ns':ns(),'pid':os.getpid(),
                            'trial_id':self.trial,'detail':detail})
    def verify_live(self,ev):
        must(pid_identity(os.getpid())==self.owner,'PARENT_IDENTITY')
        host=int(ev['host_pid']);now=pid_identity(host)
        must((now['start_ticks'],now['pid_ns_inode'],now['exe_sha256'])==(int(ev['start_ticks']),int(ev['pid_ns_inode']),self.pinned_elf)
             and ev['exe_sha256']==ev['fixture_sha256']==self.pinned_elf and host!=os.getpid(),'CHILD_IDENTITY')
        path=Path('/proc')/str(host)
        status={k:v.strip() for k,v in (s.split(':',1) for s in (path/'status').read_text().splitlines() if ':' in s)}
        must(int(status['NSpid'].split()[-1])==int(ev['pid']) and int(status['TracerPid'])>0 and int(ev['pid'])==int(ev['tid']),'CHILD_TRACE_IDENTITY')
        tracer=pid_identity(int(status['TracerPid']))
        audit=json.loads((P2/'BUILD_TOOLCHAIN_IDENTITY.json').read_bytes())['identity']
        must(tracer['exe_sha256']==audit['audit_tools_this_host']['gdb']['sha256'],'DEBUGGER_IDENTITY')
        # Only this supervisor's descendant tree can be bound to its fixture channel.
        pp=host;parents=[]
        while pp>1 and pp!=os.getpid() and len(parents)<32:
            parents.append(pp)
            pp=int((Path('/proc')/str(pp)/'stat').read_text().rsplit(')',1)[1].split()[1])
        must(pp==os.getpid(),'CHILD_ANCESTRY')
        must(ev['registered_sites']==self.registered,'COUNTER_SITE_SET')
        mx=int(ev['mxcsr']);fc=int(ev['fctrl'])
        must((mx & ((3<<13)|(1<<15)|(1<<6)))==0 and (fc&(3<<10))==0,'CHILD_FP')
        libs=maps(host)
        # The fixture only imports libc, the system loader and its own ELF. SDK must not be present.
        allowed={self.pinned_elf}
        for row in audit['linked_runtime_objects']:
            if row['guest_path'].endswith(('/libc.so.6','/ld-linux-x86-64.so.2')):allowed.add(row['sha256'])
        must({r['sha256'] for r in libs}==allowed,'FIXTURE_RUNTIME_MAPS')
        must(self.child in (None,now) and self.mapping in (None,libs),'RUNTIME_IDENTITY_CHANGED')
        must(self.challenge in (None,ev['challenge']) and bool(ev['challenge']),'CHANNEL_CHALLENGE')
        self.child=now;self.mapping=libs;self.challenge=ev['challenge']
        return {'child':now,'tracer':tracer,'maps':libs,'mxcsr':mx,'fctrl':fc,'site_count':len(self.registered),'channel':self.challenge}
    def alive(self):
        must(self.tx.proc.poll() is None,'WITNESS_DISCONNECTED')
        head=reconcile(self.tx.ledger_dir,self.tx.witness_dir,self.trial)
        must(head['tip']==self.tx.events[-1]['current_event_hash'],'OBSERVER_HEAD')
    def in_time(self,label):
        must(ns()<self.deadline,label)
    def callback(self,kind,ev):
        try:return self.handle(kind,ev)
        except Exception as exc:
            if self.failure is None:self.failure=str(exc)
            raise
    def handle(self,kind,ev):
        if kind=='FAULT':
            if self.failure is None:self.failure=str(ev.get('reason','COUNTER_FAULT'))
            return {'ok':True}
        must(self.failure is None,'PREVIOUS_FAULT')
        self.before(kind,ev)
        if kind=='READY':
            must(self.stage=='INIT','PREPARED_ORDER')
            live=self.verify_live(ev)
            self.note('IDENTITY_VERIFIED',live)
            self.tx=FixtureTransaction(self.out/'ledger',self.out/'witness',REQ,self.trial,self.nonce,
                                       {'parent':self.owner,'child':self.child,'ticket':self.ticket,'environment':self.env,'scope':'NATIVE_NO_MODEL'})
            reservation=self.tx.record('BUDGET_RESERVED',{'fixture_build':1,'formal_build':0});self.note('BUDGET_RESERVED')
            self.tx.record('PREPARED',{'child':self.child,'challenge':self.challenge});self.note('PREPARED')
            self.alive();self.before('BEFORE_ACK',ev)
            self.deadline=ns()+3_000_000_000
            self.context={'xml':self.env['xml'],'recipe':self.env['recipe'],'sdk':self.env['sdk'],
                'mapped_hashes':sorted(m['sha256'] for m in self.mapping),'elf':self.pinned_elf,
                'ns_inode':self.child['pid_ns_inode'],'start_ticks':self.child['start_ticks'],
                'session':self.challenge,'counter_digest':sha(canonical(self.registered)),
                'trial':self.trial,'nonce':self.nonce,'slot_limit':1,'production_budget':0,
                'ticket_hash':self.ticket,'build_reservation_hash':reservation['current_event_hash'],'deadline_ns':self.deadline}
            self.ack=self.tx.record('PARENT_ACK',{'fixture_context':self.context});self.note('PARENT_ACK')
            self.before('AFTER_ACK',ev)
            return {'ok':True,'deadline_ns':self.deadline,'fixture_child_proof':{'event':self.ack}}
        if kind=='FINAL_CHECK':
            must(self.stage=='PARENT_ACK','MISSING_PARENT_ACK')
            self.in_time('FINAL_CHECK_TIMEOUT');live=self.verify_live(ev);self.alive()
            measured=base_environment()
            must(fixture_check(self.envelope,self.key,measured,self.trial,self.nonce)==self.ticket,'FINAL_TICKET_BINDING')
            self.tx.record('FINAL_CHECK',{'child':live['child'],'expires_ns':self.deadline,'environment_digest':sha(canonical(measured))})
            self.note('FINAL_CHECK')
            self.before('BEFORE_GRANT',ev);self.in_time('GRANT_EXPIRED')
            self.tx.record('GRANT',{'scope':'NO_MODEL_ONLY','expires_ns':self.deadline});self.note('GRANT')
            signed=self.tx.record('COUNTER_ARMED',{'fixture_context':self.context,'first_ack':self.ack['current_event_hash']});self.note('COUNTER_ARMED')
            self.alive();self.in_time('GRANT_EXPIRED')
            return {'ok':True,'deadline_ns':self.deadline,'fixture_child_proof':{'event':signed}}
        if kind in ('STEP_ENTRY','STEP_RETURN'):
            must(self.stage==('COUNTER_ARMED' if kind=='STEP_ENTRY' else 'STEP_ENTRY'),'STEP_ORDER')
            self.in_time('STEP_DEADLINE');self.alive()
            if kind=='STEP_ENTRY':
                must(ev['model'] and ev['data'] and ev['data']!=self.profile['sites']['main_data'] and
                     int(ev['generation'])==1,'TEMPORARY_DATA_IDENTITY')
                self.step_id=uuid.uuid4().hex
            else:must(ev['reservation_id']==self.step_id,'RETURN_RESERVATION')
            payload=dict(ev,reservation_id=self.step_id)
            self.tx.record(kind,payload); self.note(kind,{'reservation_id':self.step_id})
            self.in_time('POST_RESERVATION_DEADLINE')
            return {'ok':True,'reservation_id':self.step_id}
        if kind=='FINAL':
            must(self.stage=='STEP_RETURN','UNMATCHED_NORMAL_RETURN')
            self.note('STOPPED',{'counter_final':True})
            return {'ok':True}
        raise ValueError('UNEXPECTED_COUNTER_EVENT')
    def finish(self,result):
        self.before('EXIT_RECEIPT',result)
        must(self.failure is None and self.stage=='STOPPED','INCOMPLETE_CHILD_LIFECYCLE')
        must(result.get('status')=='CLOSED' and result.get('child_exit')==result.get('observer_exit')==0 and
             result.get('admitted_entries')==result.get('normal_returns')==1 and result.get('actual_mj_step')==0 and
             result.get('reservation_id')==self.step_id and result.get('child_proofs_verified')==2,'EXIT_RECEIPT_INCOMPLETE')
        self.tx.record('COMPLETED',{'raw_result_sha256':sha(canonical(result))});self.note('COMPLETED')
        self.tx.record('EXIT',{'code':0,'successful_fixture_only':True});self.alive();self.note('PERMANENTLY_CLOSED')
    def run(self,case='normal'):
        from native_counter import run_fixture
        result=None;outcome='BLOCKED';fault=None
        try:
            result=run_fixture(case,self.out/'counter',self.callback,strict_child=True)
            if self.failure:raise ValueError(self.failure)
            self.finish(result);outcome='COMPLETED_SOFTWARE_FIXTURE'
        except Exception as err:
            fault=self.failure or str(err)
            if self.tx is not None:
                close=self.tx.close_fault(fault)
                outcome=close['outcome']
            self.note('PERMANENTLY_CLOSED',{'reason':fault})
        finally:
            if self.tx is not None:self.tx.shutdown()
        output={'status':outcome,'reason':fault,'counter_result':result,'trial_id':self.trial,
                'nonce':self.nonce,'parent':self.owner,'child':self.child,'events':self.events,
                'observer':self.tx.observer if self.tx else None,'real_xml':0,'real_steps':0,'formal_grant':0}
        write_new(self.out/'parent_result.json',output)
        return output
