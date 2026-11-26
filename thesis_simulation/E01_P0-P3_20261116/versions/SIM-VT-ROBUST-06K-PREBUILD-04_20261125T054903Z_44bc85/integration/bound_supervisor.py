"""A no-model backend binding a fresh witness reservation to the frozen 03 parent and GDB worker."""
import hashlib,json,os,sys,time
from datetime import datetime,timezone
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parent
P3=ROOT.parent/'SIM-VT-ROBUST-06K-PREBUILD-03_20261125T052512Z_20c997'
sys.dont_write_bytecode=True
sys.path.insert(0,str(P3/'parent_supervisor'))
from identity import REQ,canonical,sha,pid_identity,must
from supervisor import FixtureParent,FixtureTransaction,ns,write_new
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'trust_domains'))
from trust_domains.domain_review import review_approval
from off_guest_witness.off_guest_witness_verifier import TEST

def document(path,obj):
    with path.open('x') as f:
        json.dump(obj,f,sort_keys=True,ensure_ascii=False,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    fd=os.open(path.parent,os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)

class BoundTransaction(FixtureTransaction):
    """Use the 03 fsync/observer protocol and include the external identity in *every* signed payload."""
    def __init__(self, supervisor):
        self.supervisor=supervisor
        super().__init__(supervisor.out/'ledger',supervisor.out/'witness',REQ,supervisor.trial,supervisor.nonce,
           {'parent':supervisor.owner,'child':supervisor.child,'ticket':supervisor.ticket,
            'environment':supervisor.env,'scope':'NATIVE_NO_MODEL','external':supervisor.anchor})
        public_key_bytes=bytes.fromhex(self.public)
        document(supervisor.out/'public_local_observer.json',{'domain':'PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1','observer_identity':self.observer,
         'public_key_hex':self.public,'key_fingerprint':hashlib.sha256(public_key_bytes).hexdigest()})
    def record(self,kind,payload=None):
        s=self.supervisor
        if kind not in ('FAULT','CRASH','TIMEOUT'):
            s.confirm('BEFORE_'+kind)
        proof=dict(payload or {},external_binding=s.anchor)
        event=super().record(kind,proof)
        if event['payload']['external_binding']!=s.anchor:
            raise RuntimeError('SIGNED_EXTERNAL_BINDING_MISMATCH')
        s.trace(kind,{'observer_sequence':event['sequence'],'observer_event_hash':event['current_event_hash']})
        return event

class BoundParent(FixtureParent):
    def __init__(self,out,envelope,key,trial,nonce,fixture_profile,*,client,inject=None,build_id=None):
        super().__init__(out,envelope,key,trial,nonce,fixture_profile,inject=inject)
        # A real authorization can never be consumed by this backend, even if supplied to another process.
        self.formal_status=review_approval(None,None,None,datetime.now(timezone.utc))
        must(self.formal_status=='NOT_FOUND','FORMAL_POLICY_SOURCE')
        self.client=client; self.build=build_id or sha(canonical({'trial':trial,'nonce':nonce,'env':self.env,'scope':'PREBUILD04/NO_MODEL'}))
        self.anchor=None;self.binding=None;self.reservation=None;self.witness_events=[]
    def trace(self,stage,fields=None):
        row={'seq':len(self.witness_events)+1,'kind':stage,'mono_ns':ns(),'binding':self.binding,
             'external_sequence':self.anchor['reservation_sequence'] if self.anchor else None,
             'reservation_hash':self.anchor['reservation_hash'] if self.anchor else None,
             'detail':fields or {}}
        self.witness_events.append(row)
        with (self.out/'integration.jsonl').open('a') as f:
            f.write(json.dumps(row,sort_keys=True,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
    def confirm(self,label):
        head=self.client.confirm(self.binding,self.reservation)
        must(head['reservation_hash']==self.anchor['reservation_hash'] and head['reservation_sequence']==self.anchor['reservation_sequence'],
             'EXTERNAL_RESERVATION_CHANGED')
        # Stable epoch required throughout one live transaction; restart needs separate adjudication.
        must(head['external_boot_epoch']==self.anchor['external_boot_epoch'] and head['service_id']==self.anchor['service_id'],
             'EXTERNAL_SESSION_CHANGED')
        self.trace('CONFIRMED_'+label,{'signed_head':head})
    def reserve_external(self,ev):
        must(self.client is not None,'OFF_GUEST_INTERFACE_MISSING')
        self.binding={'request_id':REQ,'trial_id':self.trial,'nonce':self.nonce,'build_id':self.build,
          'xml_sha256':self.env['xml'],'recipe_sha256':self.env['recipe'],'sdk_sha256':self.env['sdk'],
          'toolchain_sha256':self.env['toolchain'],'process_identity':dict(self.child,pid=self.child['host_pid']),
          'snapshot_id':'guest-fixture-'+self.trial}
        self.trace('IDENTITY_VERIFIED',{'child':self.child,'approval_status':self.formal_status,'formal_budget':0})
        c=self.client.challenge(self.binding)
        self.trace('EXTERNAL_CHALLENGE',{'challenge':c,'challenge_head_seq':c['sequence']})
        self.reservation=r=self.client.reserve(self.binding,c)
        must(r['domain']==TEST and r['trial_id']==self.trial and r['nonce']==self.nonce and r['build_id']==self.build,
             'FIXTURE_ONLY_RESERVATION')
        self.anchor={'binding':self.binding,'reservation_sequence':r['sequence'],'reservation_hash':r['current_event_hash'],
          'service_id':r['service_id'],'external_boot_epoch':r['external_boot_epoch'],'service_key_fingerprint':r['key_fingerprint'],
          'domain':r['domain'],'external_challenge':r['challenge']}
        document(self.out/'external_reservation.json',r)
        self.trace('EXTERNAL_BUDGET_RESERVED',{'reservation':r});self.before('EXTERNAL_RESERVED_BEFORE_LOCAL',ev)
    def verify_live(self,ev):
        live=super().verify_live(ev)
        if self.binding is not None:
            must(dict(self.child,pid=self.child['host_pid'])==self.binding['process_identity'],'EXTERNAL_CHILD_IDENTITY')
        return live
    def handle(self,kind,ev):
        if kind=='READY':
            self.before('READY',ev);must(self.failure is None and self.stage=='INIT','PREPARED_ORDER')
            live=self.verify_live(ev);self.note('IDENTITY_VERIFIED',live);self.reserve_external(ev)
            self.tx=BoundTransaction(self)
            reservation=self.tx.record('BUDGET_RESERVED',{'fixture_build':1,'formal_build':0});self.note('BUDGET_RESERVED')
            self.tx.record('PREPARED',{'child':self.child,'challenge':self.challenge});self.note('PREPARED')
            self.alive();self.before('BEFORE_ACK',ev);self.deadline=ns()+3_000_000_000
            self.context={'xml':self.env['xml'],'recipe':self.env['recipe'],'sdk':self.env['sdk'],
              'mapped_hashes':sorted(m['sha256'] for m in self.mapping),'elf':self.pinned_elf,
              'ns_inode':self.child['pid_ns_inode'],'start_ticks':self.child['start_ticks'],'session':self.challenge,
              'counter_digest':sha(canonical(self.registered)),'trial':self.trial,'nonce':self.nonce,'slot_limit':1,
              'production_budget':0,'ticket_hash':self.ticket,'build_reservation_hash':reservation['current_event_hash'],
              'deadline_ns':self.deadline,'external_binding':self.anchor}
            self.ack=self.tx.record('PARENT_ACK',{'fixture_context':self.context});self.note('PARENT_ACK')
            self.before('AFTER_ACK',ev)
            return {'ok':True,'deadline_ns':self.deadline,'fixture_child_proof':{'event':self.ack}}
        if kind=='STEP_ENTRY':
            # Synthetic control reaches this checkpoint only after child-side grant validation.
            self.confirm('ENTRY_GATE');self.trace('NO_MODEL_FIXTURE_ENTRY_GATE')
        if kind=='FINAL':
            self.confirm('COUNTER_STOP')
        reply=super().handle(kind,ev)
        if kind=='FINAL':self.trace('STOP',{'actual_mj_step':ev['actual_mj_step'],'child_exit':ev['child_exit']})
        return reply
    def finish(self,result):
        self.confirm('FINAL_RECONCILIATION');self.trace('FINAL_RECONCILIATION',{'expected_real_steps':0,'observed_real_steps':result['actual_mj_step'],
         'fixture_admitted':result['admitted_entries'],'fixture_normal_returns':result['normal_returns']})
        return super().finish(result)

    def run(self,case='normal'):
        document(self.out/'integrated_attempt_used.json',{'request':REQ,'trial':self.trial,'nonce':self.nonce,'build':self.build,'retry':False})
        result=super().run(case)
        if self.reservation and self.tx is None and result['status']!='COMPLETED_SOFTWARE_FIXTURE':
            status='PERMANENTLY_CLOSED'
        else:
            status=result['status']
        document(self.out/'integrated_exit.json',{'status':status,'original_parent_status':result['status'],
            'external_reservation_retained':bool(self.reservation),'reservation_anchor':self.anchor,'formal_budget':0,
            'formal_approval':self.formal_status,'off_guest':'UNBOUND','auto_retry':False,'reason':result['reason']})
        return result
