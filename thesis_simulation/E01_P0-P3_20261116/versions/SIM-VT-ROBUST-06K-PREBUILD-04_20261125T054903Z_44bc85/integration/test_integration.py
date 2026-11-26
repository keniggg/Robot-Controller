"""End-to-end regressions with an independent local witness process. No production identities."""
import argparse,csv,json,multiprocessing as mp,os,sqlite3,sys,time,uuid
from pathlib import Path
D=Path(__file__).resolve().parent
from bound_supervisor import BoundParent,P3,ROOT,document,ns
sys.path.insert(0,str(P3/'tests'))
from parent_cases import base_environment,issue,canonical
from off_guest_witness.off_guest_witness_client import FixtureService,WitnessClient
from public_capture import PublicCaptureClient

# limits are on the SDK-free scalar stand-in only.
SPECS=[
 ('P17','crash_after_external_before_local','crash_external','OUTCOME_UNKNOWN',0,0,1),
 ('P18','external_disconnect_after_local','drop_external','PERMANENTLY_CLOSED',0,0,1),
 ('P19','observer_key_changed','observer_key','PERMANENTLY_CLOSED',0,0,1),
 ('P20','parent_identity_changed','parent_id','PERMANENTLY_CLOSED',0,0,1),
 ('P21','runtime_maps_binding_changed','runtime_maps','PERMANENTLY_CLOSED',0,0,1),
 ('P22','counter_parent_observer_disconnect','observer_lost','PERMANENTLY_CLOSED',0,0,1),
 ('P23','old_ack_from_other_signed_trial','old_ack','PERMANENTLY_CLOSED',0,0,1),
 ('P24','old_grant_from_other_signed_trial','old_grant','PERMANENTLY_CLOSED',0,0,1),
 ('P25','native_body_crash_after_redeemed_budget','crash','OUTCOME_UNKNOWN',1,0,1),
 ('P26','native_return_observation_lost','lost_return','OUTCOME_UNKNOWN',1,0,1),
 ('P27','receipt_binding_corrupted','binding','PERMANENTLY_CLOSED',0,0,1),
 ('P28','witness_reboot_during_live_handshake','restart','PERMANENTLY_CLOSED',0,0,1),
 ('P29','missing_counter_stop_before_external_commit','missing_site','BLOCKED',0,0,0)]
class FaultParent(BoundParent):
 def handle(self,kind,e):
    answer=super().handle(kind,e)
    if (self.mode=='old_ack' and kind=='READY') or (self.mode=='old_grant' and kind=='FINAL_CHECK'):
       old=self.previous[kind]
       document(self.out/'replay_injection.json',{'kind':kind,'current_trial':self.trial,
                 'old_signature_event':old['event'],'current_signed_event_hash':answer['fixture_child_proof']['event']['current_event_hash']})
       answer=dict(answer,fixture_child_proof=old)
    return answer

def make(d,service,testmode,trial,nonce,profile,envelope,pub,previous):
 c=PublicCaptureClient(service.endpoint,service.pin,d/'client')
 def inject(stage,s,e):
    if stage=='EXTERNAL_RESERVED_BEFORE_LOCAL' and testmode=='crash_external':
       document(d/'crash_point.json',{'parent_pid':os.getpid(),'stage':stage,'local_transaction':False,'reservation':s.anchor,'monotonic_ns':ns()})
       os._exit(86)
    if stage=='AFTER_ACK':
       if testmode=='observer_key':s.tx.public='0'*64
       if testmode=='parent_id':s.owner=dict(s.owner,start_ticks=s.owner['start_ticks']+1)
       if testmode=='runtime_maps':s.mapping=[dict(x,sha256='0'*64) for x in s.mapping]
       if testmode=='observer_lost':s.tx.proc.terminate();s.tx.proc.wait(timeout=3)
       if testmode=='drop_external':service.stop()
       if testmode=='restart':service.restart()
       if testmode=='binding':s.reservation=dict(s.reservation,current_event_hash='0'*64)
 s=FaultParent(d,envelope,pub,trial,nonce,profile,client=c,inject=inject)
 s.mode=testmode;s.previous=previous
 return s

def observed_external(path):
 with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as conn:
    return list(conn.execute('select seq,hash,trial,nonce from reservations order by seq'))
def run_sample(d,mode,previous):
 d.mkdir();trial=uuid.uuid4().hex;nonce=uuid.uuid4().hex
 profile=json.loads((P3/'counter_integration/profile.json').read_bytes());env=base_environment();envelope,key=issue(env,trial,nonce)
 document(d/'test_scope.json',dict(testcase=mode,test_key_public_hex=key.hex(),signed_test_envelope=envelope,production_approval='NOT_FOUND',formal_budget=0))
 with FixtureService(d/'external') as service:
    if mode=='crash_external':
       def dying():
          p=make(d,service,mode,trial,nonce,profile,envelope,key,previous);p.run()
       proc=mp.get_context('fork').Process(target=dying);proc.start();proc.join(12)
       if proc.is_alive():proc.terminate();proc.join(3);raise RuntimeError('CRASH_WORKER_TIMEOUT')
       mark=json.loads((d/'crash_point.json').read_bytes())
       old=json.loads((d/'external_reservation.json').read_bytes())
       b=dict(mark['reservation']['binding'])
       b['process_identity']=dict(b['process_identity'],host_pid=os.getpid(),pid=os.getpid())
       # This is explicitly an adjudication probe for the consumed transaction, never another build.
       client=WitnessClient(service.endpoint,service.pin,d/'fresh_adjudicator')
       retry_reason=''
       try: client.reserve(b,client.challenge(b))
       except (RuntimeError,OSError) as exc:retry_reason=str(exc)
       assert proc.exitcode==86 and retry_reason and not (d/'ledger').exists()
       result={'outcome':'OUTCOME_UNKNOWN','reason':'PARENT_EXIT_86_AFTER_EXTERNAL_COMMIT','entries':0,'returns':0,
            'worker_exit':proc.exitcode,'independent_adjudicator_pid':os.getpid(),'adjudication_denied':retry_reason,
            'closed':bool(retry_reason),'no_local_tx':not (d/'ledger').exists(),'past_signed_reservation':old['current_event_hash'],
            'entry_semantics':'0 fixture entry authorizations; original supervisor missing exit is kept unknown'}
    else:
       p=make(d,service,mode,trial,nonce,profile,envelope,key,previous)
       result0=p.run(mode if mode in ('crash','lost_return','missing_site') else 'normal')
       if result0.get('counter_result') is None:raise RuntimeError(result0)
       z=result0['counter_result'];end=json.loads((d/'integrated_exit.json').read_bytes())
       db=d/'witness/witness.sqlite'
       kinds=[]
       if db.is_file():
          from persistent_ledger.transaction import witness_events
          kinds=[e['kind'] for e in witness_events(db.parent,trial)]
       result={'outcome':end['status'],'reason':result0['reason'],'entries':kinds.count('STEP_ENTRY'),'returns':kinds.count('STEP_RETURN'),
          'native_admitted_entries':z.get('admitted_entries'),'native_matched_returns':z.get('normal_returns'),
          'counter_status':z['status'],'counter_reason':z['reason'],'verified_child_proofs':z.get('child_proofs_verified'),
          'closed':True,'fixture_child_pid':z['host_pid'],'actual_sdk_steps':z['actual_mj_step']}
    rows=observed_external(d/'external/witness.sqlite')
    result.update(external_commits=len(rows),external_rows=rows,formal_budget=0,automatic_retry=False,off_guest_status='UNBOUND')
    document(d/'observed.json',result);return result

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
 O=parser.parse_args().output.resolve();O.mkdir(exist_ok=False)
 document(O/'preregistration.json',SPECS)
 original_normal=D/'qualification/normal'
 if O!=D/'qualification' and (original_normal/'observed.json').is_file():
    normal=original_normal;control=json.loads((normal/'observed.json').read_text())
 else:normal=O/'normal';control=run_sample(normal,'normal',{})
 assert (control['outcome'],control['entries'],control['returns'],control['verified_child_proofs'])==('COMPLETED_SOFTWARE_FIXTURE',1,1,2)
 previous={};log=(normal/'counter/protocol.jsonl').read_text().splitlines()
 for line in log:
    row=json.loads(line);key=row['kind']
    if key in ('READY','FINAL_CHECK'):previous[key]=row['ack']['fixture_child_proof']
 results=[]
 for id,name,mode,status,ent,ret,count in SPECS:
    d=O/name;r=run_sample(d,mode,previous)
    expected=dict(outcome=status,entries=ent,returns=ret,external_commits=count)
    passed=all(r[k]==v for k,v in expected.items()) and r['closed'] and r['formal_budget']==0
    if id=='P17':passed=passed and r['adjudication_denied']=='REMOTE_DENY:USED_REQUEST_ID'
    results.append(dict(id=id,name=name,expected=expected,observed=r,raw=str((d/'observed.json').relative_to(ROOT)),**{'pass':passed}))
    print(id,passed,r['outcome'],r['reason'],flush=True)
 document(O/'tests.json',{'cases':results,'normal':str((normal/'observed.json').relative_to(ROOT))})
 assert all(r['pass'] for r in results)
if __name__=='__main__':main()
