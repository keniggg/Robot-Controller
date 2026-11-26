"""Join signed local and external receipts without backdating the external reservation."""
import csv,hashlib,json,sqlite3,sys
from pathlib import Path
from bound_supervisor import ROOT,P3
from persistent_ledger.transaction import reconcile,witness_events
from observer.protocol import verify_event,ZERO
D=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def get(p):return json.loads(p.read_bytes())
def main():
 normal=D/'qualification/normal';final=D/'qualification_final'
 evidence=get(final/'tests.json')
 assert len(evidence['cases'])==13 and all(x['pass'] and (ROOT/x['raw']).is_file() for x in evidence['cases'])
 r=get(normal/'external_reservation.json')
 history=[json.loads(l) for l in (normal/'integration.jsonl').read_text().splitlines()]
 local=witness_events(normal/'witness',r['trial_id'])
 rec=reconcile(normal/'ledger',normal/'witness',r['trial_id']);assert rec['kind']=='EXIT'
 sel=['IDENTITY_VERIFIED','EXTERNAL_CHALLENGE','EXTERNAL_BUDGET_RESERVED','REQUEST','BUDGET_RESERVED','PREPARED','PARENT_ACK',
    'FINAL_CHECK','GRANT','COUNTER_ARMED','NO_MODEL_FIXTURE_ENTRY_GATE','STEP_ENTRY','STEP_RETURN','STOP','FINAL_RECONCILIATION','COMPLETED','EXIT']
 signed={e['kind']:e for e in local}
 rows=[];first=history[0]['mono_ns']; prev=ZERO
 for e in local:
    verify_event(e,local[0]['public_key_hex'],e['sequence'],prev);prev=e['current_event_hash']
    a=e['payload']['external_binding']
    assert a['reservation_hash']==r['current_event_hash'] and a['reservation_sequence']==r['sequence'] and a['binding']['trial_id']==r['trial_id']
    assert a['binding']['process_identity']==r['process_identity'] and a['binding']['sdk_sha256']==r['sdk_sha256']
 for e in history:
    if e['kind'] not in sel:continue
    b=e['binding'];signed_e=signed.get(e['kind'],{})
    rows.append(dict(stage=e['kind'],monotonic_ns=e['mono_ns'],elapsed_ms=(e['mono_ns']-first)*1e-6,
      request_id=b['request_id'],trial_id=b['trial_id'],nonce=b['nonce'],build_id=b['build_id'],host_pid=b['process_identity']['host_pid'],
      process_start_ticks=b['process_identity']['start_ticks'],sdk_sha256=b['sdk_sha256'],external_sequence_known_at_event=e['external_sequence'],
      joined_external_sequence=r['sequence'],joined_external_hash=r['current_event_hash'],local_observer_sequence=signed_e.get('sequence'),local_event_hash=signed_e.get('current_event_hash')))
 assert [x['stage'] for x in rows]==sel
 with (D/'accepted_timeline.csv').open('x',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
 evidence.update(normal=str((normal/'observed.json').relative_to(ROOT)),first_harness_attempt=str((D/'qualification/initial_harness_status.json').relative_to(ROOT)),production='UNBOUND',
   external_witness='INDEPENDENT_PROCESS_WITNESS_TEST_ONLY',signed_local_events=len(local),signed_local_tip=prev,source_of_test_counts='signed STEP_ENTRY/STEP_RETURN; missing native exit remains null')
 (D/'tests.json').write_text(json.dumps(evidence,indent=2,ensure_ascii=False)+'\n')
 inputs=['parent_supervisor/supervisor.py','parent_supervisor/approval.py','parent_supervisor/identity.py','persistent_ledger/transaction.py','observer/service.py',
   'observer/protocol.py','counter_integration/native_counter.py','counter_integration/observe_inferior.py','counter_integration/counter_stream.py','counter_integration/edge_machine.py',
   'counter_integration/build/register_fixture','counter_integration/profile.json','handshake/child_final_check.py','tests/parent_cases.py','counter_integration/sdk_zero_only/receipt.json',
   'source/approval/integration.py','source/recipe.canonical','source/previous/BUILD_TOOLCHAIN_IDENTITY.json','source/previous/freeze_env/inputs/model.xml']
 frozen={s[66:]:s[:64] for s in (P3/'SHA256SUMS').read_text().splitlines()}
 identity=[]
 for name in inputs:
    p=P3/name;digest=sha(p);assert digest==frozen[name]
    identity.append({'path':str(p),'sha256':digest,'matched_03_manifest':True})
 (D/'used_parent_files.json').write_text(json.dumps(identity,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()
