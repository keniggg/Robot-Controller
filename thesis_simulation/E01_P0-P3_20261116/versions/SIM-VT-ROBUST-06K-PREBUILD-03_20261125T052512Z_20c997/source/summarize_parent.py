import csv,json,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def doc(n):return json.loads((ROOT/n).read_bytes())
def new(n,x):
    with (ROOT/n).open('x',encoding='utf-8') as f:json.dump(x,f,ensure_ascii=False,indent=2);f.write('\n')
def table(n,rows):
    with (ROOT/n).open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
if __name__=='__main__':
    r=doc('tests/acceptance/0/parent_result.json')
    assert r['status']=='COMPLETED_SOFTWARE_FIXTURE' and r['counter_result']['child_proofs_verified']==2
    key=r['events'][0]['detail']
    new('parent_supervisor/PARENT_IDENTITY_BINDING.json',{'mode':'one native fixture','request':'06K-ba3d6e-build-01','parent':r['parent'],'child':r['child'],'tracer':key['tracer'],'signing_observer':r['observer'],
        'maps':key['maps'],'mxcsr':key['mxcsr'],'x87_control':key['fctrl'],'registered_sites':key['site_count'],'challenge':key['channel'],
        'pinned_fixture_elf':r['child']['exe_sha256'],'signed_child_checks':2,'new_model_identity':None})
    new('parent_supervisor/PARENT_SUPERVISOR_API.json',{'production':{'function':'parent_supervisor.approval.formal(receipt, trust_record, independently_confirmed_hash)','callable_from':'prebuild_final_gate.py','return':'review status, scopes, always DENY','worker':None},'fixture':{'class':'FixtureParent','backend':'native_counter.run_fixture(strict_child=True)','inputs':'pinned fixture profile, fixture only domain signature, expected host and input identities, trial, nonce, independent witness transaction','events':['READY','FINAL_CHECK','STEP_ENTRY','STEP_RETURN','FINAL','FAULT'],'formal_budget':0}})
    data=doc('tests/acceptance/results.json')['cases']
    table('parent_supervisor/PARENT_TEST_RESULTS.csv',data)
    table('handshake/HANDSHAKE_EVENT_TRACE.csv',[dict(seq=e['sequence'],monotonic_ns=e['monotonic_ns'],state=e['state'],trial_id=e['trial_id'],
         source='tests/acceptance/0/parent_result.json',clock='Linux CLOCK_MONOTONIC') for e in r['events']])
    new('handshake/HANDSHAKE_STATE_MACHINE.json',{'fixture_states':['INIT','IDENTITY_VERIFIED','BUDGET_RESERVED','PREPARED','PARENT_ACK','FINAL_CHECK','GRANT','COUNTER_ARMED','STEP_ENTRY','STEP_RETURN','COMPLETED','STOPPED','PERMANENTLY_CLOSED'],
        'actual_state_order':[e['state'] for e in r['events']],'completion':'STOPPED denotes verified child exit. Transaction COMPLETED/EXIT follows readback.',
        'failure':{'after_entry_without_return':'OUTCOME_UNKNOWN, permanently closed','other':'permanently closed; no retry'},
        'deadline_ns_after_ready':3000000000,'individual_child_token_max_age_ns':2000000000,'hard_realtime':False})
