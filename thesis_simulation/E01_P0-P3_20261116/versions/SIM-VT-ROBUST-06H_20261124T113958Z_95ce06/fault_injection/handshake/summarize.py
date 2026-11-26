"""Read preserved outcomes, retain early blocks and bind every active evidence row by SHA-256."""
import csv,json,hashlib
from pathlib import Path
D=Path(__file__).resolve().parent
H=D.parents[1]
def read(p):return json.loads(p.read_bytes())
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):
    with p.open('x') as f:json.dump(v,f,ensure_ascii=False,sort_keys=True,indent=2);f.write('\n')
def rel(p):return str(p.relative_to(H))

def main():
    main=D/'qualification_v2';extra=D/'qualification_v2_targeted'
    first=read(main/'summary.json');nexts=read(extra/'summary.json')
    prior=set(row['case'] for row in first['rows'] if not row['passed'])
    assert prior=={row['case'] for row in nexts['rows']} and nexts['passed']==nexts['total']==3
    rows=[]
    for status in first['rows']:
        c=status['case'];p=(extra if c in prior else main)/(c+'.json');r=read(p)
        assert r['passed']
        result=r.get('result') or r.get('replay') or r.get('retry') or r.get('challenger') or {}
        rows.append(dict(case=c,pass_at_target=True,initial_target_reached=status['passed'],expected=status['expected'],
                         evidence=rel(p),sha256=digest(p),reason=result.get('reason') or r['observed'],
                         child_exitcode=result.get('child_exitcode'),budget_reserved=result.get('budget_reserved'),
                         early_block_evidence=rel(main/(c+'.json')) if c in prior else None))
    save(D/'qualified_cases.json',dict(unique_target_cases=len(rows),first_run=dict(pass_at_target=first['passed'],total=first['total']),
        targeted_rerun=dict(pass_at_target=nexts['passed'],total=nexts['total']),early_closed_count=3,
        original_v1_correction='The v1 file-exists paths in four rollback fixtures did not interrogate the independent registry.',
        motion_or_simulation_in_this_suite=False,rows=rows))
    required=['prepared_no_ack','parent_refuses','parent_ack_delay','parent_ack_timeout','expire_after_verify','exact_expiry','expired',
              'state_changed','fcl_changed','queue_added','writer_lost','stop_preempts','old_ticket','duplicate_nonce','wrong_key','wrong_signature',
              'manifest_changed','elf_changed','mujoco_changed','libm_changed','cpu_changed','fp_changed','parent_disconnect','crash_before_parent_ack',
              'crash_after_reserve','crash_after_entry','crash_after_return','observer_disconnect','observer_signature_failure','ledger_write_error',
              'ledger_rollback','vm_snapshot_restore','second_call','automatic_restart','parent_competition']
    lookup={x['case']:x for x in rows}
    with (D/'required_35.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['requirement_number','exercised_case','expected','pass_at_target','evidence_path','sha256'])
        for i,c in enumerate(required,1):
            row=lookup[c];w.writerow([i,c,row['expected'],True,row['evidence'],row['sha256']])
    p=main/'normal/observer/witness/events.jsonl'
    events=[json.loads(l) for l in p.read_bytes().splitlines()]
    times={k:v for e in events for k,v in e['payload'].items() if k.endswith('_ns')}
    order=['prepared_ns','parent_ack_ns','ticket_verified_ns','final_gate_ns','step_enter_ns','step_return_ns','stop_latched_ns']
    assert list(sorted(times[k] for k in order))==[times[k] for k in order]
    receipt=read(main/'normal.json')['result']
    t={k:times[k] for k in order}
    save(H/'final_deadline/FINAL_DEADLINE_GATE.json',dict(mode='SOFTWARE_SUBSTITUTE',provenance=rel(p),source_sha256=digest(p),
         clock='single host boot CLOCK_MONOTONIC; ticket expiration CLOCK_REALTIME',times_ns=t,deadline_mono_ns=receipt['deadline_mono_ns'],
         exclusive_deadline=True,expiry_ns_utc=receipt['expires_at_ns'],parent_ack_after_prepared_ms=(t['parent_ack_ns']-t['prepared_ns'])/1e6,
         entry_before_deadline_ms=(receipt['deadline_mono_ns']-t['step_enter_ns'])/1e6,real_mj_step_calls_in_this_fixture=0,
         native_actual_deadline_bound_measured=False,linux_scheduler_wcet_verified=False,startup_budget_ns=3000000000,
         response_budget_ns=350000000,exit_budget_ns=1000000000,termination_grace_ns=100000000))
    print('rows',len(rows),'mandatory',len(required),'early',prior)
if __name__=='__main__':main()
