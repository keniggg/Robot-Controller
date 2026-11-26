"""Rebuild the 06I handshake audit from sealed receipts. No worker imports or process launches."""
import csv
import hashlib
import json
from pathlib import Path

I=Path(__file__).resolve().parents[1]
H=I.parent/'SIM-VT-ROBUST-06H_20261124T113958Z_95ce06'
OUT=I/'parent_child_handshake'
D=I/'final_deadline'

def read(path):
    return json.loads(path.read_bytes())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def write(path, obj):
    path.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')

def csvout(path,rows):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def main():
    if not __debug__:
        raise RuntimeError('Run without optimization')
    manifest=H/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    assert sha(manifest)=='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a'
    members=read(manifest)['members']
    hsum={}
    for s in (H/'SHA256SUMS').read_text().splitlines():
        k,v=s.split(None,1)
        hsum[v.lstrip('*').removeprefix('./') if hasattr(v,'removeprefix') else v.lstrip('*').lstrip('./')]=k
    def checked(rel):
        p=H/rel
        assert sha(p)==hsum[rel],rel
        if rel in members:
            assert sha(p)==members[rel]
        return p
    audit=read(checked('fault_injection/handshake/qualified_cases.json'))
    cases=[]
    for r in audit['rows']:
        p=checked(r['evidence'])
        assert sha(p)==r['sha256'] and read(p)['passed'] and r['pass_at_target']
        old=r.get('early_block_evidence')
        cases.append(dict(case=r['case'],expected=r['expected'],observed=r['reason'],
             pass_at_target=r['pass_at_target'],initial_target_reached=r['initial_target_reached'],
             source=r['evidence'],sha256=r['sha256'],earlier_closed_source=old,
             earlier_closed_sha256=sha(checked(old)) if old else None))
    assert len(cases)==len({x['case'] for x in cases})==52
    csvout(OUT/'historical_cases.csv',cases)
    gate=read(checked('final_deadline/FINAL_DEADLINE_GATE.json'))
    w=checked(gate['provenance'])
    assert sha(w)==gate['source_sha256']
    witness=[json.loads(line) for line in w.read_bytes().splitlines()]
    stamps={}
    for e in witness:
        stamps.update({k:v for k,v in e['payload'].items() if k.endswith('_ns')})
    assert stamps==gate['times_ns']
    normal=checked('fault_injection/handshake/qualification_v2/normal.json'); nr=read(normal)['result']
    assert nr['mode']==gate['mode']=='SOFTWARE_SUBSTITUTE' and nr['child_exitcode']==0 and nr['grant_sent']
    assert nr['witness_result']['attestation']['claim']['events_sha256']==sha(w)
    folder='fault_injection/handshake/qualification_v2/normal/ledger/by_trial/'+nr['trial_id']+'/'
    consumed=checked(folder+'CONSUMED.json'); reserved=checked(folder+'BUDGET_RESERVED.json')
    assert read(consumed)['spent'] and read(reserved)['budget_after']==0
    src={
       'worker':'release_candidate/driver_worker.py','parent':'parent_child_handshake/supervisor.py',
       'wire':'parent_child_handshake/wire.py','native':'release_candidate/native/native.cpp',
       'channel':'release_candidate/native/channel.cpp','receipt':'release_candidate/native/receipt.cpp',
       'budget':'persistent_ledger/budget.py','store':'persistent_ledger/store.py','driver':'release_candidate/driver_native.py'}
    source_hashes={name:{'path':rel,'sha256':sha(checked(rel)),'signed_member':rel in members} for name,rel in src.items()}
    # Different event owners and raw clock fields are explicit. Unknown timestamps remain null.
    specs=[
        ('PREPARED','worker','37-52','prepared_ns','归档替身及独立见证同时绑定源状态与85对摘要'),
        ('PARENT_ACK','parent','95-105','parent_ack_ns','父生成 ACK，随后写见证及台账，再发 socket'),
        ('CONSUMED_PY_NATIVE','worker','107-110',None,'候选原生分支先落 Python 本地消费记录，随后进入 C++ 最终握手'),
        ('FINAL1','channel','23-35',None,'同一连接，PREPARED及票据摘要、父子 PID；替身只保留已完成握手的状态'),
        ('GRANT1','channel','36-50',None,'父回复后核对 PID、摘要、单调排他截止与UTC有效期'),
        ('NATIVE_EDGE_RESERVATION','receipt','183-199',None,'C++ 核对本地 CONSUMED 与见证后独占创建标记'),
        ('FSYNC','receipt','197-200',None,'C++ 同步标记文件和目录；归档替身没有这两次系统调用的单调时间'),
        ('BUDGET_RESERVED','receipt','199-200',None,'C++ 时间戳在两次 fsync 成功之后；历史替身仅有零余量回执'),
        ('FINAL_DEADLINE_CHECK','native','175-184','final_gate_ns','该列为替身 gate 时间；原生还有最后一次 MONOTONIC 采样及 UTC 检查'),
        ('NATIVE_ENTRY','native','183-190','step_enter_ns','该列为替身模拟入口；真实原生入口没有测量值'),
        ('RETURN','native','188-191','step_return_ns','归档替身标记'),
        ('STOP_LATCH','native','192-194','stop_latched_ns','归档替身标记')]
    rows=[]
    for stage,who,lines,key,note in specs:
        arch=stamps[key] if key else None
        rows.append(dict(stage=stage,owner=who,source=src[who],line_numbers=lines,
                         file_sha256=source_hashes[who]['sha256'],historical_software_monotonic_ns=arch,
                         since_software_prepared_ms=(arch-stamps['prepared_ns'])/1e6 if arch is not None else None,
                         actual_final_worker_monotonic_ns=None,notes=note))
    csvout(OUT/'events.csv',rows)
    z=stamps
    deadline=gate['deadline_mono_ns']
    assert deadline-z['prepared_ns']==350_000_000
    derived={key:(v-u)/1e6 for key,u,v in [
        ('prepared_to_parent_ack',z['prepared_ns'],z['parent_ack_ns']),
        ('prepared_to_fixture_entry',z['prepared_ns'],z['step_enter_ns']),
        ('fixture_final_gate_to_fixture_entry',z['final_gate_ns'],z['step_enter_ns']),
        ('remaining_at_fixture_entry',z['step_enter_ns'],deadline)]}
    assert derived['prepared_to_parent_ack']==gate['parent_ack_after_prepared_ms'] and derived['remaining_at_fixture_entry']==gate['entry_before_deadline_ms']
    write(D/'timing.json',dict(status='PARTIAL',clock_domain='06H normal software fixture, single host boot CLOCK_MONOTONIC',
        ticket_clock='CLOCK_REALTIME',historical_substitute=True,source=gate['provenance'],source_sha256=sha(w),
        normal_outcome_source=str(normal.relative_to(H)),normal_outcome_sha256=sha(normal),trial_id=nr['trial_id'],
        times_ns=z,deadline_mono_ns=deadline,derived_ms=derived,substitute_consumed_payload_mono_ns=read(consumed)['monotonic_ns'],
        consumption_stamp_semantics='written into the payload before its append+fsync; not an fsync completion clock',
        configured_ns={k:gate[k] for k in ['response_budget_ns','startup_budget_ns','exit_budget_ns','termination_grace_ns']},
        actual_final_worker_times_ns=None,actual_final_worker_latency_ms=None,actual_final_worker_mjb_binding=False,
        physical_time_advanced_in_06i_s=0,actual_native_step_calls_in_06i=0,worst_case_scheduler_bound=None,
        restriction='The native entry clock is sampled before compare_exchange_strong and edge.invoke. The scheduler can preempt between that last clock read and a real call. No Linux WCET is established.'))
    write(OUT/'source_identity.json',{'parent':H.name,'manifest_sha256':sha(manifest),'source_snapshot':source_hashes})
    write(OUT/'summary.json',dict(P6='PARTIAL',historical_substitute_handshake='PASS',new_software_trials=0,
        unique_cases=len(cases),first_batch=audit['first_run'],targeted_batch=audit['targeted_rerun'],
        earlier_closures_retained=audit['early_closed_count'],verified_receipt_files=len(cases)+audit['early_closed_count'],
        final_native_worker_launches=0,final_mjb_bound=False,actual_native_timing='NOT_MEASURED',
        production_crash_and_replay_closure='UNVERIFIED_WITHOUT_OFF_GUEST_DURABILITY',
        physical_steps=0,authorizations_consumed=0,permission='BLOCKED',
        earliest_entry_guard='release_candidate/driver_native.py:approved/NATIVE_ADMISSION_BLOCKED_XML_COMPILER_NO_QUALIFIED_MJB',
        event_table_sha256=sha(OUT/'events.csv'),timing_sha256=sha(D/'timing.json')))

if __name__=='__main__':main()
