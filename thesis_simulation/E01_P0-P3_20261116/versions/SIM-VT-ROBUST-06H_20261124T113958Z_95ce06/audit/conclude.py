"""Create scope-specific receipts plus the admission matrix from signer, ELF and incident evidence."""
import csv
import json
from pathlib import Path
from p0 import ROOT,sha,read,check,put
def main():
    obj=lambda p:read(ROOT/p)
    w=obj('audit/windows_input_receipt.json');incident=obj('atomic_preflight/qualification_receipt.json')
    m=obj('release_candidate/RELEASE_CANDIDATE_MANIFEST.json');review=obj('trust_anchor/EXTERNAL_RELEASE_REVIEW.json')
    check(review['prechecked_sha256']==sha(ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'),'signature review')
    h=obj('fault_injection/handshake/qualified_cases.json');deadline=obj('final_deadline/FINAL_DEADLINE_GATE.json')
    check(h['unique_target_cases']==52 and h['early_closed_count']==3 and len(review['negative_controls'])==4,'software evidence')
    zero={'authorized_primary_mj_step_calls':0,'primary_integrations':0,'primary_simulation_time_advance_ns':0,
        'formal_physical_trials':0,'actuator_dispatches':0,'real_hardware_connections':0,'rgbd_exposures':0,'yolo_forwards':0,
        'method_B_motion':0,'formal_authorizations_issued':0,'formal_authorizations_consumed':0,'corrected_final_ELF_model_loads':0}
    check(incident['proven_implicit_compiler_step_calls']==2 and not incident['all_process_zero_mj_step'],'incident')
    put(ROOT/'admission/ZERO_BUDGET_RECEIPT.json',dict(effective_budget=0,application_actual=zero,all_contexts_mj_step_minimum=2,
        exact_all_process_mj_step_count=None,global_entry_instrumentation=False,compiler_validation_calls_proven=2,
        temporary_states=2,dt_seconds_each=0.002,whole_session_zero_step='FAIL',formal_primary_state_steps=0,
        raw_scope_correction_path='atomic_preflight/qualification_receipt.json',scope_correction_sha256=sha(ROOT/'atomic_preflight/qualification_receipt.json')))
    matrix=[
        ('PARENT_06G_WINDOWS','PASS','193份父证据逐字节匹配，Windows确认APPLICATION_READY_ONLY','audit/windows_input_receipt.json'),
        ('FROZEN_IDENTITIES','PASS','10项身份、32叶及247/493/986条证书','audit/input_identity.json'),
        ('MULTI_BUILD_ELF','PASS','最终ELF的直接调用点分别为0、1，已去除XML模型编译入口','trust_anchor/EXTERNAL_RELEASE_REVIEW.json'),
        ('PARENT_ACK_AND_ENTRY','PASS_SOFTWARE','52类目标分支均留证，原生通道与Python编码互操作8/8','fault_injection/native_wire/results.json'),
        ('DEADLINE','PASS_SOFTWARE','350 ms排他截止；普通Linux最坏时限和真实提交耗时待测','final_deadline/FINAL_DEADLINE_GATE.json'),
        ('ONE_SHOT_LEDGER','PASS_SOFTWARE','同一执行边的重启、竞争和已登记回滚故障均拒绝','fault_injection/handshake/qualified_cases.json'),
        ('OFF_GUEST_NONROLLBACK','BLOCKED','同机独立见证已测，尚缺虚拟机外持久见证和运行实例隔离','crash_protection/CRASH_NO_RETRY_AUDIT.md'),
        ('SIGNED_RELEASE_CANDIDATE','PASS','独立进程审核及签署候选清单，签名用途限候选发布','trust_anchor/EXTERNAL_RELEASE_REVIEW.json'),
        ('LIVE_SOFTWARE_OBSERVER','PASS_SOFTWARE','见证事件、内核退出证据、108槽与85对独立复算','fault_injection/trust/results.json'),
        ('NATIVE_AUTHORITY_AND_WITNESS','BLOCKED','生产授权根、生产见证及本次执行票均未绑定','trust_anchor/TRUST_ANCHOR_AUDIT.md'),
        ('FAULT_OBLIGATIONS','PASS_SOFTWARE','35项逐项对应证据；3例首次提前闭锁保留','fault_injection/handshake/required_35.csv'),
        ('HISTORICAL_TESTS','PASS','06G 153项复跑；06F 20项重新计算、25项封存回放','fault_injection/history.json'),
        ('XML_BUILD_PRIMARY_RESTORE_FCL','OBSERVED','两个先期构建各核对108槽与85对；适用对象为先期ELF','atomic_preflight/one_shot_static/receipt.json'),
        ('GLOBAL_ZERO_INTEGRATION','FAIL','两次成功XML编译各触发临时MjData验证积分，精确全局次数未测','atomic_preflight/qualification_receipt.json'),
        ('FINAL_MODEL_PREFLIGHT','BLOCKED','已知冻结MJB摘要，未定位相应字节。最终ELF原生预检未执行','atomic_preflight/qualification_receipt.json'),
        ('FIRST_STEP','BLOCKED','当前正式预算0、实发授权0、主台架0步','admission/ZERO_BUDGET_RECEIPT.json')]
    with (ROOT/'admission/最终准入矩阵.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f);writer.writerow(['item','status','evidence_scope','file','sha256'])
        for *data,p in matrix:writer.writerow(data+[p,sha(ROOT/p)])
    put(ROOT/'admission/decision.json',dict(status='BLOCKED',effective_steps=0,M0_M6='HOLD',next_step_approved=False,
        release_manifest_sha256=review['prechecked_sha256'],scope_correction=incident['reason_codes'],actual=zero,
        total_mj_step_lower_bound=incident['total_real_mj_step_calls_lower_bound'],application_status='WITHHELD',
        real_authority_status='UNBOUND',os_deadline_guarantee=False,matrix_sha256=sha(ROOT/'admission/最终准入矩阵.csv'),
        uploaded_windows_input_sha256=w['sha256']))
if __name__=='__main__':main()
