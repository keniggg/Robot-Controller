"""Synthesize the 06I review using independent component receipts."""
import csv
import hashlib
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def j(p):return json.loads((ROOT/p).read_bytes())
def h(p):return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def main():
    inputs=j('audit/input_identity.json')
    runtime=j('runtime_dependencies/summary.json')
    witness=j('off_guest_witness/deployment_status.json')
    proof=j('audit/certificate_binding.json')
    hist=inputs['historical_06H']
    no_model=j('mjb_zero_step_load/receipt.json')
    assert runtime['originals_compared']==19 and runtime['actual_worker_mapping_status']=='NOT_RUN' and runtime['actual_mj_step_calls']==0
    assert witness['local_fixture_cases']==witness['local_fixture_cases_meeting_expected_outcome']==39 and witness['authority_status']=='UNBOUND'
    assert hist['all_contexts_steps_lower_bound']==2 and hist['exact_count'] is None and no_model['counter_before'] is None
    cases=j('inputs/06H/fault_injection/handshake/qualified_cases.json')
    assert len({r['case'] for r in cases['rows']})==52
    gates=[
      ('01 MJB exact bytes','BLOCKED','覆盖范围内没有要求的原始 MJB。四份 06A 记录保存摘要。','补交原件与只读来源，逐字节复核。','mjb_recovery/final_receipt.json'),
      ('02 MJB zero-step load','NOT_RUN','P1 缺件。未运行反序列化测试，全进程入口计数器前后均无读数。','精确 MJB 到位后完成原库、独立进程及全入口覆盖审计。','mjb_zero_step_load/receipt.json'),
      ('03 Final ELF identities','PASS','两份签名内 ELF 逐字节匹配，直接 mj_step 调用点分别为 0 和 1。','通过范围限于文件身份、导入和静态调用点。','final_elf_preflight/file_identity.json'),
      ('04 Final state: 108 slots','NOT_RUN','864 字节冻结输入可核对，候选 MjData 未创建。','在各最终候选进程分别逐位读回时钟、八路参考、双指及 108 槽。','final_elf_preflight/receipt.json'),
      ('05 Same-state FCL: 85 pairs','NOT_RUN','签名距离表有 85 项，两个最终候选均无本次实测。','核对同一主状态 FCL 前后哈希，实测 85 对、碰撞数及净距。','same_state_fcl/receipt.json'),
      ('06 Worker dependencies','PARTIAL','19/19 源字节，两个受限制装载器各观察到 14/14 原生依赖。5 项 Python 仅核文件。','实际最终 worker 的映射及 Python 模块来源待核。','runtime_dependencies/summary.json'),
      ('07 A_R/32 floating-point','PARTIAL','归档终端证明与本机标量浮点探针吻合，32 叶、0 未决。','最终主进程需绑定同一 MJB、CPU/libm、初态及浮点环境。','audit/certificate_binding.json'),
      ('08 247 / 493 / 986','PASS','归档 CSV 文件、行数及标识复核。通过范围为冻结组合与证明来源。','最终运行身份仍取决于第 1–7 项。','audit/certificate_binding.json'),
      ('09 Production issuer','BLOCKED','独立授权公钥、指纹和审批人未登记。','由独立审批方提供公钥、独立指纹和用途。','trust_anchor/qualification_receipt.json'),
      ('10 Off-guest witness','BLOCKED','机外见证未部署验收；本地并发、持久化和回滚故障已测。','独立保管的持久台账、机外服务及 grant 后快照保护须部署验证。','off_guest_witness/deployment_status.json'),
      ('11 Parent-child handshake','PARTIAL','封存 06H 软件替身及当前源码次序可核对。','最终模型与真实依赖绑定后的握手未实测。','parent_child_handshake/summary.json'),
      ('12 Final deadline','PARTIAL','350 ms 同机单调时钟协议与有界退出策略有记录。','最终 ELF 实测缺失，普通 Linux 最后检查之后仍可能被抢占。','final_deadline/timing.json'),
      ('13 Single-use budget','PARTIAL','编译预算、候选签名、正式审批与持久预约分离；正式有效预算为零。','生产唯一预约需绑定机外台账及独立票据。','admission/positive_candidate_review.json'),
      ('14 Crash and no retry','PARTIAL','已核查替身故障回执和本地持久台账失联、竞争、过期及未知结果闭锁。','生产机外崩溃/快照证据待验。','trust_anchor/qualification_receipt.json'),
      ('15 Post-step audit','PARTIAL','冻结核验器覆盖前后状态、FCL、一步返回及停止锁存；无原生后继样本。','仅在将来另获许可后才可能取得真实首步后证据。','inputs/06H/independent_observer/verify.py')]
    with (ROOT/'admission/matrix.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['gate','status','evidence_scope','gap','evidence','evidence_sha256'])
        for row in gates:w.writerow([*row,h(row[-1])])
    counters=dict.fromkeys(['mj_step_calls','integrations','formal_trials','actuator_dispatches','hardware_connections',
                          'rgbd_exposures','yolo_forwards','method_B_motion','official_tickets_issued','official_tickets_consumed',
                          'xml_loads','xml_compiles','mjb_generated','mjb_model_loads','formal_native_workers'],0)
    out=dict(status='BLOCKED',effective_step_budget=0,application_issued=False,M0_M6='HOLD',
             expected_mjb_sha256=no_model['required_sha256'],candidate_release_sha256=inputs['release_sha256'],
             actual_this_round=counters,counter_scope='06I operations. No worker or model API executed. Full-process counter experiment was ineligible; no measured before/after samples.',
             historical_06H=hist,formal_issuer='UNBOUND',witness=witness['off_guest_witness_status'],
             final_worker_readbacks=0,final_native_pair_queries=0,collision_count_in_final_worker=None,
             certificate_counts=list(proof['counts'].values()),matrix_sha256=h('admission/matrix.csv'),
             disposition='Stop. No permission for a 2 ms step.',next_external_input='Original MJB bytes of the specified SHA-256 and their provenance. Production trust enrollment and off-guest witness are independent remaining conditions.')
    (ROOT/'admission/decision.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
    print('15 gates bound to individual evidence. Effective budget 0.')
if __name__=='__main__':main()
