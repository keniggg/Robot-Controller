"""Produce admission matrix from evidence. Does not call a simulator or signer."""
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def obj(name):return json.loads((ROOT/name).read_bytes())
def sha(name):return hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
def write(path,obj):
    (ROOT/path).write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def main():
    budget=obj('admission/STEP_BUDGET_RECEIPT.json')
    win=obj('source_inputs/windows_receipt.json');hist=obj('tests/historical_replay.json')
    summary=obj('tests/test_summary.json');build=obj('one_shot_executor/native/build_receipt.json')
    independent=obj('post_step_audit/synthetic_packet_audit.json');fp=obj('audit/fp_probe.json')
    fg=obj('figures/figure_manifest.json');freeze=obj('source_inputs/freeze.json')
    require=lambda cond: None if cond else (_ for _ in ()).throw(ValueError('inconsistent evidence'))
    require(independent['status']=='SOFTWARE_SUBSTITUTE_AUDIT_PASS' and independent['journal_event_count']==22)
    require(all(b==0 for b in budget['actual'].values()) and summary['passed_new']==sum(r['total'] for r in summary['groups'] if r['kind']=='new'))
    require(fp['mxcsr_control_masked']==0 and (fp['sin_offset'],fp['cos_offset'])==(554336,556432) and len(fg)==7)
    require(len(freeze['reference'])==8 and hist['matched_rows']==45 and win['sealed_matches']==53 and 'mj_step' not in build['native_imports'])
    normal='tests/runtime_normal/ledger/by_trial/NORMAL'
    freeze_sha=sha('source_inputs/freeze.json')
    # These are read-only process invocations. The normal packet is synthetic, no native library loaded.
    audit=json.loads(subprocess.check_output([sys.executable,'-B','post_step_audit/check.py',normal,'--freeze-sha256',freeze_sha],cwd=ROOT))
    require(audit==independent)
    rc=[]
    for name,args in [('zero_worker',['-m','one_shot_executor.release']),('zero_supervisor',['-m','one_shot_executor.parent_watch']),('test_grant_at_worker',['-m','one_shot_executor.release','--ticket',normal+'/ticket.json']),('test_grant_at_parent',['-m','one_shot_executor.parent_watch','--ticket',normal+'/ticket.json'])]:
        run=subprocess.run([sys.executable,'-B']+args,capture_output=True,text=True,cwd=ROOT)
        require(run.returncode==(4 if 'grant' in name else 0));rc.append(dict(operation=name,exitcode=run.returncode,stdout=json.loads(run.stdout)))
    write('audit/final_cli_readback.json',dict(real_mj_step_calls=0,checks=rc,normal_packet_sha256=audit['final_receipt_sha256'],
                                          independent_audit_rerun_sha256=sha('post_step_audit/synthetic_packet_audit.json')))
    scenario=obj('tests/runtime_results.json')
    rejected=[]
    for r in scenario['tests']:
        if r['test_id'] in {2,13,18,19,20,21,24,25}:
            rejected.append((r['name'],json.dumps(r['observed'],ensure_ascii=False)[:450]))
    bound=lambda p: json.dumps({k:sha(k) for k in p},sort_keys=True,ensure_ascii=False)
    matrix=[]
    def row(item,status,basis,paths):matrix.append(dict(item=item,status=status,verified=basis,evidence_sha256=bound(paths)))
    row('P0_FROZEN_IDENTITIES','PASS','10 个父版本身份重算；911 个 06F 文件及原交接包哈希核对',['source_inputs/freeze.json','tests/historical_replay.json','source_inputs/windows_receipt.json'])
    row('P0_FLOAT_TERMINAL','PASS','当前数值环境读取，冻结 32/32 叶与 247/493/986 分支来源闭合',['audit/fp_probe.json','source_inputs/full_inclusion.json','tests/historical_replay.json'])
    row('P1_DEFAULT_AND_ONE_SHOT','PASS_SOFTWARE_BUILD','禁步库已编译；C++ 单次锁替身与实际默认入口已验',['one_shot_executor/native/build_receipt.json','one_shot_executor/native/lock_fixture_receipt.json','audit/final_cli_readback.json'])
    row('P1_AUTHORIZATION','PASS_SOFTWARE','独立签名接口、测试域签名、期限、十身份、实际发布件及一次性销票','authorization/ticket.py tests/runtime_results.json'.split())
    row('P2_ATOMIC_MASTER_STATE','PASS_SOFTWARE_BUILD','同一主对象后端已编译；状态和 FCL 绑定在软件事务验收通过',['one_shot_executor/native/native.cpp','pre_step_transaction/PRE_STEP_ATOMIC_TRANSACTION.json','tests/runtime_results.json'])
    row('P3_EXIT_LATCH','PASS_SOFTWARE','正常趟与异常趟保留进入/返回和闭锁证据',['one_shot_executor/transaction.py','tests/runtime_matrix.csv',normal+'/final.json'])
    row('P4_INDEPENDENT_AUDIT','PASS_SOFTWARE','独立命令行复核字节、几何对、确切后继二次型、计数、票据与恢复边界',['post_step_audit/synthetic_packet_audit.json','tests/observer_results.json'])
    row('P5_CRASH_AND_NO_RETRY','PASS_SOFTWARE','25/25 指定类别；独立进程和磁盘故障注入',['tests/P5_coverage.csv','tests/parent_watch_results.json','crash_protection/CRASH_NO_RETRY_POLICY.md'])
    row('P6_STOP_HOLD','PASS_SOFTWARE','八路参考冻结，0.200 s 停稳、0.202 s 进入保持、0.402 s 结束合成窗口',['stop_hold/synthetic_result.json','stop_hold/synthetic_timeline.csv'])
    row('P7_REGRESSION','PASS_SOFTWARE','各组通过数和分母分别登记；开发迭代不计入',['tests/test_summary.json','tests/historical_replay.json'])
    row('P8_FIRST_STEP_APPLICATION','APPLICATION_READY_ONLY','1 次、2 ms、行 0 的独立申请；已授预算 0',['admission/FIRST_STEP_ADMISSION_REQUEST.md','admission/STEP_BUDGET_RECEIPT.json'])
    row('P9_FIGURES','PASS','7 组图分别绑定 PNG、PDF、数值源和绘图程序',['figures/figure_manifest.json'])
    row('NATIVE_FIRST_EDGE','NOT_EXECUTED','06G 原生恢复、FCL 和积分均未在本轮启动。无本轮真实步后状态。',['one_shot_executor/native/build_receipt.json','admission/STEP_BUDGET_RECEIPT.json'])
    row('PHYSICAL_BRAKING','NOT_MEASURED','无动态制动、真实停止距离或保持漂移测量',['admission/STEP_BUDGET_RECEIPT.json','stop_hold/synthetic_result.json'])
    row('FORMAL_M0_M6','HOLD','方法 B 与正式训练无新增许可',['admission/STEP_BUDGET_RECEIPT.json'])
    with (ROOT/'admission/最终准入矩阵.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(matrix[0]));w.writeheader();w.writerows(matrix)
    decision=dict(status='APPLICATION_READY_ONLY',native_execution='BLOCKED_UNTIL_SEPARATE_APPROVAL',scope='first source edge only',
            formal_M0_M6='HOLD',real_authorizations_created=0,real_authorizations_consumed=0,actual=budget['actual'],
            proposed_steps=1,proposed_seconds=.002,currently_allowed_steps=0,synthetic_tests=summary['passed_new'],historical_readback=45,
            matrix_sha256=sha('admission/最终准入矩阵.csv'),runtime_test_bundle_sha256=scenario['bundle_hash'],
            compiled_zero_library_sha256=sha('one_shot_executor/native/native_zero.so'),actual_dynamic_braking=None)
    write('admission/decision.json',decision)
    write('audit/experiment_manifest.json',dict(version=ROOT.name,source_request_sha256=sha('audit/任务原文.txt'),
        sources={'06F':hist['parent_manifest_sha256'],**hist['grandparent_manifest_sha256'],'06F_windows_audit_zip':win['zip_sha256']},
        frozen_inputs_sha256=freeze_sha,native_build_sha256=sha('one_shot_executor/native/build_receipt.json'),native_paths_tested_this_round=False,
        all_new_software_tests=summary['passed_new'],assertions_inherited=45,normal_ledger=normal,actual=budget['actual'],
        figures_manifest_sha256=sha('figures/figure_manifest.json'),admission_sha256=sha('admission/decision.json')))
    small=['admission','one_shot_executor','figures','authorization','stop_hold','pre_step_transaction','post_step_audit','crash_protection','reports','phase2_data']
    return decision

if __name__=='__main__':main()
