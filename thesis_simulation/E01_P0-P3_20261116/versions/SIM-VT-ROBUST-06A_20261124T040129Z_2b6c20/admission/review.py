"""Assemble the signed-off research evidence for A–O. This evaluator has no motion entry point."""
import csv,hashlib,json,sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def j(p):return json.loads((R/p).read_bytes())
def sha(p):return hashlib.sha256((R/p).read_bytes()).hexdigest()
def success(directory,result):
    candidates=[p for p in R.glob(directory+'/'+result) if j(p.parent/'exit.json')['returncode']==0 and j(p)['status']=='PASS']
    if not candidates:raise ValueError('missing successful zero-motion process')
    return max(candidates,key=lambda p:p.stat().st_mtime_ns).relative_to(R)
def evaluate():
    local='local_safe_domain/local_safe_domain_certificate.json'
    stopped='reachable_sets/stop_reachable_set_certificate.json'
    route='bench_trajectory/bench_path_clearance_certificate.json'
    p='bench_trajectory/bench_path.npz'
    box=j(local);s=j(stopped);traj=j(route);path=j('bench_trajectory/bench_path_manifest.json')
    legacy=j('tests/legacy_replay/result.json');new=j('tests/current_local_cases/summary.json')
    start=success('admission/start_*','local_start.json');sample=success('controller_integration/static_*','result.json')
    index=j('controller_integration/preflight_index.json')
    assert str(sample)==index['latest_receipt']
    for file,h in {**index['evidence_sha256'],**index['source_files']}.items():assert sha(file)==h
    cap=j('tests/step0_capability.json');hold=j('tests/hold_protocol.json')
    assert cap['direct_write_and_step_withheld']==['missing_control_owner_capability']*2
    assert cap['terminal_owner_state']=='HOLDING' and cap['native_MjData_writes']==cap['physics_steps']==0
    assert hold['status']=='PASS' and hold['interval_attempt_after_fault']=='BLOCKED' and hold['shadow_reference_updates_after_freeze']==0
    snap=j(start);native=j(sample);cases=set(new['case_ids'])
    assert native['unowned_write_and_step_denials']==cap['direct_write_and_step_withheld']
    assert s['frozen_path']['sha256']==traj['path_npz_sha256']==snap['path_hash']==sha(p)==new['path_sha256']
    assert new['count']==new['passed'] and new['count']>=16
    assert snap['model_hash']==box['model_sha256'] and snap['scene_hash']==box['scene_sha256']
    assert snap['complete_pair_count']==85 and not snap['overlap_count'] and snap['steps']==0
    assert legacy['status']=='PASS' and [legacy[n] for n in ('owner_tests','pending_tests','measurement_tests')]==[36,5,9]
    sampling=j(sample.parent/'native_sample/fcl_00000000.json')
    assert len(sampling['rows'])==85 and native['control_writes' if 'control_writes' in native else 'ctrl_writes']==0
    watchdog=j('admission/watchdog_software_receipt.json')['tests']
    assert [r['status'] for r in watchdog]==['COMPLETED','FAULT','FAULT'] and all(r['retries']==0 for r in watchdog)
    rows=[]
    def add(c,k,state,reason,e):
        rows.append({'id':c,'gate':k,'status':state,'reason':reason,'evidence':str(e)})
    add('A','局部连续无碰撞域',box['status'],'八维闭域连续下界正，所有85对均覆盖。',local)
    add('B','运行参考完整覆盖',traj['nominal_continuous_reference'],'247个参考点和246个区间均在域内，实际状态归门C。',route)
    add('C','原生八路停止可达集',s['status'],'理想被动模型通过；原生软约束和2 ms离散步的累计剩余能量、实际停稳与保持上界待证明。',stopped)
    add('D','速度与加速度来源','PARTIAL','参考速度、加速度、加加速度有冻结依据，八轴实际全阶段加速度与停稳上界缺失。','reachable_sets/reachable_set_model.json')
    add('E','唯一八路参考所有者','PASS' if native['native_commits']==0 and 'identity_mismatch' in cases else 'BLOCKED','原模型写入函数绑定、试次与运行时身份检查及软件镜像预验；本轮无原生控制提交。',sample)
    add('F','八路同步冻结','PASS' if {'freeze_all_eight','fingers_fixed_stop'}<=cases else 'BLOCKED','六个臂轴与两滑轨共享参考、提交及冻结。','tests/current_local_cases/cases.csv')
    add('G','STOP锁存与旧命令失效','PASS' if {'fenced_old_command','one_inflight_publication'}<=cases else 'BLOCKED','源请求发布到消费的在途边界独立登记，已锁存的旧命令在软件回放中被拒。','tests/current_local_cases/summary.json')
    add('H','反馈与双时钟','PASS' if native['points']==1 else 'BLOCKED','零步边界已有真实同进程单调墙钟、采样步与仿真时间。动态响应延迟无观测。',sample.parent/'native_sample/boundary.jsonl')
    add('I','85对全配对','PASS' if native['observed_pairs']==85 else 'BLOCKED','原生静态FCL、同姿态/时钟配对回填及错步/缺对负对照。',sample.parent/'native_sample/fcl_00000000.json')
    add('J','故障后不可自动恢复','PASS' if new['passed']==new['count'] and 'position_drift_in_hold' in cases else 'BLOCKED','故障锁存；看门狗只终止其专属子进程，从未重跑。','tests/current_local_cases/cases.csv')
    add('K','隔离进程与独立MjData','PASS' if native['hardware']==native['ros']==native['physics_steps']==0 else 'BLOCKED','私有内核命名空间、无设备或运动节点；独立状态与测量副本。',sample.parent/'probe.json')
    add('L','模型、场景、路径及初态身份','PASS','固定同一模型/场景/轨迹；参考姿态作实测静态FCL。完整非零CTRL初态为离线定义，尚未实际恢复运行。',start)
    add('M','数据记录完整性','PASS' if native['required_pairs']==85 else 'BLOCKED','静态实测和规定软件回放覆盖字段通路。未发生动态试次，动态值无观测。',sample.parent/'native_sample/boundary.jsonl')
    add('N','可证明的首次积分预算','BLOCKED','没有原生停稳时间和累计缺陷上界，无法从246个名义区间导出包含制动和保持的正预算。','reachable_sets/native_error_budget_target.json')
    add('O','墙钟看门狗与异常退出','PARTIAL','真实独立软件进程覆核正常、异常与超时终止。物理试次的最坏响应和可批准墙钟预算仍空缺。','admission/watchdog_software_receipt.json')
    assert ''.join(x['id'] for x in rows)=='ABCDEFGHIJKLMNO'
    assert any(x['status']!='PASS' for x in rows)
    return dict(task='SIM-VT-ROBUST-06A',scope='local_stop_bench_only',phase_A='PARTIAL',phase_B='PREFLIGHT_COMPLETED_FIRST_INTEGRATION_BLOCKED',phase_C='NOT_STARTED',
       first_integration='BLOCKED',matrix=rows,scope_of_permission='user conditionally authorizes at most one isolated bench run when every prerequisite is satisfied',
       conditional_instruction_present=True,explicit_authorization=False,authorization_note='本轮条件授权存在；门 C、D、N、O 未全通过，未签发本次试次的执行许可。',trial_id=None,trial_id_instantiated=False,
       hashes=dict(model_hash=snap['model_hash'],scene_hash=snap['scene_hash'],path_hash=snap['path_hash'],source_state_hash=snap['source_state_hash']),
       evidence_digests={k:sha(v) for k,v in [('local_certificate',local),('stop_certificate',stopped),('path_certificate',route)]},
       local_start_evidence=str(start),native_sample_evidence=str(sample),
       geometric_candidate_intervals=path['rows']-1,geometric_reference_seconds=path['sim_reference_span_s'],
       max_steps=0,max_sim_time_s=0,wall_timeout_s=None,hold_time_limit_s=None,physical_settle_tolerance=None,
       data_budget_for_positive_trial_bytes=None,executed_steps=0,native_actuator_dispatches=0,actual_robot_motion=0,
       contact_carton=False,hardware=0,RGBD=0,YOLO=0,formal_trials=0,physical_groups_added=0,formal_method_B='NOT_STARTED',M0_M6='HOLD')
if __name__=='__main__':
 d=evaluate()
 if '--archive' in sys.argv:
    with (R/'admission/first_integration.json').open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False)
    with (R/'admission/首次积分准入矩阵.csv').open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=d['matrix'][0]);w.writeheader();w.writerows(d['matrix'])
 print(d['first_integration'],[(r['id'],r['status']) for r in d['matrix'] if r['status']!='PASS'])
