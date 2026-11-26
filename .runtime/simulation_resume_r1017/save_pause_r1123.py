import json,sys,time,datetime
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import unit_info,BROKER,DISPATCH
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'pause_r1123';s,b=_storage(o,'ssd');o.mkdir()
units={u:unit_info(u) for u in ['simulation-gpu-render-task-r1116.service','simulation-render-data-r1115.service',BROKER,DISPATCH,'simulation-resident-display-r1017.service']}
assert all(x.get('ActiveState') not in ('active','activating','deactivating') for u,x in units.items() if u!='simulation-resident-display-r1017.service')
old=C/'checkpoint/PAUSED.json';(o/'previous_pause.json').write_bytes(old.read_bytes())
P=C/'link_r1114/experiments/gpu_render_task_r1116/physics'
refs={n:reference(C/p) for n,p in [('strict_review','runtime_review_r1117/results.json'),('data_stop','stop_data_r1122/results.json'),('runtime_plan','runtime_plan_r1112/criteria.json'),('source_manifest','source_manifest_r1111.json'),('accepted_wait_checks','graph_wait_fixture_checks_r1121/results.json')]}
for name in ['r1116_arm_scope_review.md','r1116_arm_failure_analysis.md','graph_ipc_contract_source_review_r1107.md']:
 p=Path('/tmp')/name
 if p.exists():(o/name).write_bytes(p.read_bytes())
state=dict(user_paused=True,automatic_resume=False,paused_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),reason='用户要求：先暂停',new_user_deadline=None,progress_path=str(o/'PROGRESS.md'),references=refs,
 actual_physical_steps=53660,actual_simulation_time_sec=107.31999999993128,supplemental_actions=3,supplemental_actions_measured_terminal_passed=True,actual_pregrasp_motion_started=False,descent_tested=False,bilateral_closure_tested=False,lift_tested=False,simulation_phase_success=False,
 last_first_failure='CONTACT_PREGRASP_EXECUTION_REJECTED -> PHYSICAL_TYPED_REJECTED: REFERENCE_ARM_INVALID before pregrasp action',
 failure_location='virtual physical-reference hardware endpoint ARM after both COMMIT_SAME_WIRE receipts; exact rejected predicate not yet established',
 hypotheses_unproven='check whether optional same-wire SDK keepalive between COMMIT and ARM invalidates a frozen transaction proof; do not relax original ARM predicates',
 graph_wait_contract=dict(selected_rpc_real_sec=30.,selected_nonprogress_real_sec=32.,actual_runtime_calls_over_original3sec=0.,old_3sec_failure_not_reproduced_in_this_run=True,causal_fix_not_proven=True),
 finalization_complete=True,data_services_stopped=True,resident_viewer_untouched=True,units=units,storage_binding=b)
write_new(o/'PROGRESS.json',state)
(o/'PROGRESS.md').write_text('已按用户“先暂停”保存并暂停。\n\n最新实际任务R1116：53,660次真实mj_step，107.32秒仿真时间，三个补视动作均有实测到位与停止确认，补视后新RGB-D和原规划继续推进。预抓取执行前被原虚拟物理参考硬件端ARM拒绝：REFERENCE_ARM_INVALID。双端COMMIT_SAME_WIRE此前成功；确切失败谓词尚未定位，不将猜测写成原因。尚未执行实际预抓取、下降、双侧受力闭合或抬升，独立完整阶段未通过。\n\n本次30/32秒graph adapter有限功能等待契约通过121项相关隔离检查，但实际运行的默认预算RPC没有超过原3秒，不能认定它已因果修复R1101的3秒超时。原3秒失败与40帧传输封口失败均已保留。\n\nworld/sensor/graph已正常封口，数据服务已停止，常驻查看器保持原状。等待用户明确恢复。恢复后从本轮transaction receipts、physical_reference事件、SDK barrier与原ARM谓词做只读归因，再冻结有限对照；不重试旧会话，不删原检查，不调物理或速度。\n')
atom(old,dict(user_paused=True,automatic_resume=False,paused_utc=state['paused_utc'],reason=state['reason'],new_user_deadline=None,checkpoint=reference(o/'PROGRESS.json'),progress_path=str(o/'PROGRESS.md')))
write_new(C/'checkpoint/PROGRESS_R1123.json',dict(checkpoint=reference(o/'PROGRESS.json'),progress=reference(o/'PROGRESS.md')))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print(json.dumps(dict(paused=True,progress=str(o/'PROGRESS.md'),all_task_and_data_units_stopped=True,display=units['simulation-resident-display-r1017.service'].get('ActiveState')),ensure_ascii=False))
