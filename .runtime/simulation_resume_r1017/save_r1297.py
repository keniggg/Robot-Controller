import json,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());P=C/'link_r1286/experiments/gpu_render_task_r1288/physics';out=C/'checkpoint_r1297'
review_ref=reference(C/'runtime_review_r1296/results.json');review=json.loads(checked_path(review_ref).read_bytes());worker_ref=reference(P/'worker_results.json');worker=json.loads(checked_path(worker_ref).read_bytes());marker=json.loads((P/'stepping_finished.json').read_bytes());round0=json.loads((P/'round_00/results.json').read_bytes());iso=json.loads((P/'isolation_result.json').read_bytes())
assert review['task_output']==str(P) and review['cleanup_complete']
assert marker['real_steps']==worker['total_physical_steps'] and marker['run_id']==worker['run_id']==round0['run_id']
assert review['source_manifest']==reference(C/'source_manifest_r1281.json') and iso['source_manifest_sha256']==review['source_manifest']['sha256']
for n in ['worker_results.json','stepping_finished.json','isolation_result.json']:
 r=review['evidence'][n];actual=reference(P/n);assert r['original_sha256']==actual['sha256']==r['snapshot']['sha256'];checked_path(r['snapshot'])
passed=bool(review.get('simulation_phase_success') is True and review.get('full_task_passed') is True and review.get('checks') and all(x is True for x in review['checks'].values()) and iso['passed'] and worker['finalization_complete'])
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());refs={k:reference(C/v) for k,v in {'plan':'runtime_plan_r1284/criteria.json','source_manifest':'source_manifest_r1281.json','R5_history':'render_activation_r1235/experiments/history/physics/history_results.json','windows_review':'windows_review_receipt_r1235/receipt.json','render_policy':'render_functional_policy_r1230/criteria.json','render_checks':'render_functional_checks_r1231/results.json','gripper_plan':'gripper_clock_plan_r1247/criteria.json','axis_handoff':'gripper_clock_plan_r1247/axis_handoff/criteria.json','gripper_checks':'gripper_clock_checks_r1248/results.json','endpoint_exit_plan':'endpoint_exit_plan_r1280/criteria.json','endpoint_exit_checks':'endpoint_exit_checks_r1282/results.json','finger_policy':'finger_policy_plan_r1262/criteria.json','finger_policy_checks':'finger_policy_checks_r1264b/results.json','physical_controls_plan':'finger_policy_controls_plan_r1265/criteria.json','physical_controls':'finger_policy_controls_r1266/results.json','finger_controls_sealing':'finger_policy_controls_r1266/sealing_receipt.json','finger_diagnostic_sealing':'finger_response_r1261/sealing_receipt.json','quiesce_checks_retained':'quiesce_idle_drain_checks_r1219b/results.json','arm_checks_retained':'arm_write_barrier_checks_r1207c/results.json','user_timed_pause':'deadline_r1236/request.json','timer_receipt':'deadline_r1236/timer_receipt.json'}.items()}
refs.update(review=review_ref,worker=worker_ref,audit_schema_plan=reference(C/'audit_schema_plan_r1295/criteria.json'),original_field_level_review=reference(C/'runtime_review_r1289/results.json'),performance=reference(C/'performance_r1291/results.json'))
s,b=_storage(out,'ssd');out.mkdir();notes=[]
for n in ['r1288_chain_review.md']:
 p=Path('/tmp')/n
 if p.exists():
  raw=p.read_bytes();(out/n).write_bytes(raw);assert (out/n).read_bytes()==raw;notes.append(reference(out/n))
record=dict(schema=1,at_utc_ns=time.time_ns(),user_paused=control['user_paused'],work_continues=not control['user_paused'],simulation_phase_success=passed,classification=review['classification'],hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,physical_steps=worker['total_physical_steps'],simulation_time_sec=round0['metrics']['simulated_sec'],physics_wall_sec=worker['physics_wall_sec'],original_task_result=worker.get('original_task_result'),failed_review_checks=[k for k,v in review['checks'].items() if v is not True],reasons=review['reasons'],cleanup_complete=True,user_pause_deadline=control.get('new_user_deadline'),refs=refs,notes=notes,retained_native_results_rewritten=False,selected_native_tests_reexecuted_with_gripper_checks=True,source_truth_to_algorithm=False,storage_binding=b)
write_new(out/'PROGRESS.json',record)
(out/'PROGRESS.md').write_text('R1288独立补视至受载闭合阶段：'+('通过' if passed else '未通过/证据不完整')+'。物理步数'+str(record['physical_steps'])+'，仿真时间'+str(record['simulation_time_sec'])+'秒，物理进程实际'+str(record['physics_wall_sec'])+'秒。\n\n原任务及逐项复核结果保留在PROGRESS.json。抬升和硬件未测试，实时性能另验。本轮数据服务已清理，常驻查看器保留；用户4小时保存暂停定时器仍按原截止执行，不自动恢复。\n',encoding='utf-8')
s.validate(out,expected=b);Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n');print(str(out))
