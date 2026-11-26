"""Seal a read-only summary of the three declared cases; never launches tasks."""
import json
import sys
import time
from pathlib import Path

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out = C / 'batch_summary_r1375'
batch_ref = reference(C / 'complete_batch_plan_r1344/criteria.json')
batch = json.loads(checked_path(batch_ref).read_bytes())
source_ref = reference(C / 'source_manifest_r1341.json')
assert batch['source_manifest'] == source_ref
rows = []
for case_id, link_n, task_n, review_n, perf_n, cp_n in (
    ('A', 1346, 1348, 1349, 1351, 1352),
    ('B', 1354, 1356, 1357, 1359, 1360),
    ('C', 1362, 1364, 1365, 1367, 1368),
):
    declared = next(x for x in batch['cases'] if x['case_id'] == case_id)
    p = C / f'link_r{link_n}/experiments/gpu_render_task_r{task_n}/physics'
    refs = dict(review=reference(C / f'runtime_review_r{review_n}/results.json'),
                performance=reference(C / f'performance_r{perf_n}/results.json'),
                checkpoint=reference(C / f'checkpoint_r{cp_n}/PROGRESS.json'),
                worker=reference(p / 'worker_results.json'),
                planning_execution=reference(p / 'production_graph/planning_audit.json.execution'))
    review = json.loads(checked_path(refs['review']).read_bytes())
    cp = json.loads(checked_path(refs['checkpoint']).read_bytes())
    worker = json.loads(checked_path(refs['worker']).read_bytes())
    planning = json.loads(checked_path(refs['planning_execution']).read_bytes())
    assert review['source_manifest'] == source_ref and review['cleanup_complete'] is True
    assert review.get('review_error') is None and worker['finalization_complete'] is True
    assert cp['batch_plan'] == batch_ref and not cp['evidence_validation_errors']
    assert review['simulation_phase_success'] == cp['simulation_phase_success']
    state = unit_info(declared['task_unit'])
    assert state['MainPID'] == '0' and state['ActiveState'] == 'inactive', state
    passed = review['simulation_phase_success'] is True
    checks = review['checks']
    assert len(checks) == 29
    if passed:
        assert all(v is True for v in checks.values())
    world = review.get('world_closure') or {}
    gripper = (world.get('final_contact') or {}).get('gripper') or {}
    events = [json.loads(x) for x in (p / 'gpu_channel_events.jsonl').read_text().splitlines()]
    gpu_requests = sum(x.get('event') == 'request_published' for x in events)
    gpu_responses = sum(x.get('event') == 'response_consumed' for x in events)
    assert gpu_requests == gpu_responses
    rows.append(dict(case_id=case_id, scene_case=declared['scene_case'],
        only_new_factor=declared['only_new_factor'], run_id=worker['run_id'],
        simulation_phase_success=passed, classification=review['classification'],
        physical_steps=worker['total_physical_steps'], simulation_time_sec=cp['simulation_time_sec'],
        physics_wall_sec=worker['physics_wall_sec'],
        actual_actions=len(review.get('actions') or []), task_gpu_requests=gpu_requests,
        task_gpu_responses=gpu_responses, check_count=29,
        original_task_result=worker['original_task_result'],
        observation_motion_performed=planning.get('observation_motion_performed'),
        initial_planning_origin=planning.get('planning_origin'),
        left_force_n=gripper.get('left_object_normal_force_n'),
        right_force_n=gripper.get('right_object_normal_force_n'),
        measured_inner_gap_m=gripper.get('measured_inner_gap_m'),
        refs=refs, task_unit_final=state))

assert [x['simulation_phase_success'] for x in rows] == [True, True, False]
last = rows[-1]
assert last['original_task_result']['message'] == 'ACTUATION_PREFIX_REQUIRES_FAR_FIELD_OBSERVATION'
assert last['actual_actions'] == 0 and last['observation_motion_performed'] is False
p = C / 'link_r1362/experiments/gpu_render_task_r1364/physics/production_graph'
planning = json.loads((p / 'planning_audit.json.execution').read_bytes())
assert planning['outcome']['code'] == 'PLAN_READY'
assert planning['observe_return']['phase'] == 'initial_contact'
assert planning['observe_return']['trigger_code'] == ''
assert planning['selected']['final_geometry_gate']['ok'] is True
f = p / 'virtual_feedback.jsonl'
with f.open('rb') as handle:
    handle.seek(max(0, f.stat().st_size - 18000))
    feedback = [json.loads(x) for x in handle.read().splitlines()[1:]]
actual = [x for x in feedback if x.get('accepted') is True][-1]
assert actual['real_mj_step_calls'] == 14901
assert actual['actuation_status'] == 'PENDING:COMMAND_SYNCHRONIZED'
assert actual['command_stamp_ns'] is None

first_failure = dict(case_id='C', stage='original_start_before_execution',
    message=last['original_task_result']['message'], plan_id=planning['plan_id'],
    plan_phase=planning['observe_return']['phase'], planning_origin=planning['planning_origin'],
    current_contact_geometry_passed=True, visual_supplement_triggered=False,
    actual_feedback={k: actual[k] for k in ('stamp_ns', 'real_mj_step_calls', 'accepted', 'actuation_status', 'command_stamp_ns')},
    references=dict(planning=reference(p / 'planning_audit.json.execution'),
        virtual_feedback=reference(f), original_attempt=reference(p / 'original_attempt/events.jsonl'),
        virtual_execution=reference(p / 'virtual_execution/events.jsonl'),
        task_source=reference(W / 'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py'),
        runner_contract=reference(W / 'src/alicia_grasp_modes/src/alicia_grasp_modes/runner_contract.py')),
    cause='A legal initial contact plan meets pending actuation confirmation; the original start gate only admits a checked far-field observation prefix for bootstrap.',
    confirmation_gate_relaxed=False, network_or_motion_timeout=False,
    later_stages='not executed; missing downstream evidence is not independent failure attribution')

storage, binding = _storage(out, 'ssd')
out.mkdir()
write_new(out / 'BATCH_SUMMARY.json', dict(schema=1, created_utc_ns=time.time_ns(),
    batch_plan=batch_ref, source_manifest=source_ref, cases=rows, first_failure=first_failure,
    phase_pass_count=2, declared_cases=3, success_rate_inferred=False,
    accepted_scope='independent supplemental-view through actual bilateral loaded closure',
    production_success_claimed=False, hardware_connected=False, lift_tested=False,
    realtime_performance_accepted=False, automatic_retry=False,
    storage_binding=binding, summary_helper=reference(__file__)))
text = '''本批完整补视至受力闭合仿真已封口。\n\n| 对照 | 结果 | 实际物理步数 | 仿真时间 | 物理进程真实耗时 |\n|---|---|---:|---:|---:|\n'''
for row, label in zip(rows, ('原摆放', '目标 y 平移＋10 mm', '目标偏航＋10°')):
    outcome = '29/29 独立阶段验收通过' if row['simulation_phase_success'] else '启动前拒绝；未执行补视或接触运动'
    text += f"| {label} | {outcome} | {row['physical_steps']:,} | {row['simulation_time_sec']:.3f} s | {row['physics_wall_sec']:.3f} s |\n"
text += '''\nA/B 的实际补视到达、新 RGB-D、再配准、重规划、5 段实际动作、下降、双侧受力闭合和终止交接均有完整审计。C 未运动，不按其后续缺项推导多个独立失败。\n\n验收仅覆盖独立仿真补视至双侧受力闭合；原任务返回 False 及未通过的静态稳定性资格均保留。未测试抬升、真机或实时性能。轨迹记录不是视频，也不据三例推断总体成功率。每轮证据、SHA256、GPU 实际请求数和性能报告引用见 BATCH_SUMMARY.json。\n'''
(out / 'BATCH_SUMMARY.md').write_text(text, encoding='utf-8')
(out / 'C_FIRST_FAILURE.md').write_text('''偏航＋10°对照的首个拒绝发生在原任务启动前。\n\n感知/规划给出有效 initial_contact 计划，当前视图接触几何通过，未触发视觉补视；实际第14901步的执行器反馈仍为 PENDING:COMMAND_SYNCHRONIZED。grasp_task_node.py 的 start_cb 在待确认状态只接受 FAR_FIELD_OBSERVATION_PLAN，因此在 freeze/execute 前返回 ACTUATION_PREFIX_REQUIRES_FAR_FIELD_OBSERVATION。\n\n该结果暴露计划类型与动作确认前置条件之间的入口兼容边界。确认门控本身保留；这不是网络、补视运动或运动时限失败。A/B 因真实双侧视觉缺测已产生远场观察计划，故能完成原有限确认前缀。详细原件及源码引用、SHA256 见 BATCH_SUMMARY.json/first_failure。\n''', encoding='utf-8')
(out / 'NEXT_COMPARISON.md').write_text('''后续对照设计草案，尚未实现、冻结或运行。\n\n保持 C 的场景、故障、模型、速度和当前真实 PENDING 状态，只考察合法接触计划遇到待确认状态时的显式初始化观察交接。先生成独立且有来源绑定的初始化观察请求，通过原路径、碰撞与有限前缀检查，取得真实 CONFIRMED 后，再要求同目标新测量和重规划。\n\n先覆盖新鲜待确认接触计划、已确认接触计划、原双侧缺测补视、过期确认、故障、手动模式和无安全观察路径等正反例，再冻结最多一次 C 物理对照；失败不自动重试。不能把本错误伪装成视觉缺测，不能给接触计划免确认，也不能伪造 CONFIRMED。\n\n初始化动作本身不算视觉补视；若后续原算法仍选择直接接触，应记录为直接抓取控制，而不是第三个完整补视通过。所有生产源码与配置保持只读。\n''', encoding='utf-8')
storage.validate(out, expected=binding)
print(json.dumps(dict(output=str(out), cases=3, phase_pass_count=2,
    first_failure=first_failure['message'], physical_tasks_launched=0), ensure_ascii=False))
