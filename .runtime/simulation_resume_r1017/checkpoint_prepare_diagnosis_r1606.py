"""Seal the finished diagnostic contrast and pending PREPARE investigation."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C / 'checkpoint_r1606'
D = W / '.runtime/simulation_resume_r1017/staging_resume_r1578'
review = C / 'runtime_review_r1600/results.json'
review_hash = hashlib.sha256(review.read_bytes()).hexdigest()
result = json.loads(review.read_bytes())
assert result['cleanup_complete'] and result['candidate_full_phase_passed'] is False
assert result['physical_steps'] == 48701 and result['closure_completed'] is False
assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused'] is False
source = C/'source_manifest_r1592.json'
assert reference(source)['sha256'] == '7419fbf38de0879b422c1f6624590b75e280691908356b497d7c211db969b77b'
units = {u: unit_info(u) for u in [BROKER, DISPATCH,
    'simulation-support-diagnostic-full-r1599.service',
    'simulation-render-data-r1598.service',
    'simulation-support-diagnostic-load-r1601.service']}
assert all(x.get('ActiveState') in ('inactive', 'failed') and x.get('MainPID') == '0'
           for x in units.values()), units
display = unit_info('simulation-resident-display-r1017.service')
assert display.get('ActiveState') == 'active'
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
O.mkdir()
write_new(O/'PROGRESS.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    previous=reference(C/'checkpoint_r1604/PROGRESS.json'),
    continuation=reference(C/'continue_r1578/authorization.json'),
    source_manifest=reference(source), storage_binding=binding,
    user_paused=False, new_user_deadline=None, full_task_result_pending=False,
    owned_units=units, resident_display=display, trial_review=reference(review),
    first_stopping_reason='PHYSICAL_TYPED_REJECTED: REFERENCE_PREPARE_NOT_STATIONARY',
    sufficient_rejection_predicate='pending_complete=false',
    first_failure_analysis=reference(D/'prepare_stationary_r1599/EVIDENCE.json'),
    independent_timing_analysis=reference(D/'prepare_stationary_diagnosis/FACTS.json'),
    completed_motion_actions=3, pregrasp_action_submitted=False,
    descent_action_submitted=False, closure_completed=False,
    physical_steps=result['physical_steps'], simulation_time_sec=result['simulation_time_sec'],
    physics_wall_sec=result['physics_wall_sec'], independent_phase_passed=False,
    resource_stage_outcome=result['resource_stage_outcome'],
    last_successful_phase_review=reference(C/'runtime_review_r1589/results.json'),
    diagnostic_component_result=reference(C/'support_diagnostic_component_r1588/results.json'),
    diagnostic_integration_result=reference(C/'support_diagnostic_checks_r1593/results.json'),
    production_transfer_status=reference(D/'production_transfer_status/CURRENT_STATUS.md'),
    next_work='Freeze and run finite actual-contract commit/delivery/PREPARE order reproduction before any further source correction or physical trial.',
    deterministic_reproduction_executed=False,
    production_edit_applied=False, source_modified_by_checkpoint=False,
    no_services_started=True, hardware_connected=False, lift_tested=False,
    helper=reference(__file__)))
(O/'PROGRESS.md').write_text(
    '1599诊断提速对照已结束，1600审核及所属任务/数据服务停止已完成；本次检查再次确认全部所属进程inactive或failed且PID0，常驻显示继续运行。\n\n'
    '本轮48701次真实mj_step，97.402秒仿真、404.942秒真实时间；前三段动作成功，在第4段预抓取提交前被REFERENCE_PREPARE_NOT_STATIONARY拒绝，未下降、未闭合。不是时间或存储预算耗尽。\n\n'
    '直接拒绝项为pending_complete=false：同word空闲写入已经提交，订阅缓存尚未收到对应新时间戳。真机驱动也有该一致性检查；尚未做固定顺序复现，不能直接声称历史真机根因或已修复。下一步只做有限复现并保留原检查。\n\n'
    '此前1583/1589已通过独立补视至受力闭合阶段；它使用1562来源，不能改写成1592全任务通过。诊断组件1588和12项集成1593通过，1599已实测7次记录约41–65ms；本轮提前停止不能据此宣称完整任务加速。\n\n'
    '当前继续工作、未暂停、无新截止。生产源码未修改，未连接真机，未测试抬升。\n', encoding='utf-8')
storage.validate(O, expected=binding)
assert hashlib.sha256(review.read_bytes()).hexdigest() == review_hash
Path('/tmp/simulation_current_checkpoint_path').write_text(str(O)+'\n')
print(json.dumps(dict(checkpoint=str(O), user_paused=False, active_owned_work=False,
    trial_review_sha256=review_hash), ensure_ascii=False))
