"""Seal finished trial1554 status without changing its evidence or pause state."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C / 'checkpoint_r1560'
review = C / 'runtime_review_r1555/results.json'
assert reference(review)['sha256'] == '66282122d316385a44057d9b8e64c220921a86aa5745f6859a8230fdbb93043b'
result = json.loads(review.read_bytes())
assert result['cleanup_complete'] and result['candidate_full_phase_passed'] is False
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
units = {u: unit_info(u) for u in [BROKER, DISPATCH,
    'simulation-thread-switch-full-r1554.service', 'simulation-render-data-r1553.service',
    'simulation-thread-switch-load-r1556.service']}
assert all(x.get('ActiveState') not in ('active', 'activating', 'deactivating') for x in units.values()), units
failure = C / 'link_r1552/experiments/thread_switch_full_r1554/physics/production_graph/completion_source_poll/000004.json'
assert reference(failure)['sha256'] == '947e2cad22b60b9d908d425f82c05a0e0eb7c2bfc3229e3a7a742223d568dde5'
O.mkdir()
write_new(O / 'PROGRESS.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    previous=reference(C/'checkpoint_r1558/PROGRESS.json'), continuation=reference(C/'continue_r1539/authorization.json'),
    source_manifest=reference(C/'source_manifest_r1521.json'), storage_binding=binding,
    user_paused=False, new_user_deadline=None, full_task_result_pending=False, owned_units=units,
    resident_display=unit_info('simulation-resident-display-r1017.service'), trial_review=reference(review),
    first_stopping_failure=reference(failure), first_stopping_reason='SIM_COMPLETION_SOURCE_CLOCK_MAPPING_CHANGED',
    completed_motion_actions=5, descent_action_succeeded=True, closure_completed=False,
    physical_steps=result['physical_steps'], independent_phase_passed=False,
    observer_evidence_independent_problem=dict(durable_records=86,dropped_records=24),
    measured_comparison=reference(C/'performance_comparison_r1557/results.json'),
    prior_successful_phase_reviews=[reference(C/'runtime_review_r1518/results.json'),reference(C/'runtime_review_r1531/results.json')],
    next_work='Deterministic transport clock-publication race reproduction and bounded staged correction; preserve source thresholds.',
    observer32_adopted=False, buffered_reader_adopted=False, source_modified=False,
    no_services_started=True, hardware_connected=False, lift_tested=False, helper=reference(__file__)))
(O/'PROGRESS.md').write_text('1554已完成并封口，5段运动均成功，下降后的完成确认因SIM_COMPLETION_SOURCE_CLOCK_MAPPING_CHANGED停止，未闭合。实际等待0.3205秒，未耗尽0.5源时间截止或30秒真实时间看门狗。另有86条保存/24条丢弃的独立取证问题。\n\n此前1510、1530已完成独立补视至双侧受力闭合；历史结论保留。当前继续工作，未暂停、无新截止。所有1554任务及数据服务已退出，保留常驻显示。下一步仅验证时钟交接修复，源门限不变。\n',encoding='utf-8')
storage.validate(O, expected=binding)
Path('/tmp/simulation_current_checkpoint_path').write_text(str(O)+'\n')
print(json.dumps(dict(checkpoint=str(O), user_paused=False, active_owned_work=False)))
