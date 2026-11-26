"""Save the explicit user pause during preparation; do not start any service."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_wire import atom
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W / '.runtime/simulation_resume_r1017'
out = C / 'pause_r1504'
assert not out.exists()
old = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert old['resume'] == reference(C / 'resume_r1499/authorization.json')
storage, binding = _storage(out, 'ssd')
out.mkdir()
write_new(out / 'previous_control.json', old)
write_new(out / 'request.json', dict(schema=1, user_request='先暂停',
    recorded_utc=datetime.now(timezone.utc).isoformat(), previous_control=reference(out / 'previous_control.json'),
    automatic_resume=False, helper=reference(__file__)))
atom(C / 'checkpoint/PAUSED.json', dict(user_paused=True, pause_request=reference(out / 'request.json'),
    resume=old['resume'], new_user_deadline=None, timed_pause_request=None, automatic_resume=False))
names = [BROKER, DISPATCH, 'simulation-arrival-capture-full-r1484.service',
    'simulation-render-data-r1483.service', 'simulation-arrival-capture-load-r1486.service',
    'simulation-rgb-valid-caller-full-r1510.service', 'simulation-render-data-r1509.service',
    'simulation-rgb-valid-caller-load-r1512.service']
units = {name: unit_info(name) for name in names}
inactive = all(v.get('ActiveState') not in ('active', 'activating', 'deactivating') for v in units.values())
source = C / 'source_manifest_r1471.json'
m = json.loads(source.read_bytes())
changed = [p for p, h in m['canonical_source_sha256'].items() if reference(p)['sha256'] != h]
stage = B / 'staging_resume_r1499'
files = [reference(p) for p in sorted(stage.rglob('*')) if p.is_file()]
helpers = [reference(B / name) for name in (
    'continue_candidate_validation_r1499.py', 'apply_perception_candidate_r1500.py',
    'check_perception_candidate_wiring_r1501.py')]
write_new(out / 'staging_snapshot.json', dict(schema=1, files=files, helpers=helpers,
    preparation_complete=False, independently_reviewed_and_applied=False,
    physical_steps=0, note='Subagents interrupted by explicit pause; drafts may be incomplete.'))
state = dict(schema=1, user_paused=True, automatic_resume=False, new_user_deadline=None,
    pause_request=reference(out / 'request.json'), latest_completed_progress=reference(C / 'checkpoint_r1498/PROGRESS.json'),
    active_source=reference(source), active_source_changed=changed,
    caller_candidate_applied_to_active_simulation=False, caller_candidate_applied_to_production=False,
    new_integration_checks_executed=False, new_physical_task_started=False,
    staged_files=reference(out / 'staging_snapshot.json'), units=units,
    owned_task_and_data_units_inactive=inactive,
    display=unit_info('simulation-resident-display-r1017.service'), resident_display_untouched=True,
    hardware_connected=False, lift_tested=False, storage_binding=binding,
    next_work=['Review and finish staged fixed-source perception caller selector.',
        'Apply only to isolated simulation and execute affected wiring/lifecycle checks.',
        'Freeze one complete-task comparison with unchanged observer, scene and physical parameters.',
        'Address observer burst queue pressure and CPU handoff performance in separate comparisons.'])
write_new(out / 'PROGRESS.json', state)
(out / 'PROGRESS.md').write_text(
    '按用户“先暂停”保存。子代理已中断，等待明确恢复，不自动继续。\n\n'
    '最新完整结果仍为1498：补视至双侧受力闭合原30项通过；两行RGB有效区域候选118项检查通过。\n\n'
    '本轮仅准备默认关闭的固定来源接线、应用/测试脚本和一次完整任务计划；尚未应用活动仿真源码，未启动新检查或物理任务。草稿可能不完整，恢复后先审阅。活动1471来源差异：'
    + json.dumps(changed, ensure_ascii=False) + '。\n\n'
    '新增只读分析：观察器每次调用会产生多条事件，8槽队列存在突发拥塞证据；纯mj_step只占上一轮任务约1.35%，控制交接和算法/感知CPU调度是下一性能对照重点。\n\n'
    '常驻显示保持原样。任务与数据服务已核对非活动：' + str(inactive) + '。\n', encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out) + '\n')
storage.validate(out, expected=binding)
print(json.dumps(dict(user_paused=True, progress=str(out / 'PROGRESS.md'),
    active_source_changed=changed, owned_task_and_data_units_inactive=inactive,
    staged_file_count=len(files), display_state=state['display'].get('ActiveState')), ensure_ascii=False))
if not inactive or changed:
    raise SystemExit(2)
