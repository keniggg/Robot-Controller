"""Save verified caller wiring before the single complete-task comparison."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W / '.runtime/simulation_resume_r1017'
out = C / 'checkpoint_r1514'
assert not out.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
source = C / 'source_manifest_r1506.json'
m = json.loads(source.read_bytes())
assert all(reference(p)['sha256'] == h for p, h in m['canonical_source_sha256'].items())
checks = C / 'perception_candidate_wiring_checks_r1503/results.json'
d = json.loads(checks.read_bytes())
assert d['all_passed'] and d['exact_collected_test_coverage'] and d['collected'] == d['executed'] == 61
storage, binding = _storage(out, 'ssd')
out.mkdir()
write_new(out / 'PROGRESS.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    user_paused=False, user_resume=control['resume'], new_user_deadline=None,
    active_source=reference(source), source_changed=[], application=reference(C / 'perception_candidate_plan_r1500/criteria.json'),
    wiring_checks=reference(checks), wiring_collected=61, wiring_executed=61, wiring_wall_sec=d['wall_sec'],
    retained_caller_checks=reference(C / 'rgb_valid_caller_checks_r1497/results.json'), retained_caller_checks_reexecuted=False,
    candidate_applied_to_isolated_entry=True, candidate_complete_task_validated=False,
    latest_completed_task_review=reference(C / 'runtime_review_r1494/results.json'),
    production_modified=False, physical_task_entries_this_resume=0, hardware_connected=False, lift_tested=False,
    observer_and_cpu_allocation_unchanged=True,
    observer_cost_analysis=reference(B / 'staging_resume_r1499/observer_cost_audit/analysis.json'),
    codec_same_disk_rebind=reference(C / 'perception_candidate_plan_r1500/codec_storage_rebind.json'),
    next_work='finish and review one finite complete-task plan, qualify fresh CUDA/R5 handoff, evaluate actual freeze and complete closure chain',
    storage_binding=binding))
(out / 'PROGRESS.md').write_text(
    '已按用户恢复指令推进。两行RGB有效区域修复的固定来源接线已应用到隔离仿真入口，生产文件未改。\n\n'
    '新接线及受影响子进程检查实际收集并执行61项，全部通过，无失败/错误/跳过，用时%.3f秒。已通过的118项caller检查保留，不重复执行。\n\n'
    '实际子进程on/off均核对了源码、回调、观察器配置及父物理时钟；这是接线验证，还不是新候选的完整任务通过。\n\n'
    '本轮尚未启动新物理任务。下一步完成单次完整任务计划审阅，使用新CUDA/R5会话验证实际freeze及补视至闭合。观察器实现、CPU分配、速度和物理参数保持不变。\n\n'
    'SSD仍为同一已核验磁盘，仅挂载编号1434变为187；编码记录重新绑定当前挂载，编码代码/参数和旧证据均保留。无新的定时暂停截止。\n'
    % d['wall_sec'], encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out) + '\n')
storage.validate(out, expected=binding)
print(str(out / 'PROGRESS.md'))
