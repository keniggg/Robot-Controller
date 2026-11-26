"""Save a passed physical phase, diagnostic limitations, and caller candidate checks."""
import json,sys
from pathlib import Path
from datetime import datetime,timezone
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'checkpoint_r1498';assert not out.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert not control['user_paused']
assert control['resume']==reference(C/'resume_r1449/authorization.json')
review=json.loads((C/'runtime_review_r1494/results.json').read_bytes())
checks=json.loads((C/'rgb_valid_caller_checks_r1497/results.json').read_bytes())
component=json.loads((C/'arrival_pure_extract_r1492/results.json').read_bytes())
assert review['simulation_phase_success'] and review['original30_checks_passed'] and review['cleanup_complete']
assert review['protected_original_refs_unchanged'] and not review['diagnostic_dataset_accepted']
assert checks['all_passed'] and checks['exact_collected_test_coverage'] and checks['executed']==checks['collected']
assert component['complete_component_execution'] and component['executed_cases']==4
source=C/'source_manifest_r1471.json';m=json.loads(source.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
storage,binding=_storage(out,'ssd');out.mkdir()
refs={k:reference(C/v) for k,v in dict(resume='resume_r1449/authorization.json',active_source='source_manifest_r1471.json',
    task_plan='arrival_capture_full_plan_r1480/criteria.json',original_review='runtime_review_r1485/results.json',
    review_correction='arrival_review_metadata_correction_r1493/criteria.json',passed_phase_review='runtime_review_r1494/results.json',
    actual_input_component_plan='arrival_pure_extract_plan_r1490/criteria.json',actual_input_component_results='arrival_pure_extract_r1492/results.json',
    caller_candidate_plan='rgb_valid_caller_plan_r1495/criteria.json',caller_candidate_source='source_manifest_r1496.json',
    caller_candidate_checks='rgb_valid_caller_checks_r1497/results.json',previous_failed_trial='runtime_review_r1465/results.json',
    prior_successes='checkpoint_r1421/PROGRESS.json').items()}
contacts=review['world_closure']['final_contact']['gripper']
state=dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),user_paused=False,new_user_deadline=None,
    references=refs,physical_trial_entries_this_resume=2,latest_simulation_phase_passed=True,
    original30_checks_passed=True,physical_steps=review['physical_steps'],simulation_time_sec=review['simulation_time_sec'],
    physics_wall_sec=review['physics_wall_sec'],closure_completed=True,
    left_normal_force_n=contacts['left_object_normal_force_n'],right_normal_force_n=contacts['right_object_normal_force_n'],
    measured_inner_gap_m=contacts['measured_inner_gap_m'],lift_tested=False,hardware_connected=False,
    original_production_task_success_claimed=False,real_time_performance_accepted=False,
    latest_diagnostic_dataset_complete=False,diagnostic_dropped_records=48,diagnostic_durable_records=70,
    paired_freeze_inputs_preserved=2,component_cases=4,caller_candidate_checks_passed=checks['executed'],
    caller_candidate_applied_to_active_simulation=False,caller_candidate_applied_to_production=False,
    source_bug='caller passes optional RGB valid mask None to strict measured-face extractor; outer optional catch hides invalid-input reason',
    verified_component_change='only None becomes full boolean RGB domain; same two captured inputs change original rejection to measured-face return',
    remaining_work=['bind the checked caller candidate through a default-off isolated perception source selector',
        'one finite complete-task comparison of the selected candidate, including actual source lifetime/ownership/deadlines',
        'verify cross-view appearance fallback separately; measured face availability is not identity acceptance',
        'diagnostic queue overflow remains; do not label the full recorder dataset complete',
        'real-time performance and hardware acceptance remain separate'],
    owned_latest_trial_cleanup_complete=True,resident_display_untouched=review['resident_display_untouched'],
    no_automatic_retry=True,storage_binding=binding,helper=reference(__file__))
write_new(out/'PROGRESS.json',state)
text=('新增一次补视至双侧受力闭合的完整独立MuJoCo阶段记录，原30项物理/链路检查全部通过；未抬升，不是真机或实时验收。\n\n'
    f"实际 {review['physical_steps']} 次mj_step，{review['simulation_time_sec']:.3f}秒源时间，{review['physics_wall_sec']:.3f}秒真实任务时间；左右法向力 {contacts['left_object_normal_force_n']:.6f}/{contacts['right_object_normal_force_n']:.6f}N，夹爪内距 {contacts['measured_inner_gap_m']*1000:.3f}mm。\n\n"
    '原1485审核因为遗留30项计数与已冻结总31项（30物理+1诊断）不一致，未完成手指策略复核；原结果保留。1493声明仅修正该元数据计数，1494只读重审原始证据并通过30项，未重跑物理、改变门限或覆盖旧记录。\n\n'
    '观察器整集仍不完整：70条保存、48条队列溢出丢弃。两次关键freeze输入及原异常已完整保存并逐字节核验。它们原rgb_valid均为None，原面提取拒绝source_inputs_invalid；仅None归一化为全幅bool后，两条原输入都返回测量面（1892/2065个平面点），深度和原0.002m门限不变。四项纯计算对照不冒充完整freeze/所有权/时效或跨视角身份验收。\n\n'
    f"完整caller的两行候选通过 {checks['executed']} 项实际收集并执行的隔离检查，包含原4测试文件与5项新正负例；生产及活动SV源码未应用该候选。当前活动来源仍1471；1496是候选测试来源。\n\n"
    '下一步接入默认关闭的独立感知候选来源，再做有限完整任务对照，核对实际freeze所有权/源时效及后续身份路径。当前运行已经封口、相关任务/CUDA/render/load服务停止，常驻显示保留；用户未要求暂停，无新定时截止，不自动重试失败会话。\n')
(out/'PROGRESS.md').write_text(text,encoding='utf-8');Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding);print(str(out/'PROGRESS.md'))
