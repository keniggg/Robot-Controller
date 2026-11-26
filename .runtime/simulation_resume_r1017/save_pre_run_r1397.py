"""Current handoff before fresh common-source qualification and world run."""
import json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'checkpoint_r1397';assert not out.exists()
storage,binding=_storage(out,'ssd');out.mkdir()
refs={name:reference(C/path) for name,path in dict(
    candidate_checks='production_candidate_checks_r1383/results.json',
    mapped_handler_checks='mapped_handler_checks_r1385b/results.json',
    failed_initial_loader_checks='production_loader_checks_r1388/results.json',
    failed_probe_compatibility='production_loader_checks_r1399/results.json',
    failed_old_worker_fixture='production_loader_checks_r1402/results.json',
    source_manifest='source_manifest_r1403.json',timed_pause='deadline_r1405/request.json',
    baseline_A='runtime_review_r1349/results.json',baseline_B='runtime_review_r1357/results.json',
    previous_C='runtime_review_r1365/results.json',realtime='realtime_assessment_r1376/report/results.json').items()}
write_new(out/'PROGRESS.json',dict(schema=1,created_utc_ns=time.time_ns(),user_paused=False,
    automatic_resume=False,new_user_deadline='2026-11-13T20:42:49Z',timed_pause_request=refs['timed_pause'],
    references=refs,current_check_output=str(C/'production_loader_checks_r1404'),
    next_qualification=str(C/'production_candidate_requalification_r1400'),
    next_task=str(C/'link_r1392/experiments/production_full_chain_r1394/physics'),
    current_stage='common production candidate loading and consumer verification',
    current_candidate_world_run_executed=False,current_candidate_complete_phase_passed=False,
    previous_two_complete_phase_passes_are_historical=True,production_deployed=False,
    hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,storage_binding=binding))
(out/'PROGRESS.md').write_text('当前继续推进共用源码候选的完整补视至双侧受力闭合验证。\n\n'
    '此前 A、B 场景独立阶段通过仍作为历史对照。新候选尚未执行完整物理任务，不将旧通过归给本版。'
    '原真机源码、部署及硬件保持未操作。候选修复让接触段几何验证读取实际静止保持参考，保留路径、反馈和原检查。\n\n'
    '441 项候选定向检查和 9 项加强的 mapped handler 检查已通过。新接线的检查发现三类测试夹具问题：'
    '符号链接 mock 过宽、旧 pytest 无公开 MonkeyPatch、旧 worker AST 夹具漏已有默认参数；均单独保留失败、原字节与最小修正。'
    '当前 1404 运行 246 项检查和实际模块调用探针；通过后执行 7 项新来源资格，再只运行一个冻结 A 物理对照。\n\n'
    '北京时间 2026-11-14 04:42:49（UTC 2026-11-13 20:42:49）由 deadline_r1405 独立定时器保存并暂停，自动恢复关闭。'
    '常驻 Windows 查看器不关闭，不连接真机，不抬升。下一步及精确证据见 PROGRESS.json。\n',encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding);print(str(out/'PROGRESS.md'))
