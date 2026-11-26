"""Finish the explicit pause; retain the verified resident display relay."""
import json,os,sys,time
from pathlib import Path
from datetime import datetime,timezone
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.gpu_session_service import unit_info
from simulation_validation.gpu_wire import atom
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'pause_r1448';request=reference(out/'request.json')
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] and control['manual_pause_request']==request
storage,binding=_storage(out/'final-validation-unused','ssd')
units=json.loads((out/'owned_units.json').read_bytes())['units']
assert all(unit_info(u).get('ActiveState') not in ('active','activating','deactivating') for u in units)
jobs=[];display=[]
for p in Path('/proc').iterdir():
    if not p.name.isdigit() or int(p.name)==os.getpid():continue
    try:
        args=[x.decode(errors='replace') for x in (p/'cmdline').read_bytes().split(b'\0') if x]
        if not args or Path(args[0]).name not in ('python3','bwrap'):continue
        if not any(str(C) in x for x in args):continue
        if 'simulation_validation.display_service' in args:display.append(dict(pid=int(p.name),role='display_service'));continue
        if ('simulation_validation.display_relay' in args and '--ready' in args
            and args[args.index('--ready')+1]==str(C/'resume_r1422/display_service/ready.json')
            and '--port' in args and args[args.index('--port')+1]=='8766'):
            display.append(dict(pid=int(p.name),role='owned_resident_display_relay'));continue
        jobs.append(dict(pid=int(p.name),argv=args))
    except OSError:continue
write_new(out/'owned_process_review.json',dict(active_task_processes=jobs,retained_display_processes=display,
    initial_observation=reference(out/'owned_process_observation.json'),initial_classification_corrected='display_relay/bwrap belongs to retained resident viewer; no stop controls issued'))
assert not jobs,jobs
refs={k:reference(C/v) for k,v in dict(previous_complete_phases='checkpoint_r1421/PROGRESS.json',resume='resume_r1422/authorization.json',
    diagnostic_checks='arrival_diagnostic_checks_r1428/results.json',observer_checks='arrival_capture_checks_r1440/results.json',
    hardlink_checks='sensor_storage_checks_r1425/results.json',hardlink_benchmark='sensor_storage_benchmark_r1426/results.json',
    codec_plan='sensor_codec_plan_r1443/criteria.json',codec_source='source_manifest_r1444.json',
    codec_checks='sensor_codec_checks_r1445/results.json',codec_benchmark='sensor_codec_benchmark_r1446/results.json').items()}
m=json.loads((C/'source_manifest_r1444.json').read_bytes())
changed=[p for p,h in m['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
b=json.loads((C/'sensor_codec_benchmark_r1446/results.json').read_bytes())
h=json.loads((C/'sensor_storage_benchmark_r1426/results.json').read_bytes())
draft=W/'.runtime/simulation_resume_r1017/staging_resume_r1422/codec_trial_proposal'
extra=[reference(draft/n) for n in ['DRAFT_PREPARATION.json','STRUCTURAL_AND_GATE_RECEIPT.json'] if (draft/n).exists()]
state=dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),user_paused=True,automatic_resume=False,
    manual_pause_request=request,new_user_deadline=None,timed_pause_request=None,references=refs,
    current_source_manifest=refs['codec_source'],source_changed=changed,actual_world_tasks_started_this_resume=0,
    prior_A_B_phase_passes_preserved_under_actual_source1403=True,
    diagnostic_candidate_cases=20,diagnostic_candidate_all_passed=True,diagnostic_candidate_applied=False,
    observer_component_cases=12,observer_component_passed=11,observer_component_failed=1,observer_applied=False,
    observer_failure='positive fixture overflowed bounded8 queue:3preamble+8frame; originalcalls unchanged; correction only drafted',
    hardlink_integrity_passed=h['integrity_passed'],hardlink_total_wall_ratio=h['eligible_median_total_wall_ratio'],
    hardlink_performance_passed=False,hardlink_world_not_started=True,
    codec_cases=200,codec_cases_all_passed=True,codec_integrity_passed=b['integrity_passed'],
    codec_total_wall_ratio=b['total_median_wall_ratio'],codec_npz_bytes_ratio=b['median_npz_bytes_ratio'],
    codec_speed_passed=b['performance_improvement_passed'],codec_relative_disk_gate_passed=b['disk_budget_passed'],
    codec_world_not_started=True,relative_disk_gate_is_experiment_tradeoff_not_production_safety_gate=True,
    codec_draft_receipts=extra,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
    owned_task_and_data_units_inactive=True,units=units,resident_display=unit_info('simulation-resident-display-r1017.service'),
    resident_display_retained=True,storage_binding=binding)
write_new(out/'PROGRESS.json',state)
(out/'PROGRESS.md').write_text('已按用户“先暂停”保存并锁定暂停，自动恢复关闭；当前没有新增截止。\n\n'
    '本轮没有启动新的世界物理任务。之前source1403下A/B各29/29的补视至受力闭合记录保留，不转记给本轮存储候选。未连接真机、未抬升，实时性能和静态工程稳定性仍不算通过。\n\n'
    '本轮结果：诊断分类候选20/20配对通过，仅区分无proposal与真实错绑，未部署/未重现缺失23帧。到位输入观察器12例实际11过1失败，正例夹具对有限队列调度的假设导致incomplete；修正稿未应用/重跑，观察器未接入物理。\n\n'
    '硬链接存储候选158项与16变体数据完整性通过，但总记录耗时比1.752，性能门槛失败；1430任务未启动。\n\n'
    'level1无损压缩候选200项与16变体数据校验通过，总记录耗时比0.828（约降低17.2%），NPZ字节比2.039（约增加103.9%）。不满足本轮<=1.50相对空间门槛，1450任务未启动。该门槛是本轮存储资源取舍，不是原算法或真机安全门限。\n\n'
    '当前SV为source_manifest_r1444的默认关闭候选，只有显式来源清单选择才启用codec，旧硬链接选择器在1444中移除。生产源码未改。后续应保留当前失败结果，评估实际SSD余量和单任务空间后另行冻结有限方案；不能将旧门槛失败改为通过、不能复用失败会话。\n\n'
    '所有本轮物理/数据任务与辅助测试进程均已结束；常驻显示及其隔离relay保留，未控制Windows或硬件进程。路径、SHA、数值和恢复位置见PROGRESS.json。等待用户明确恢复。\n',encoding='utf-8')
atom(C/'checkpoint/PAUSED.json',dict(control,checkpoint=reference(out/'PROGRESS.json'),progress_path=str(out/'PROGRESS.md')))
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding)
print(json.dumps(dict(paused=True,progress=str(out/'PROGRESS.md'),owned_jobs_stopped=True,
    display=state['resident_display'].get('ActiveState'),source_changed=changed),ensure_ascii=False))
