"""Save each actual trial outcome and the unchanged absolute pause deadline."""
import json,sys,time,subprocess
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info,BROKER,DISPATCH
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'checkpoint_r1421';assert not out.exists()
storage,binding=_storage(out,'ssd');out.mkdir()
cases=[]
for label,number,perf in [('A',1395,1396),('B',1415,1416)]:
    p=C/f'runtime_review_r{number}/results.json';d=json.loads(p.read_bytes())
    g=(d.get('world_closure') or {}).get('final_contact',{}).get('gripper',{})
    case=dict(case_id=label,review=reference(p),source_manifest=d['source_manifest'],
        simulation_phase_success=d['simulation_phase_success'],classification=d['classification'],
        check_count=len(d['checks']),all_checks_passed=bool(d['checks']) and all(d['checks'].values()),
        review_error=d.get('review_error'),reasons=d.get('reasons'),cleanup_complete=d['cleanup_complete'],
        physics_steps=d.get('physical_steps'),simulation_time_sec=d.get('simulation_time_sec'),
        physics_wall_sec=d.get('physics_wall_sec'),original_task_result=d.get('original_task_result'),
        left_force_n=g.get('left_object_normal_force_n'),right_force_n=g.get('right_object_normal_force_n'),
        measured_gap_m=g.get('measured_inner_gap_m'),confirmed_actions=len(d.get('actions',[])),
        performance=reference(C/f'performance_r{perf}/results.json'),
        actual_common_candidate_passed=d['checks'].get('actual_production_candidate_mapped_baseline_exercised') is True)
    if case['simulation_time_sec'] is not None and case['physics_wall_sec']:
        case['all_physics_real_time_factor']=case['simulation_time_sec']/case['physics_wall_sec']
    cases.append(case)
assert all(x['cleanup_complete'] for x in cases)
units={n:unit_info(n) for n in ['simulation-production-withheld-r1414.service',
    'simulation-render-data-r1413.service',BROKER,DISPATCH,'simulation-resident-display-r1017.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for n,v in units.items()
    if n!='simulation-resident-display-r1017.service')
timer=subprocess.run(['systemctl','--user','show','simulation-deadline-pause-r1418.timer',
    '-p','ActiveState','-p','NextElapseUSecRealtime'],capture_output=True,text=True,timeout=10)
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
source=C/'source_manifest_r1403.json';m=json.loads(source.read_bytes())
changed=[p for p,h in m['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
refs={k:reference(C/v) for k,v in dict(source_manifest='source_manifest_r1403.json',
    directed_checks='production_candidate_checks_r1383/results.json',mapped_handler_checks='mapped_handler_checks_r1385b/results.json',
    loader_checks='production_loader_checks_r1404/results.json',qualification='production_candidate_requalification_r1400/results.json',
    plan_A='production_full_chain_plan_r1406/criteria.json',plan_B='production_withheld_plan_r1410/criteria.json',
    prior_progress='checkpoint_r1407/PROGRESS.json',original_pause_request='deadline_r1405/request.json',
    active_timer_binding='deadline_r1418/binding.json',next_problem='checkpoint_r1407/evidence_summary.json').items()}
summary=dict(schema=1,at_utc_ns=time.time_ns(),cases=cases,
    both_independent_phases_passed=all(x['simulation_phase_success'] and x['all_checks_passed'] and x['review_error'] is None for x in cases),
    acceptance_scope='ordinary common-source candidate: supplemental motion, new perception, registration/replanning, pregrasp, approach and bilateral loaded closure; bounded no-lift terminal',
    original_production_source_modified=False,hardware_connected=False,lift_tested=False,lift_success=None,
    full_autonomous_grasp_success=False,real_time_performance_accepted=False,static_engineering_stability_passed=False,
    common_fix='read the actual completed stationary control reference for geometry validation; preserve retimed path accelerations and all source/feedback guards',
    same_source_both_cases=True,source_changed_since_manifest=changed,
    B_only_new_factor='target initial world-y translation +0.010m',
    checks_reexecuted_for_B=False,qualification_reexecuted_for_B=False,B_fresh_qualification_cases=0,B_retained_qualification_cases=7,
    next_unresolved_problem='case07 failed arrival identity before timeout; exact23 RGB-D/mask arrays absent; no evidence to relax identity/lease/time gates',
    references=refs,units_after=units,data_services_stopped=True,resident_display_retained=True,
    user_paused=control['user_paused'],automatic_resume=False,user_deadline_utc='2026-11-13T20:42:49Z',
    timed_pause_request=control.get('timed_pause_request'),timer_status=timer.stdout,storage_binding=binding)
write_new(out/'PROGRESS.json',summary)
lines=['共用源码候选实际完整链路结果。\n']
for x in cases:
    lines.append(f"{x['case_id']}：独立阶段通过={x['simulation_phase_success']}，{x['check_count']}项全部通过={x['all_checks_passed']}，真实mj_step={x['physics_steps']}，仿真秒={x['simulation_time_sec']}，物理主进程真实秒={x['physics_wall_sec']}。左右法向力={x['left_force_n']}/{x['right_force_n']}N，实测内开口={x['measured_gap_m']}m。\n")
lines += ['\n两例均实际调用普通共用源码候选，旧仿真AST替换关闭；B仅沿y平移10mm。各自运动、到位停止、新RGB-D、重规划、闭合和原终止消息均按实际证据审阅。未把历史A/B通过转记成本版结果。\n',
    '\n原真机入口/部署未修改，未连接硬件、未抬升。动态闭合阶段通过不等于静态工程稳定性、实时性能或真机成功；这些原失败/未验收状态保持。没有生成真实触觉。\n',
    '\n已封口本轮物理与数据服务，常驻Windows显示保留。原5小时绝对截止仍为北京时间2026-11-14 04:42:49；当前有效独立timer为simulation-deadline-pause-r1418.timer，原请求1405及自动恢复关闭保持。到期会再次保存最新恢复点并锁定暂停。\n',
    '\n后续未解问题：历史case07中到位请求均及时确认，但23帧外观身份未匹配。缺精确RGB-D/mask，不能归因为缓存或放宽门限。原回执、源SHA及有限诊断方案在checkpoint_r1407/NEXT.md和evidence_summary.json。\n']
(out/'PROGRESS.md').write_text(''.join(lines),encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding)
print(json.dumps(dict(progress=str(out/'PROGRESS.md'),both_phases_passed=summary['both_independent_phases_passed'],
    timer=timer.stdout,user_paused=summary['user_paused']),ensure_ascii=False))
