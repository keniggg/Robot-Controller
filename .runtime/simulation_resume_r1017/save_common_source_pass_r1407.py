"""Seal the actual common-source full supplemental-to-loaded-closure result."""
import json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info,BROKER,DISPATCH
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'checkpoint_r1407';assert not out.exists()
review_path=C/'runtime_review_r1395/results.json';r=json.loads(review_path.read_bytes())
assert r['simulation_phase_success'] is True and len(r['checks'])==29 and all(r['checks'].values())
assert r['cleanup_complete'] is True and r.get('review_error') is None
source=C/'source_manifest_r1403.json';m=json.loads(source.read_bytes())
assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
units={n:unit_info(n) for n in ['simulation-production-full-chain-r1394.service',
    'simulation-render-data-r1393.service',BROKER,DISPATCH,'simulation-resident-display-r1017.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for n,v in units.items()
    if n!='simulation-resident-display-r1017.service')
storage,binding=_storage(out,'ssd');out.mkdir()
refs={name:reference(C/path) for name,path in dict(review='runtime_review_r1395/results.json',
    source_manifest='source_manifest_r1403.json',plan='production_full_chain_plan_r1406/criteria.json',
    runtime_plan='production_full_chain_plan_r1406/runtime_criteria.json',checks='production_loader_checks_r1404/results.json',
    fresh_qualification='production_candidate_requalification_r1400/results.json',performance='performance_r1396/results.json',
    timed_pause='deadline_r1405/request.json').items()}
notes=B/'staging/next_production_repair_r1394';saved=[]
for name in ['NEXT.md','evidence_summary.json','extract_evidence.py']:
    p=notes/name;dest=out/name;dest.write_bytes(p.read_bytes());assert reference(dest)['sha256']==reference(p)['sha256']
    saved.append(dict(original=reference(p),saved=reference(dest)))
final=r['world_closure']['final_contact']['gripper']
worker=json.loads((C/'link_r1392/experiments/production_full_chain_r1394/physics/worker_results.json').read_bytes())
finger_error=worker['rounds'][0]['stability_measurements']['max_finger_error_m']
summary=dict(schema=1,created_utc_ns=time.time_ns(),references=refs,
    simulation_phase_success=True,phase_scope='supplemental view through independent bilateral loaded closure; no lift',
    actual_common_production_candidate_exercised=True,check_count=29,all_checks_passed=True,
    real_mj_step_calls=r['physical_steps'],simulation_time_sec=r['simulation_time_sec'],
    physics_wall_sec=r['physics_wall_sec'],all_physics_real_time_factor=r['simulation_time_sec']/r['physics_wall_sec'],
    successful_confirmed_actions=len(r['actions']),left_force_n=final['left_object_normal_force_n'],
    right_force_n=final['right_object_normal_force_n'],measured_gap_m=final['measured_inner_gap_m'],
    original_production_result=r['original_task_result'],stability_qualified=worker['stability_qualified'],
    max_finger_error_m=finger_error,strict_static_engineering_passed=False,
    strict_static_engineering_result_not_overridden=True,real_time_performance_accepted=False,
    lift_tested=False,lift_success=None,hardware_connected=False,production_deployed=False,
    next_problem='historical case07 arrival identity rejection before measurement timeout; exact23frame arrays missing; no unsupported gate relaxation',
    next_problem_evidence=saved,next_validation='one separately frozen B placement with the same ordinary candidate/source1403 and retained qualification1400',
    timed_pause_deadline_utc='2026-11-13T20:42:49Z',automatic_resume=False,user_paused=False,
    data_services_stopped=True,resident_display_retained=True,units=units,storage_binding=binding)
write_new(out/'PROGRESS.json',summary)
text=('共用源码候选的完整补视至双侧受力闭合阶段已通过 29/29 项验收。\n\n'
    f"本轮真实 mj_step {r['physical_steps']:,} 次，仿真 {r['simulation_time_sec']:.3f} 秒，物理主进程真实耗时 {r['physics_wall_sec']:.3f} 秒。"
    f"5 段动作均实测完成；双指法向力 {final['left_object_normal_force_n']:.6f}/{final['right_object_normal_force_n']:.6f} N，实际内开口 {final['measured_inner_gap_m']*1000:.3f} mm。\n\n"
    '本次实际加载普通生产候选两模块，旧 AST 替换关闭。geometry_baseline 实际调用 physical/wire 各一次，原返回值及轨迹/样本/时戳保持，29项审阅绑定实际记录。'
    '这为从仿真专项修复整理为共用源码补丁提供了完整运动证据。生产目录和部署未修改、未连接真机，不推断硬件成功。\n\n'
    f"阶段止于不抬升闭合边界，原生产 success=false 与原消息保持。静态工程稳定性仍为 false；最大单指跟踪误差 {finger_error*1000:.3f} mm，不能将动态闭合测量通过写成静态工程或实时性能通过。\n\n"
    '本轮246项加载/消费者检查和7项新来源预测资格通过；441旧候选定向检查、9项 mapped handler 也各自保留来源。准备阶段的夹具/审阅格式错误已单独保存，不改为算法失败。\n\n'
    '当前物理及数据服务封口，常驻显示保留。下一项有限验证为同一修复源码的 B 摆放对照；不重复源码未变的回归和资格，不自动重试失败会话。'
    '北京时间2026-11-14 04:42:49保存并暂停的绝对期限保持，自动恢复关闭。\n\n'
    '以往case07更早失败点为23帧外观身份拒绝，不是接收请求超时；精确RGB-D/mask未保存，原因与有限诊断方案见同目录NEXT.md和evidence_summary.json，暂不放宽身份/期限检查。\n')
(out/'PROGRESS.md').write_text(text,encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding);print(str(out/'PROGRESS.md'))
