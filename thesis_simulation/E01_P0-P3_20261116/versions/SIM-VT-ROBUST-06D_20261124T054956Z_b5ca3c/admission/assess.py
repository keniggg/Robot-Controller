"""Decide 14 obligations from signed parent and current receipts, using the finite horizon only where named."""
from pathlib import Path
import sys,json
from collections import Counter
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import *
base=get(ROOT/'audit/baseline.json')
g=base['geometry_binding']
term_file='terminal_sets/terminal_set_certificate.json'
c= get(ROOT/term_file)
owner=get(ROOT/'prefix_coverage/owner_replay.json')
pol=get(ROOT/'settling_criteria/policy.json')
cv=get(ROOT/'prefix_coverage/coverage.json')
en=get(ROOT/'admission/finite_energy_certificate.json')
wc=get(ROOT/'wallclock_monitor/receipt.json')
geom='audit/baseline.json'
ext='nonlinear_invariance/extended_graph.json'
egen=get(ROOT/ext)
win='prefix_coverage/finite_predicate_certificate.json'
data=get(ROOT/win)
assert cv['frozen_candidate']['certificate']==sha(ROOT/term_file)
for k,v in c['evidence_sha256'].items():assert sha(ROOT/k)==v
for k,h in c['identity'].items():assert g[k]==h and owner['bindings'][k]==h
assert sha(ROOT/'settling_criteria/policy.json')==data['rule_hash']==c['policy_sha256']
parent=rows(verified('C','admission/准入矩阵.csv'))
prefix=rows(ROOT/'prefix_coverage/247_prefixes.csv');branches=rows(ROOT/'prefix_coverage/493_branches.csv')
contexts=rows(ROOT/'prefix_coverage/timing_subcases.csv')
assert {int(r['prefix']) for r in prefix}==set(range(247)) and len(prefix)==247
assert {int(r['branch_index']) for r in branches}==set(range(493)) and len(branches)==493
assert {(int(r['branch_index']),int(r['freeze_native_offset'])) for r in contexts}=={(i,j) for i in range(493) for j in (0,1)} and len(contexts)==986
raw=[json.loads(t) for t in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_text().splitlines()]
assert [(int(r['branch_index']),int(r['freeze_native_offset'])) for r in contexts]==[(r['branch_index'],r['freeze_native_offset']) for r in raw]
assert data['all_pass'] and data['timing_subcases']==986 and get(ROOT/'prefix_coverage/bound_feedback_replay.json')['all_results_byte_equivalent']
with np.load(ROOT/'admission/finite_energy_bounds.npz',allow_pickle=False) as a:
    cum=a['cumulative_upper_J']
    assert cum.shape==(247,448) and np.isfinite(cum).all() and np.all(np.diff(cum,axis=1)>=0)
    ez=[float(cum[r['last_reference_row'],r['diagnostic_end_boundary']]) for r in raw]
    overall=float(cum.max())
assert overall==en['extended_energy_J'] and max(ez)<=overall and en['remaining_conditional_J']>0
assert all(r['model_horizon_last_boundary']>=r['diagnostic_end_boundary'] for r in raw)
assert all(r['original_hold_wholly_in_candidate']=='True' and r['diagnostic_pass']=='True' for r in contexts)
assert all(float(r['min_clearance_certified_m'])==g['continuous_lower_m'] for r in contexts)
assert c['full_native_invariance_proved'] is False and wc['operational_worst_wall_s'] is None
assert cv['full_stop_hold_prefixes']==cv['full_stop_hold_branches']==0
def pass_or(x):return 'PASS' if x else 'BLOCKED'
out=[]
def item(i,title,status,note,fn):
    path=ROOT/fn
    assert path.is_file() and status in ('PASS','PARTIAL','BLOCKED')
    out.append(dict(id=i,obligation=title,status=status,scope_and_result=note,file=fn,sha256=sha(path)))
for r in parent[:4]:
    file=verified('C',r['file'])
    assert r['status']=='PASS' and sha(file)==r['sha256']
    item(r['id'],r['requirement'],'PASS','06C原证逐字节重验。'+r['evidence'],'../'+names['C']+'/'+r['file'])
item('E','运行与冻结后的有限传播',pass_or(egen['ref_rows']==247 and cv['latest_diagnostic_s']<=.894),'所有在途时序均覆盖至登记保持末端，额外核对到最后参考行后的第447边界。',ext)
item('F','有限窗口累计正能量缺陷',pass_or(overall==en['extended_energy_J'] and max(ez)<=overall),'从共同起点累计，逐支检查到保持末端；在完整有限图上的最大上界为12.702482 µJ。','admission/finite_energy_certificate.json')
item('G','停止至保持结束的几何包含',pass_or(g['unresolved']==0 and g['interval_pairs']==85 and cv['finite_terminal_holds_branches']==493),'逐边位置包络处于85对连续证书的局部域，净距下界43.488100 mm。','prefix_coverage/timing_subcases.csv')
item('H','研究仿真诊断的有限停稳时间',pass_or(data['all_pass'] and cv['latest_diagnostic_s']==.402),'冻结后0.402 s完成驻留和保持。适用于数学时钟和限定的研究阈值。',win)
item('I','终端全集合非线性正不变性',pass_or(c['full_native_invariance_proved']),'原生全域余项上界未知；8个实数区间均未闭合。',term_file)
item('J','247个前缀的完整覆盖','PARTIAL' if cv['finite_terminal_holds_prefixes']==247 else 'BLOCKED','有限诊断247/247；包含终端不变性要求的完整覆盖0/247。','prefix_coverage/247_prefixes.csv')
item('K','493个停止分支的完整覆盖','PARTIAL' if cv['finite_terminal_holds_branches']==493 else 'BLOCKED','有限诊断493/493；含终端不变性的完整覆盖0/493。','prefix_coverage/493_branches.csv')
item('L','八路参考统一STOP/HOLD',pass_or(owner['all_finite_diagnostic']==986 and get(ROOT/'tests/final_review_receipt.json')['passed']==6),'原所有者锁存、撤销旧票据、八路冻结，独立入口拒绝无证书的完成请求。','tests/final_review_receipt.json')
item('M','模型、场景及所有者身份',pass_or(owner['bindings']['source_state_hash']==g['source_state_hash']),'核验原模型、场景、参考、平衡、初态、安全域、控制器源码、配对名单及终端文件。','prefix_coverage/owner_replay.json')
exitchecks=get(ROOT/'wallclock_monitor/exit_paths.json')
assert all(x['confirmed_exit'] for x in wc['observed_cases']) and all(x['verdict']=='FAULT' for x in exitchecks['cases'])
item('N','墙钟期限和异常退出','PARTIAL','本机实测及故障退出验证通过；普通主机调度与持久写盘的最坏期限未知。','wallclock_monitor/receipt.json')
assert len(out)==14 and ''.join(r['id'] for r in out)=='ABCDEFGHIJKLMN'
table('admission/准入矩阵.csv',out)
counts=Counter(r['status'] for r in out)
actions=dict(mujoco_integrations=0,formal_physical_trials=0,actuator_dispatches=0,hardware_connections=0,ros_motion=0,RGBD_exposures=0,YOLO_forwards=0,scene_rendering=0,carton_robot_contact_trials=0,finger_closure_trials=0,method_B_motion=0,model_training=0)
put('admission/首次积分预算.json',dict(budget_steps=0,spent_steps=0,authorization=False,reason='I unresolved; J/K conditional; N no worst wall bound; new authorization required',M0_M6='HOLD'))
put('admission/decision.json',dict(result='FIRST_INTEGRATION_BLOCKED',matrix_counts=dict(counts),matrix_sha256=sha(ROOT/'admission/准入矩阵.csv'),native_integrator_budget=0,physical_admission=False,
     diagnostic_scope='after last accepted reference freeze; archived plus detached mathematical boundary graph, single configuration',finite_prefixes=cv['diagnostic_pass_prefixes'],finite_branches=cv['diagnostic_pass_branches'],inflight_subcases=len(contexts),complete_prefixes=cv['full_stop_hold_prefixes'],complete_branches=cv['full_stop_hold_branches'],
     max_diagnostic_end_sim_s=cv['latest_diagnostic_s'],max_entry_sim_s=cv['latest_finite_entry_if_present_s'],maximum_energy_bound_at_986_actual_diagnostic_end_J=max(ez),maximum_energy_bound_selected_graph_J=overall,limits={'unknown_global_quadratic_remainder':True,'unresolved_real_cells':c['remaining_unproven_real_cells'],'host_worst_wall_s':None},
     source_bindings=c['identity'],actual_actions=actions,formal_M0_M6='HOLD',research_only=True))
print(counts,'energy through diagnostic end (J)',max(ez))
