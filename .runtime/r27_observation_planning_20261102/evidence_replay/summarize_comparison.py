"""Summarize sealed audits and independent offline FK diagnostics."""
from pathlib import Path
import json, hashlib, collections
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
O=B/'maintenance/r27_observation_planning_20261102/evidence_compare'
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
prior=B/'maintenance/r26_restart_20261102/observation_failure_comparison_r1/comparison.json'
records=[]
for row in json.loads(prior.read_text())['comparisons']:
    p=Path(row['audit']['path']);a=json.loads(p.read_text());assert sha(p)==p.stem
    fd=a.get('observation_failure_diagnostics')
    fk=(fd['joint_space_fk_search']['audit'] if fd else a['selected']['observation_view']['proposal_search'])
    search=(fd if fd else a['selected'])['observation_orientation_search']
    directions=[]
    for d in fk['directions']:
        checks=d.get('endpoint_checks',{})
        directions.append(dict(gap_index=d['gap_index'],phase=d['search_phase'],numerical_seed=d['numerical_seed_kind'],
            elapsed_sec=d.get('elapsed_sec'),iterations=d.get('iterations'),accepted=d['accepted'],reason=d.get('reason'),
            failed_endpoint_gates=[k for k,v in checks.items() if isinstance(v,dict) and v.get('ok') is False],
            support_lower_bound_m=checks.get('conditional_endpoint_support',{}).get('minimum_support_clearance_lower_bound_m'),
            arrival_lower_bounds_m=checks.get('arrival_error_box_visibility',{}).get('halfspace_clearance_lower_bounds_m')))
    gaps=[dict(index=i,angle_deg=g['angle_deg'],opposite_measured_span_m=g['positive_measured_height_m'],
          opposite_measured_count=g['positive_measured_points'],whole_obb_width_m=g['whole_obb_width_m'],
          proposal_required_projection=(.0032/min(g['object_height_m'],g['positive_measured_height_m'])),
          source_view_stamps_ns=g['source_view_stamps_ns']) for i,g in enumerate(a['observe_return']['measured_missing_sides'])]
    records.append(dict(label=row['label'],audit_path=str(p),audit_sha256=sha(p),request_id=a['request_id'],
       source_stamp_ns=a['snapshot_stamp_ns'],outcome=a['outcome'],object_center=a['replay_geometry']['obb_center_base_m'],
       object_size=a['replay_geometry']['obb_size_xyz_m'],support_plane=[*a['replay_geometry']['support_normal_base'],a['replay_geometry']['support_offset_m']],
       current_joint_positions=fk['current_joint_positions'],model_sha256=fk['model_sha256'],
       checked_variant_count=search['checked_variant_count'],gaps=gaps,fk_directions=directions,
       fk_candidate_count=fk['candidate_count'],fk_wall_budget_sec=fk['max_seconds']))
runs=[]
for p in sorted(O.glob('fk_*/result.json')):
    d=json.loads(p.read_text());runs.append(dict(path=str(p),sha256=sha(p),name=d['name'],
      actual_wall_sec=d['actual_wall_sec'],cpu_sec=d['cpu_sec'],max_rss_kib=d['max_rss_kib'],
      count=len(d['candidates']),status=d['audit']['status'],first_pass_iterations=d['first_pass_iterations'],
      clock_scale=d['clock_scale'],diagnostic_seed_fraction=d.get('diagnostic_seed_fraction',0.),
      diagnostic_seed_id=d.get('diagnostic_seed_id',-1),diagnostic_solver=d.get('diagnostic_solver','slsqp'),
      only_gap=d.get('only_gap',-1),prior_goal_counterfactual=d.get('prior_goal_counterfactual',False),
      source_npz_sha256=d['source_npz_sha256'],execution_authority=False))
report=dict(schema=1,scope='sealed_original_audit_comparison_and_pure_offline_fk',records=records,runs=runs,
    exact_current_source=str(O/'current_source_exact_r3/source.json'),
    exact_previous_accepted_source=str(O/'previous_accepted_source_exact_r1/source.json'),
    resource_budget=dict(affinity_cpu_count=12,observed_loadavg=[2.7,2.46,2.64],available_memory_kib=8888572,
       max_independent_offline_processes_used=4,numerical_threads_per_process=1,
       reason='online robot/camera/GUI and two other analysis agents retained CPU headroom; these bounded comparisons were not a regression suite'),
    findings=[
      'Original current 2s exact-source replay yielded zero FK endpoints. The previously accepted source replay yielded three endpoints in 1.335s under the same original 2s budget.',
      'Current opposite measured side height spans are 5.409-8.780mm versus previous 8.498-11.329mm. Current principal proposal exposure projection is 0.592 versus previous 0.323; all retain the original effective 3mm gain gate.',
      'Full diagnostic 96-iteration per-direction searches, deterministic generic initial states, least-squares feasibility, staged gain continuation, and the excluded seventh direction did not establish a qualified current-source endpoint.',
      'The historical accepted endpoint was evaluated only as a counterfactual, never as a seed or execution scheme: every current endpoint gate passed except missing-side gain.',
      'Local gain-maximization diagnostics preserving all other original proposal constraints found current gap5 about 2.855mm and gap6 about 2.726mm gain, below the 3mm gate. These are local optima, not an infeasibility proof.',
      'The optimizer already includes conditional support and arrival-error-box constraints. A simple missing-constraint explanation is false.',
      'FK profiling attributed most cost to repeated inequalities/finite differences; arrival reserve and repeated FK evaluations dominate that work. Faster evaluation alone has not been shown to resolve current-source feasibility.'
    ],recommendations=[
      'Keep original physical and source gates. Do not ship a larger timeout/first-pass count as a proven repair; current exact-source evidence did not support that claim.',
      'Trace retained gap acquisition and compatible stationary refresh. The initial measured opposite side span drives feasibility and remains frozen across later camera requests; any refresh must preserve target/station/source identity and derive evidence from actual measured data.',
      'Use phase-cost telemetry and bounded prepared-input reuse to improve discovery latency, with exact-source negative and previous-source positive controls.',
      'If optimizing FK arithmetic, preserve complete endpoint audits and verify derived proposal values against original computations across actual and varied inputs.'
    ],limitations=['No ROS or robot services, motor actions, temperature queries, or disabling commands were used by this subagent.',
      'Only indexed bag reads of required RGB-D/mask/TF/camera/status topics were performed. No whole bag scan of device diagnostic topics was used.',
      'These are endpoint-only numerical diagnostics and finite searches; they do not prove no physical solution, full path validity, live freshness, or a successful grasp.',
      'Diagnostic expanded clocks and alternative numerical solvers were local helper variants only; production source and historical records were not changed.'],
    execution_authority=False,production_source_modified=False)
(O/'comparison_evidence_r1.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
text='''# 两轮补充观察的精确输入对照与 FK 诊断

当前失败不能只归结为 2 秒 FK 预算或 IK 排序。当前原始冻结输入在原 2 秒重放仍为 0 个合格 FK 端点；上一轮最终被接受的精确源在同一预算重放 1.335 秒生成 3 个通过原端点检查的候选。

差别首先在输入证据。当前保留的对侧已测高度跨度为 5.409–8.780 mm，上轮为 8.498–11.329 mm。同一 3 mm 有效增益及 0.2 mm 提案余量下，当前主方向所需方向投影约 0.592，上轮约 0.323。两轮物体位置也相差约 15.5 mm；起始关节和支撑面不同。上轮最终可行端点的条件支撑下界仅 3.137 mm（门限 3 mm），到达视野最小下界仅 1.419 mm。

当前 FK 已将条件支撑和到达误差盒纳入优化不等式。离线给各方向更充分迭代、通用中心插值和随机初值、最小二乘可行性、分阶段增益延拓，以及补查被前六方向覆盖上限排除的第七方向，仍未获得通过全部原检查的当前端点。诊断求得的若干端点通过其他全部检查，只在缺侧增益上失败；最大化增益的局部解约 2.855 mm，仍低于 3 mm。有限数值搜索不能证明全局无解。

仅作历史反事实检查时，上一轮终点放到当前源下也只失败于缺侧增益；没有用该历史关节值初始化求解或构成执行方案。

精确当前输入保存在 `current_source_exact_r3`，上一轮可行输入保存在 `previous_accepted_source_exact_r1`。13 项原审计中的数组/变换哈希和完整到达投影审计均一致。重建需要与生产一致的 `/usr/bin/python3 -s`；用户 site 的另一 NumPy 版本会导致逆矩阵末位不同，早期不完全匹配结果已明确保留，不能混用。

建议保留全部原运动与数据检查，先追踪初始缺侧证据的获取和同一站位下兼容的新测量更新；不能把来源更弱的当前帧当作上一轮相同输入。性能修复可复用准备数据、减少重复 FK/有限差分，但扩大预算或改排序目前未被证明足以解决当前几何。具体原审计路径、哈希、方向拒绝门限及各次有限诊断见 `comparison_evidence_r1.json`。

全部工作只读历史证据，新增结果写 SSD；没有连接 ROS 服务或设备，没有修改生产源码，没有执行抓取。软件端点通过仍需全路径、当前来源和实物执行检查。
'''
(O/'两轮观察证据与FK诊断.md').write_text(text)
print(json.dumps(dict(report=str(O/'comparison_evidence_r1.json'),runs=len(runs),sha256=sha(O/'comparison_evidence_r1.json')),ensure_ascii=False))
