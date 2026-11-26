"""Prepare scientific results, lineage and stop decision from the sealed scenarios."""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def read(path, default=None):
    p=ROOT/path
    return json.loads(p.read_bytes()) if p.is_file() else default

def table(path):
    p=ROOT/path
    if not p.is_file():
        return []
    with p.open('r',encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))

def hashfile(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()

def ref(path):
    entry=ROOT/path
    return {'path':path,'sha256':hashfile(entry)} if entry.is_file() else None

def write(path, content):
    target=ROOT/path
    value=content.rstrip()+'\n'
    if target.is_file():
        if target.read_text(encoding='utf-8')!=value:
            if path.startswith('reports/') and not (ROOT/'SHA256SUMS').exists():
                draft=target.with_suffix('.draft')
                draft.write_text(value,encoding='utf-8')
                draft.replace(target)
            else:
                raise FileExistsError(path)
        return
    with target.open('x',encoding='utf-8') as f:
        f.write(value)

def jsonout(path,value):
    write(path,json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False))

def nominal(branch):
    return branch in ('native','nominal_online')

def branchlabel(branch):
    return '原生' if nominal(branch) else '检测消息间断回放'

def fmt(v, fmt=''):
    return '—' if v is None or v=='' else format(float(v),fmt) if fmt else str(v)


protocol=read('configs/experiment_protocol.json')
summary=read('results/quality_assessment/quality_summary.json',{'scenario_summary':{}})
metrics=table('results/quality_assessment/quality_policy_metrics.csv')
events=table('results/quality_assessment/quality_events.csv')
line_of_truth='results/quality_assessment/quality_per_exposure.csv'
stages={}
for scenario, entry in protocol['scenarios'].items():
    folder=f'runs/{scenario}'
    iso=read(f'{folder}/isolation_result.json')
    worker=read(f'{folder}/observation_result.json')
    driver=read(f'audit/physical_{scenario}_driver.json',{})
    boot_error=read(f'{folder}/bootstrap_or_worker_exception.json',{})
    status='BLOCKED_NATIVE' if entry['status']!='ADMITTED' else 'NO_FORMAL_WORKER_RECEIPT'
    total,ctrl,exposures=(0,0,0) if not driver.get('actual_launches',0) else (None,None,None)
    cause=entry.get('reason')
    if driver.get('actual_launches',0) and not worker and boot_error.get('worker_dispatched') is False:
        total,ctrl,exposures=0,0,0
    if driver.get('actual_launches',0):
        cause=boot_error.get('error',status)
    if worker:
        total,ctrl,exposures=worker['real_mj_step_calls'],worker['ctrl_write_calls'],worker['complete_visual_capture_calls']
        status='PASS' if worker['complete_admitted_sequence'] and iso and iso['passed'] else 'PARTIAL_OR_BLOCKED'
        cause=None if status=='PASS' else worker['termination_reason']
    score=summary['scenario_summary'].get(scenario,{})
    stages[scenario]={'planning':entry['status'],'execution':status,'analysis':score.get('analysis_status','NOT_EVALUABLE'),
        'launch_attempts':driver.get('actual_launches',0),'new_mj_steps':total,'control_writes':ctrl,'formal_exposures':exposures,
        'native_admission':ref(f'plans/{scenario}/native_admission.json'),
        'run':ref(f'{folder}/observation_result.json'),'isolation':ref(f'{folder}/isolation_result.json'),
        'first_runtime_anchor':ref(f'{folder}/formal_first_anchor_gate.json'),
        'driver':ref(f'audit/physical_{scenario}_driver.json'),'stop_or_failure':cause}

actual=sum(x['new_mj_steps'] is not None and x['new_mj_steps']>0 for x in stages.values())
attempts=sum(x['launch_attempts'] for x in stages.values())
admitted=sum(x['planning']=='ADMITTED' for x in stages.values())
integrations=sum(x['new_mj_steps'] or 0 for x in stages.values())
exposures=sum(x['formal_exposures'] or 0 for x in stages.values())
control=sum(x['control_writes'] or 0 for x in stages.values())
known=all(x['new_mj_steps'] is not None for x in stages.values())
complete=all(x['execution']=='PASS' and x['analysis']=='PASS' for x in stages.values())
manifest={
    'task':protocol['task'],'version':ROOT.name,'status':'COMPLETE' if complete else 'PARTIAL_OR_BLOCKED',
    'scenarios':stages,'admitted_trajectories':admitted,'known_dynamic_trajectories':actual,
    'dynamic_launch_attempts':attempts,'known_new_mj_steps':integrations,'known_control_writes':control,
    'known_formal_exposures':exposures,'all_actual_counts_verified':known,
    'physical_source_group_count':int(actual>0),'distinct_initialization_group_count':int(actual>0),
    'new_independent_initializations':0,'frozen_protocol':ref('configs/experiment_protocol.json'),
    'quality_summary':ref('results/quality_assessment/quality_summary.json'),'matrix_metrics':ref('results/quality_assessment/quality_policy_metrics.csv'),
    'per_exposure':ref(line_of_truth),'events':ref('results/quality_assessment/quality_events.csv'),'episodes':ref('results/quality_assessment/quality_episodes.csv'),
    'source_locked_evidence':ref('audit/frozen_ancestor_inputs.json'),
    'native_runtime_readback':ref('audit/runtime_reference_readback.json'),
    'trajectory_family_scope':'same source snapshot, one carton proxy instance; sequential new rollouts',
    'hardware_connected':False,'training_started':False,'formal_m0_m6':'HOLD','c0_c4':'NOT_STARTED',
    'decision':'STOP_AFTER_FROZEN_SCENARIOS_NO_RETRY',
}
jsonout('results/acceptance.json',manifest)
jsonout('audit/stop_decision.json',dict(**manifest,acceptance_file=ref('results/acceptance.json')))
opening = f"""# SIM-VT-QUALITY-TRAJ-01 冻结质量门验证

预登记 N1、N2、N3 共三条观察方案。原生规划准入 {admitted}/3，实际启动 {attempts} 次，确认发生物理积分的轨迹 {actual} 条。已核对的总积分 {integrations} 步、控制写入 {control} 次、正式曝光 {exposures} 次。新轨迹共享原 carton 代理、源步 228 的完整起点与同一工作台安装，独立初始化新增 0。正式 M0–M6 保持 HOLD。

各工况的参考和原生回执分开绑定。原统合物理循环、停止守卫、视觉渲染适配及冻结算法保持原样。规划在 2 ms 参考边界对同场景作离散 FCL 检查。N2 使用已封存的 9,220 步原生解。整轮冻结前把暂定参考数组上限由 9,000 步改为 9,500 步，原速度、加速度和执行保护保持一致。镜头目标投影作为离线实验设计依据，实际裁切和重新显露取自封存后的独立监督。

## 实际工况

| 工况 | 原生规划 / 原生运行 / 监督复算 | 物理步 / 控制写入 / 正式曝光 | 部分裁切曝光 | 首次裁切 / 完全回返仿真时刻 s | 名义有效锚点 / 调度 | 原生 / 屏蔽回放最长无新锚点 s |
|---|---|---:|---:|---|---|---|
"""
for case, evidence in stages.items():
    r=summary['scenario_summary'].get(case,{})
    key='first_partial_clip'
    state=r.get('branches',{})
    orig=state.get('native',state.get('nominal_online',{}))
    gap=state.get('assumed_detector_delivery_gap',{})
    clip=fmt((r.get(key) or {}).get('sim_time_s'),'.3f')
    reveal=fmt((r.get('first_fully_returned') or {}).get('sim_time_s'),'.3f')
    counts=' / '.join(fmt(evidence[x]) for x in ('new_mj_steps','control_writes','formal_exposures'))
    opening+=f"| {case} | {evidence['planning']} / {evidence['execution']} / {evidence['analysis']} | {counts} | {fmt(r.get('clipped_visible_exposures'))} | {clip} / {reveal} | {fmt(orig.get('true_detection_anchors'))} / {fmt(r.get('native_detector_dispatches'))} | {fmt(orig.get('longest_no_new_detector_anchor_s'),'.3f')} / {fmt(gap.get('longest_no_new_detector_anchor_s'),'.3f')} |\n"
stops=[f"{scenario} 保留 `{e['stop_or_failure']}`" for scenario,e in stages.items() if e['stop_or_failure']]
if stops:
    opening+='\n'+'。'.join(stops)+'。\n'
opening+="""

## 质量门与恢复

Q0、Q-age、Q1 对每个 V1/V2 和支路使用同一门控前候选。冻结 Q-age 同时要求候选观测年龄与最近一次合法检测锚点年龄不超过 0.20 s。锁步中当前 RGB-D 仿真年龄可以为 0。屏蔽支路仍连续取得 RGB-D，并丢弃窗口内检测消息且不补发。窗口为提前登记的 1.0 s 实验水平。UNCERTAIN 在覆盖统计中属于暂缓，和硬拒绝分别计数。

下表每格按 **Q0 / Q-age / Q1** 顺序。分母为该方法与支路的同一门控前候选。可见输出覆盖与时长、全部逐帧标签及左保持区间见结果 CSV。每个曝光只在其实际采样边界评价一次掩码 IoU。

| 工况 | 支路 | 方法 | 合格 / 不合格候选 | 误接受帧 Q0 / Q-age / Q1 | 合格硬拒绝帧 Q0 / Q-age / Q1 | 合格暂缓帧 Q1 | Q1 合格输出覆盖 |
|---|---|---|---:|---|---|---:|---:|
"""
by_group={}
for row in metrics:
    by_group.setdefault((row['scenario'],row['observation_branch_id'],row['method']),{})[row['policy']]=row
gate_names=('Q0','Q-age','Q1')
for (case, branch, method), group in by_group.items():
    if not all(g in group for g in gate_names):
        continue
    q1=group['Q1']
    bad=' / '.join(group[g]['bad_accepted_frames'] for g in gate_names) if int(q1['bad_frames']) else '—（无分母）'
    denied=' / '.join(group[g]['qualified_rejected_frames'] for g in gate_names)
    opening+=f"| {case} | {branchlabel(branch)} | {method} | {q1['good_frames']} / {q1['bad_frames']} | {bad} | {denied} | {q1['qualified_uncertain_frames']} | {fmt(q1['visible_qualified_output_coverage'],'.1%')} |\n"
if not by_group:
    opening+='| — | — | — | — | — | — | — | — |\n'
opening+='\n| 工况 | 屏蔽回放中各方法的合格硬拒绝持续时间 s（Q0 / Q-age / Q1） |\n|---|---|\n'
for case in stages:
    gaps=by_group.get((case,'assumed_detector_delivery_gap','V1'),{})
    both=by_group.get((case,'assumed_detector_delivery_gap','V2'),{})
    if gaps and both:
        duration=' / '.join(fmt(gaps[g]['qualified_rejected_s'],'.3f') for g in gate_names)
        equal=all(gaps[g]['qualified_rejected_s']==both[g]['qualified_rejected_s'] for g in gate_names)
        if not equal:
            duration+='（V1）及 '+ ' / '.join(fmt(both[g]['qualified_rejected_s'],'.3f') for g in gate_names)+'（V2）'
        opening+=f"| {case} | {duration} |\n"

opening+='\n### 指定间断窗内的证据\n\n'
samples=table(line_of_truth)
for case in stages:
    computation=summary['scenario_summary'].get(case,{})
    actual_return=(computation.get('first_fully_returned') or {}).get('source_step')
    gap=protocol['scenarios'][case].get('gap')
    if gap is None or not computation.get('branches'):
        continue
    observed=gap['start_source_step']<=actual_return<gap['end_source_step_exclusive'] if actual_return is not None else None
    if observed is not None:
        opening+=f"- {case} 实际首次完整回返源步 {actual_return}，{'处于' if observed else '位于'}预登记窗{'内' if observed else '外'}。\n"
    elif case!='N1':
        opening+=f"- {case} 缺少已核实的实际完整回返。\n"
    for method in ('V1','V2'):
        in_window=[x for x in samples if x['scenario']==case and x['method']==method and
            x['observation_branch_id']=='assumed_detector_delivery_gap' and x['delivery_gap_active']=='True']
        if not in_window:
            continue
        good=sum(x['mask_class']=='GOOD_CANDIDATE' for x in in_window)
        bad=sum(x['mask_class']=='BAD_CANDIDATE' for x in in_window)
        hold=sum(x['mask_class']=='GOOD_CANDIDATE' and x['q1_state']!='VALID' for x in in_window)
        false=sum(x['mask_class']=='BAD_CANDIDATE' and x['q1_state']=='VALID' for x in in_window)
        ordered_iou=sorted(float(x['iou']) for x in in_window if x['iou'])
        min_iou=f"{ordered_iou[0]:.3f}" if ordered_iou else '—'
        opening+=f"- {case} {method} 的屏蔽窗含 {len(in_window)} 次曝光，合格候选 {good}、不合格 {bad}，最小可评 IoU {min_iou}。其中 Q1 暂缓或拒绝合格候选 {hold} 帧，放行不合格候选 {false} 帧。\n"
opening+='\n'
if by_group and all(v.get('Q1',{}).get('bad_frames')=='0' for v in by_group.values()):
    opening+='\n全部已评价分组的不合格候选分母为 0。Q1 在发生实际裁切的两条轨迹上触发重新显露风险并拒绝合格候选。该结果建立了误拒代价和重新交付可恢复证据，尚无法量化降低误接受。Q1 状态可以作为研究记录，可靠拒识仍需实际不合格候选检验。\n'
unquantified=sum((item.get('fov_coverage_unquantified_exposures') or 0)
                 for item in summary['scenario_summary'].values())
if unquantified:
    opening+=f'\n{unquantified} 次曝光的完整投影比例保留缺失。原帧、裁切状态及图内可见掩码已经核验，独立 IoU 可以评分。离线汇总修正了完整投影比例非空假设，原始输出和首次评分失败回执均归档。\n'
opening+="""

低 IoU 分母为零的格无法评价拒识。曝光彼此相关，同一曝光的 V1/V2 及两支路不是独立重复。冻结分类标准为 IoU ≥0.50。无候选保持 IoU 空值，完全出画与空预测不计成成功。

| 工况 | 屏蔽结束 s | 首次新有效检测 s | Q1 首次拒绝后合格恢复 V1 / V2 s | 名义墙钟中位 ms 检测 / 跟踪 |
|---|---:|---:|---|---|
"""
def event(case, method, key, which='assumed_detector_delivery_gap'):
    match=next((r for r in events if r['scenario']==case and r['observation_branch_id']==which and
                r['method']==method and r['policy']=='Q1' and r['event']==key and r['observed']=='True'),None)
    return fmt(match['source_time_s'],'.3f') if match else '—'
for case in stages:
    r=summary['scenario_summary'].get(case,{})
    times=r.get('nominal_latency',{})
    med=[fmt(times.get(k,{}).get('capture_to_complete',{}).get('median'),'.1f') for k in ('scheduled_yolo','tracking_only')]
    outcome=[event(case,m,'first_restored_qualified_after_hard_rejection') for m in ('V1','V2')]
    opening+=f"| {case} | {event(case,'V1','window_end_endpoints_registered')} | {event(case,'V1','first_accepted_detector_after_window')} | {' / '.join(outcome)} | {' / '.join(med)} |\n"
opening+="""

上述墙钟来自实际同进程单调时钟，计时区间为采集开始到消费完成。回放另存执行耗时，本轮按锁步推进。拒识后跨越窗口的持续时间和恢复状态以事件表为准。

## 有限接触共观测的下一步

在场景、原生接近轨迹与接触守卫分别验收后，只运行一条有限 carton 接触工况。继续记录曝光、冻结检测和跟踪更新的实际交付与取用，按同一仿真步同步有效且非零的抽象触觉。将 Q1 状态作为供记录的视觉可靠性标记。对 UNCERTAIN、REJECTED、无候选、过期和失去锚点的情况，停止将历史掩码计作当前视觉，等待新合法预测或转入独立的触觉观测路径。计划与控制由原守卫管理。论文结论限于本轮冻结轨迹与一个共享初始化，不将可见掩码诊断直接当作可用于闭合控制的质量证明。

证据入口为 `configs/experiment_protocol.json`、`results/acceptance.json`、`results/quality_assessment/quality_summary.json`、`results/quality_assessment/quality_per_exposure.csv`、`results/quality_assessment/quality_policy_metrics.csv`、`results/quality_assessment/quality_events.csv`、`results/quality_assessment/quality_episodes.csv`。所有图和截图来源均标注 simulation-derived。
"""
write('reports/SIM-VT-QUALITY-TRAJ-01_验收报告.md',opening)
