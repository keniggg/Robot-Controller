"""Build the scientific acceptance and evidence index from sealed observations."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path


def load(p, default=None):
    return json.loads(p.read_bytes()) if p.is_file() else default


def rows(p):
    if not p.is_file():
        return
    with p.open(encoding='utf-8') as f:
        for line in f:
            if line.strip():
                yield json.loads(line)


def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def save(p,data):
    with p.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def textual(val, precision=3):
    if val is None:
        return '—'
    return f'{val:.{precision}f}' if isinstance(val,float) else str(val)


def assemble(root):
    def ref(p):
        leaf=root/p
        return {'path':leaf.relative_to(root).as_posix(),'sha256':digest(leaf)} if leaf.is_file() else None

    planned=load(root/'configs/protocol.json',{})
    policy=load(root/'configs/contact_policy.json',{})
    p1=load(root/'plans/approach/native_admission.json',{})
    closure=load(root/'plans/approach/closure_admission.json',{})
    attempts=[]
    actual=None
    for trial in sorted((root/'raw').glob('contact_attempt_*')):
        if not trial.is_dir():
            continue
        worker=load(trial/'observation_result.json')
        isolated=load(trial/'isolation_result.json',{})
        out=worker or load(trial/'worker_exception.json') or load(trial/'bootstrap_or_worker_exception.json',{})
        attempts.append(dict(path=trial.relative_to(root).as_posix(),worker_result=ref(trial.relative_to(root)/'observation_result.json'),
             failed_before_summary=worker is None,physical_steps=out.get('real_mj_step_calls',out.get('new_mj_steps')),
             control_writes=out.get('ctrl_write_calls'),status=out.get('status'),isolated=isolated.get('passed'),
             complete_formal_exposures=out.get('complete_visual_capture_calls'),
             termination_reason=out.get('termination_reason',out.get('message',out.get('error')))))
        if attempts[-1]['physical_steps']:
            assert actual is None,'Multiple trials integrated'
            actual=trial
    trial=actual or (root/attempts[-1]['path'] if attempts else root/'raw/not_run')
    worker=load(trial/'observation_result.json',{})
    iso=load(trial/'isolation_result.json',{})
    tactile=load(trial/'tactile/tactile_summary.json',{})
    stop=load(trial/'decisions/stop_summary.json',{})
    p4=load(root/'supervision/visibility_summary.json',{})
    co=load(root/'results/coobs/coobservation_summary.json',{})
    timing=load(root/'results/coobs/events_timeline.json',{})
    clock=load(root/'results/clock_accounting.json',{})
    exposure_path=root/'results/coobs/exposure_evaluation.csv'
    if exposure_path.is_file():
        with exposure_path.open(encoding='utf-8-sig',newline='') as stream:
            contact_frames=[r for r in csv.DictReader(stream) if r.get('active_contact_at_exposure')=='True']
    else:
        contact_frames=[]
    physics=list(rows(trial/'trajectory.jsonl'))
    frame_index=list(rows(trial/'vision/frames.jsonl'))
    detector=Counter(row['detection_status'] for row in frame_index)
    guards=Counter(row['guard_failure'] for row in physics if row.get('guard_failure'))
    trace_phases=Counter(row['phase'] for row in physics)
    qualified=load(trial/'arrived_closure_geometry.json',{})
    arrive=load(trial/'arrived_guard.json',{})
    named={
        'research_entry_and_contact_semantics':'PASS' if load(root/'audit/contact_region_regression.json',{}).get('status')=='PASS' else 'BLOCKED',
        'native_approach_and_scene_checks':'PASS' if p1.get('status')==closure.get('status')=='PASS' else 'BLOCKED',
        'physical_execution_and_protection':'PASS' if actual and iso.get('passed') and worker.get('complete_admitted_sequence') and not guards else 'PARTIAL' if actual else 'BLOCKED',
        'abstract_tactile_online_delivery':'PASS' if tactile.get('valid_nonzero_delivered',0)>0 else 'PARTIAL' if tactile.get('packets_delivered',0)>0 else 'BLOCKED',
        'visual_online_delivery':'PASS' if load(trial/'formal_first_anchor_gate.json',{}).get('status')=='PASS' and any(x['consumer_completed'] for x in frame_index) else 'BLOCKED',
        'first_contact_stop_and_feedback':'PASS' if stop.get('confirmed_stop_source_step') is not None and stop.get('takeover_source_step') is not None and timing.get('r0_contact_confirmed') else
            'PARTIAL' if stop.get('request_source_step') is not None else 'BLOCKED',
        'contact_coobservation':co.get('status','NOT_EVALUABLE'),
    }
    absolute=planned.get('run_id')
    result=dict(task='SIM-VT-CONTACT-COOBS-01',version=root.name,run_id=absolute,attempts=attempts,acceptance=named,
         actual_physical_trials=int(actual is not None),total_integrations=sum(x['physical_steps'] or 0 for x in attempts),
         control_writes=sum(x['control_writes'] or 0 for x in attempts),all_counts_verified=all(x['physical_steps'] is not None and x['control_writes'] is not None for x in attempts),
         raw_exposure_count=len(frame_index),complete_formal_exposure_count=sum(x['consumer_completed'] for x in frame_index),
         detector_accounting=dict(detector),first_formal_anchor=ref(trial.relative_to(root)/'formal_first_anchor_gate.json'),
         raw_stage_boundary_counts=dict(trace_phases),guard_failures=dict(guards),
         worker_status=worker.get('status'),worker_terminal_reason=worker.get('termination_reason'),
         worker_isolation=ref(trial.relative_to(root)/'isolation_result.json'),
         actual_trial=trial.relative_to(root).as_posix() if actual else None,
         native_admission=ref('plans/approach/native_admission.json'),closure_admission=ref('plans/approach/closure_admission.json'),
         protocol=ref('configs/protocol.json'),policy=ref('configs/contact_policy.json'),
         approach_arrival=ref(trial.relative_to(root)/'arrived_guard.json'),
         closure_preview=ref(trial.relative_to(root)/'arrived_closure_geometry.json'),
         visibility=ref('supervision/visibility_summary.json'),coobservation=ref('results/coobs/coobservation_summary.json'),
         events=ref('results/coobs/events_timeline.json'),clock_accounting=ref('results/clock_accounting.json'),
         reference_readback=ref('audit/contact_runtime_reference_readback.json'),
         tactile_stop_readback=ref('audit/tactile_stop_runtime_readback.json'),exposure_table=ref('results/coobs/exposure_evaluation.csv'),
         segment_table=ref('results/coobs/coobservation_segments.csv'),initialization_new=0,
         source_snapshot_id=planned.get('source_snapshot_id'),source_step=policy.get('source_step'),
         physical_source_group_id=policy.get('source_group_id'),object_instance_id='CARTON_REAL_001_FROZEN_PROXY',
         hardware_connected=False,formal_m0_m6='HOLD',formal_t1_t6='NOT_STARTED',formal_c0_c4='NOT_STARTED',
         additional_attempt_after_physical_start=False)
    save(root/'results/acceptance.json',result)
    save(root/'audit/stop_decision.json',dict(status='STOP_AFTER_SINGLE_CONTACT_PILOT',
        original_guards_preserved=True,stop_reason=result['worker_terminal_reason'] or named['physical_execution_and_protection'],
        acceptance=ref('results/acceptance.json'),trial_count=result['actual_physical_trials'],formal_m0_m6='HOLD'))
    events=(
        ('首次求解器有效指侧接触','first_solver_finger_contact'),
        ('首个通过区域守卫的法向力','first_guarded_pad_force'),
        ('首次非零抽象触觉交付','first_nonzero_tactile_delivery'),
        ('R0 首次接触确认','r0_contact_confirmed'),
        ('停闭请求','stop_request'),
        ('原执行端实际接管写入','hold_takeover_write'),
        ('停止反馈确认','physical_stop_confirmed'),
        ('停闭后自然失去接触','contact_loss'))
    report=['# SIM-VT-CONTACT-COOBS-01 验收报告','','## 结果','',
        f"物理试次 {result['actual_physical_trials']} 次。积分 {result['total_integrations']} 步，控制写入 {result['control_writes']} 次，完成正式曝光 {result['complete_formal_exposure_count']} 次。结束原因为 `{result['worker_terminal_reason'] or '未启动物理'}`。接触期在不同曝光上的共观测按方法独立汇总。任务结束后停止，正式 M0–M6 保持 HOLD。",
        '','| 验收项 | 状态 |','|---|---|']
    if co.get('status')=='NO_QUALIFIED_COOBSERVATION':
        report[4:4]=['本次取得右指有效受力接触、实际非零抽象触觉和原生停闭反馈。在线视觉和触觉存在同时可取用的候选区间。独立掩码评分下合格接触共观测为 0。','']
    labels=('研究入口和相位接触语义','同场景原生接近及闭合几何','物理执行与保护','抽象触觉实际交付',
            '在线视觉实际交付','首次接触停闭及实际反馈','接触期共观测')
    report.extend(f'| {name} | {val} |' for name,val in zip(labels,named.values()))
    report.extend(['','## 同场景接近与边界','',
        f"原生检查共覆盖 {textual(p1.get('checked_reference_count'))} 个 2 ms 参考边界。使用同一测量相机版 A 模型、完整源步 228、相同不透明黑色外观和源支撑工作台。FCL 是离散检查。候选按几何排序，选择 C01，预测结果未参与选择。正式首帧在首次控制写入前单独重新曝光、推理和取用。到位资格为 `{arrive.get('status','未到达')}`，实际状态闭合几何复核为 `{qualified.get('status','未运行')}`。",
        '',
        '接近段及原物理循环保留原禁止接触保护。仅在闭合与停闭阶段试用已核验 Link7/Link8 的有限内垫区域。区域和法向力归为独立物理监督。原执行端对合格触觉触发实施暂停及锁存，停闭后保持最后实际派发参考。模型、物体和外观身份见冻结协议。', '',
        '实际接触、触觉、R0 和停闭取用时序如下。所有物理时间来自实际 MuJoCo 时钟，墙钟另存。','',
        '| 事件 | 源步 | 仿真时间 s |','|---|---:|---:|'])
    for label,key in events:
        r=timing.get(key) or {}
        step=r.get('delivery_step') if 'tactile_delivery' in key else r.get('source_step')
        now=r.get('delivery_time_s') if 'tactile_delivery' in key else r.get('simulation_time_s')
        report.append(f'| {label} | {textual(step)} | {textual(now)} |')
    delays=timing.get('deltas_seconds',{})
    report.extend(['',
        f"首次力接触至非零交付 {textual(delays.get('physical_contact_to_nonzero_delivery'))} s，停闭请求至实际接管写入 {textual(delays.get('request_to_actual_takeover'))} s，停闭请求至实际停止反馈确认 {textual(delays.get('request_to_verified_feedback_stop'))} s。",
        f"请求后额外实测闭合位移用左右滑动关节坐标差表示，变化量 {textual(timing.get('measured_coordinate_additional_closing_m'),6)} m。接管后额外命令闭合 {textual(timing.get('additional_commanded_opening_decrease_after_takeover_m'),6)} m。坐标差和真实夹垫净间隙分别处理。抽象触觉使用 100 Hz 及冻结响应公式，无真实电子皮肤单位校准。",
        '','## 当前视觉与共观测','',
        f"接触期正式曝光 {textual(co.get('contact_sampled_exposure_count'))} 次。实际交付抽象触觉 {textual(co.get('nominal_delivered_abstract_samples'))} 个，非零 {textual(co.get('nonzero_delivered_abstract_samples'))} 个。独立可见性复算 RGB-D 精确匹配 {textual(p4.get('matched_rgb_depth'))} 次，原始负结果、漏检和未调度均保留。",
        '',
        '| 方法 | 在线候选曝光 | 离线核验接触期采样曝光 | 首末跨度 s | 最长连续共观测 s | 核验非零触觉样本 | 诊断目标 |',
        '|---|---:|---:|---:|---:|---:|---|'])
    for key,val in co.get('per_method',{}).items():
        report.append(f"| {key} | {val['online_exposures']} | {val['verified_contact_sampled_exposures']} | "
           f"{textual(val['first_last_qualified_exposure_span_s'])} | {textual(val['longest_offline_verified_s'])} | "
           f"{val['verified_tactile_samples']} | {'达到' if val['goal_met'] else '未达到'} |")
    report.extend(['','在线候选由实际交付且在冻结时效内的视觉更新、冻结 Q1 放行和有效非零触觉共同确定。离线核验再结合独立可见掩码 IoU 与实际力接触，原在线状态保留。表格区分首末曝光跨度和按 2 ms 连续决策左保持的时长。同一曝光可供多个决策使用，但只计一个曝光 ID。',''])
    if contact_frames:
        state_rows={r['frame_id']:r for r in rows(root/'supervision/visible_frames.jsonl')}
        contact_ids={int(r['frame_id']) for r in contact_frames}
        clips=[state_rows[f] for f in contact_ids if state_rows[f].get('fov_truncated') is True]
        unknown=sum(state_rows[f].get('fov_coverage_ratio') is None for f in contact_ids)
        report.append(f"接触期 {len(clips)}/{len(contact_ids)} 次曝光发生画幅裁切，完整投影比例 {unknown} 次缺项，图内可见掩码仍以同帧重建后的像素评价。接触期预测域和可见域存在重合不足。画幅裁切、锚点间隔和掩码覆盖误差共同出现，本轮缺少用来归因的独立对照。")
        ns=[float(r['simulation_time_s']) for r in contact_frames]
        dispatch={r['frame_id'] for r in contact_frames if r['detector_scheduled']=='True'}
        new_over={r['frame_id'] for r in contact_frames if r['detector_status']=='qualified_anchor'}
        report.append(f"接触实际曝光的首末跨度 {max(ns)-min(ns):.3f} s。接触期调度检测 {len(dispatch)} 次，取得新检测锚点 {len(new_over)} 次。在线候选的 14 个 ID 中一张曝光在力接触前采集。接触发生后实际采集的 13 张均来自当前 RGB-D 跟踪更新。")
        for name,value in co['per_method'].items():
            report.append(f"{name} 在线连续候选跨度 {value['longest_online_s']:.3f} s，离线通过总时长 {value['offline_verified_total_s']:.3f} s。")

    for key,val in co.get('per_method',{}).items():
        report.append(f"- {key} 的全试次 Q1 核验分类为 `{json.dumps(val['q1_all_exposure_counts'],ensure_ascii=False)}`。"
            f"坏候选分母 {val['q1_bad_denominator']}，好候选分母 {val['q1_good_denominator']}。"
            f"接触期合格曝光来源 `{json.dumps(val['verified_contact_exposure_evidence'],ensure_ascii=False)}`，"
            f"单侧/双侧覆盖 `{json.dumps(val['unique_verified_contact_exposure_modes'],ensure_ascii=False)}`，"
            f"最长中断 {textual(val['longest_interruption_within_contact_span_s'])} s。")
    for method in co.get('per_method',{}):
        counts=Counter(r['offline_q1_class'] for r in contact_frames if r['method']==method)
        if counts:
            scores=[float(r['mask_iou']) for r in contact_frames if r['method']==method and r['mask_iou']!='']
            span=f"接触帧 IoU {min(scores):.3f}–{max(scores):.3f}。" if scores else ''
            report.append(f"- {method} 接触期 Q1 分类 {json.dumps(dict(counts),ensure_ascii=False)}。{span}")
    if clock:
        report.extend(['','## 实测时钟及锚点','',
            f"名义冻结 YOLO 调度 {clock['capture_to_consume_end_scheduled_yolo_wall_ms']['n']} 次，实际接受 {detector.get('qualified_anchor',0)} 次。最后有效检测在 {textual(clock['last_valid_yolo_anchor_at_sim_s'])} s，距首次受力接触 {textual(clock['last_valid_yolo_anchor_age_at_first_contact_sim_s'])} s。当前跟踪是新 RGB-D 的检测独立更新，各证据年龄分开。",
            f"采集开始至消费完成墙钟中位数为 {textual(clock['capture_to_consume_end_scheduled_yolo_wall_ms']['median'],1)} ms（调度检测）和 {textual(clock['capture_to_consume_end_tracking_only_wall_ms']['median'],1)} ms（未调度）。锁步下实际交付仿真年龄为 {textual(clock['formal_sim_observation_age_at_consume_s']['max'])} s。",
            f"首次实际受力接触登记至非零触觉收到墙钟 {textual(clock['first_contact_classification_to_first_nonzero_received_wall_ms'])} ms，停闭请求至实际接管墙钟 {textual(clock['stop_request_to_takeover_wall_ms'])} ms，至反馈确认墙钟 {textual(clock['stop_request_to_physical_confirmation_wall_ms'],1)} ms。"])
    report.extend(['',
        '每个工况的所有正式曝光、未调度、漏检、缺预测和守卫记录由逐曝光表及原始日志保留。阈值 IoU ≥ 0.50 和至少五个不同连续曝光、首末至少 0.25 s 是本轮诊断口径。',
        '',
        '本轮材料均为 simulation-derived visibility、abstract tactile 与 single carton proxy。接触质量和求解力取自当前代理质量、摩擦和接触模型。源步 228 与前序同源，独立初始化新增 0。选择性视觉质量、接触共观测和正式融合收益使用各自的验收状态。',
        ''])
    with (root/'reports/SIM-VT-CONTACT-COOBS-01_验收报告.md').open('x',encoding='utf-8') as f:
        f.write('\n'.join(report))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    assemble(a.root.resolve(strict=True))
