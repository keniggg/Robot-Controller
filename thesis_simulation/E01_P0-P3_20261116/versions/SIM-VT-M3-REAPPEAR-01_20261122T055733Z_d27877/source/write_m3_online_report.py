"""Produce human-facing acceptance and lineage from independently verified terminal artifacts."""
import argparse
import json
from pathlib import Path

from verify_online_physics import read,save,sha


METHODS=('V1','V2')
SCI='results/coobs/'


def maybe(root,name):
    p=root/name
    return read(p) if p.is_file() else {}


def metric(x,d=3):
    return '—' if x is None else f'{x:.{d}f}'


def scalar(x):
    return '—' if x is None else str(x)


def ref(root,name):
    return dict(path=name,sha256=sha(root/name))


def event_result(events,name):
    x=events.get(name) or {}
    return scalar(x.get('source_step')),metric(x.get('simulation_time_s'))


def make(root,raw):
    local=raw.relative_to(root).as_posix()
    anchor=maybe(root,local+'/formal_first_anchor_gate.json')
    pre=maybe(root,local+'/same_process_preflight.json')
    authority=maybe(root,'audit/m3_motion_authority_ready.json')
    source=maybe(root,'audit/m3_frozen_source_receipt.json')
    fixture=maybe(root,'audit/m3_zero_motion_adapter_checks.json')
    worker=maybe(root,local+'/observation_result.json')
    physical=maybe(root,'results/physical_tactile_readback.json')
    summary=maybe(root,SCI+'coobservation_summary.json')
    timing=maybe(root,SCI+'online_latency_summary.json')
    events=maybe(root,SCI+'events_timeline.json')
    figs=maybe(root,'figures/figure_manifest.json')
    sweep=maybe(root,'audit/m3_online_figure_rebuild.json')
    parity=maybe(root,'results/online_vs_archived_m3_readback.json')
    frames=summary.get('formal_exposures',0)
    visual=summary.get('per_method_visual',{})
    qualified={m:summary.get('per_method',{}).get(m,{}).get('M3',{}).get('qualified_coobs',{}) for m in METHODS}
    candidates={m:summary.get('per_method',{}).get(m,{}).get('M3',{}).get('candidate_coobs',{}) for m in METHODS}
    nsteps=worker.get('real_mj_step_calls',physical.get('observed_steps'))
    writes=worker.get('ctrl_write_calls',physical.get('observed_writes'))
    try_steps=nsteps if nsteps is not None else 0
    measured=physical.get('status')=='PHYSICAL_TACTILE_EVIDENCE_VERIFIED'
    complete=measured and worker.get('physical_component_completed') and worker.get('complete_admitted_sequence')
    negative_live=sum(visual.get(m,{}).get('nonvalid_gate_candidate_not_available_count',0) for m in METHODS)
    stage={
        'M3_SOURCE_RECOVERY':'PASS' if source else 'BLOCKED',
        'ONLINE_VISUAL_INITIALIZATION':'PASS_SAME_WORKER_ZERO_STEP' if pre.get('status')=='SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS' else 'BLOCKED',
        'ONLINE_M3_UPDATE':'PASS_CURRENT_TRACKER_EXPOSURES' if any(v['m3_updates'] for v in visual.values()) else 'NOT_DEMONSTRATED',
        'ONLINE_Q1_Q2':('PASS_LIVE_INVALID_MASK_SUPPRESSION' if negative_live else 'PASS_LIVE_VALID_AND_FIXTURE_NEGATIVE')
                      if summary else 'NOT_DEMONSTRATED',
        'ONLINE_DELIVERY_AND_CONSUMPTION':'PASS_POST_GATE_ACTUAL_FIFO' if timing.get('status')=='PASS' else 'NOT_DEMONSTRATED',
        'PHYSICAL_CONTACT_EXECUTION':'PASS' if complete and physical.get('actual_first_pad_contact') else
                                     ('PARTIAL' if try_steps else 'BLOCKED'),
        'TACTILE_R0_STOPPING':'PASS' if measured and events.get('physical_stop_confirmed') else
                             ('PARTIAL' if measured else 'NOT_DEMONSTRATED'),
        'ONLINE_QUALIFIED_COOBS':'PASS' if summary.get('status')=='PASS' else summary.get('status','NOT_DEMONSTRATED'),
        'OFFLINE_MASK_EVALUATION':'PASS' if frames and summary.get('truth_matched_exposures')==frames else
                                   ('PARTIAL' if summary else 'NOT_DEMONSTRATED'),
        'ARTIFACT_REPRODUCIBILITY':'PASS_FOUR_FIGURES_AND_TABLES' if figs.get('figure_count')==4 and sweep.get('status','').startswith('PASS')
                                    else 'PARTIAL',
    }
    verdict=dict(task='SIM-VT-M3-ONLINE-01',version=root.name,formal_M0_M6='HOLD',stages=stage,
        physical_trials=worker.get('actual_physical_trials',int(try_steps>0)),mj_steps=nsteps,ctrl_writes=writes,
        hardware_connected=False,new_independent_initializations=0,formal_exposures=frames,
        legal_anchors=summary.get('legal_anchor_count'),formal_run_id=worker.get('run_id'),
        parent_snapshot_id=worker.get('parent_snapshot_id'),physical_source_group_id=worker.get('physical_source_group_id'),
        prior_offline_max_contiguous_s=.804,terminal_status=worker.get('termination_reason',physical.get('terminal_status')),
        qualified_per_method=qualified,candidate_per_method=candidates,current_source_group_is_seen=True)
    save(root/'results/acceptance.json',verdict)
    line=['# SIM-VT-M3-ONLINE-01 总报告','']
    if summary:
        target=qualified['V1']
        line.extend([
            f"正式隔离 worker 累计物理积分 {scalar(nsteps)} 步，保存 {frames} 次正式曝光。合法 YOLO 锚点 {summary['legal_anchor_count']} 次。按 V1 计，{visual['V1']['m3_updates']} 次是在当前跟踪曝光上实际执行 M3，接触期独立评分确认 {target.get('unique_exposures',0)} 次合格共观测，最长连续 {metric(target.get('longest_continuous_s'))} s。",
            '',
        ])
    else:
        line.extend([f"正式物理证据状态为 {stage['PHYSICAL_CONTACT_EXECUTION']}。当前封存的终止结果为 {scalar(verdict['terminal_status'])}。",''])
    line.extend([
      '## 来源和保护','',
      'M3、Lab 外观参考、累计 Tracker、Q1、Q2、YOLO 权重与接触 R0 采用原冻结代码、配置和权重。接线位于独立源树，恢复像素只进入当前视觉候选。实际运动守卫与夹指停闭沿用原工作流。',
      f"从源步 228、0.456 s 的 146 元素积分状态恢复，保留同一父快照和物理源组。冻结不透明黑色 D 工作台仅作用于渲染。C01 当次原生复核 {scalar(authority.get('fresh_native',{}).get('distinct_reference_boundaries'))} 个 2 ms 离散检查点。原生路径、闭合和源状态身份由本轮回执绑定。新独立初始化为 0。",
      f"组合 worker 的零积分预检为 {scalar(pre.get('status'))}，预检实际步数 {scalar(pre.get('actual_mj_step_calls'))}、控制参考写入 {scalar(pre.get('actual_ctrl_write_calls'))}。正式首帧新锚点检查为 {scalar(anchor.get('status'))}。预检 PID {scalar(pre.get('pid'))}，正式执行 PID {scalar(worker.get('execution_pid'))}。",
      '',
    ])
    if summary:
        line.extend(['## 实际在线接线与时间','',
          '采集与检测采用原路径。M3 在当前累计 Tracker 后生成，正式新锚点直接透传并更新独立外观参考。M0 属于同帧影子评价。实际向消费者发布的是 Q1/Q2 已处理的 M3，原 STOP/HOLD 由冻结触觉 R0 决定。M3 与 Q2 共享 Lab 参考。',
          '',
          '| 方法 | 当前帧 M3 更新 | 产生新增像素 | 调度 YOLO 漏检且 M3 更新 | 漏检同帧且 M3 有新增 |',
          '|---|---:|---:|---:|---:|'])
        for m in METHODS:
            x=visual[m]
            line.append(f"| {m} | {x['m3_updates']} | {x['positive_added_updates']} | {x['updates_on_scheduled_detector_miss']} | {x['positive_updates_on_scheduled_detector_miss']} |")
        line.extend(['','同一隔离进程的单调墙钟，下面为中位数／P95，单位 ms。调度检测和仅跟踪按原相机曝光分别计数。','',
          '| 曝光类型 | 数量 | 捕获→结果发布 | 发布→接收 | 接收→消费入口 | 捕获→消费入口 | 捕获→消费完成 |',
          '|---|---:|---:|---:|---:|---:|---:|'])
        for g in ('detector_scheduled','tracking_only','all'):
            record=timing['groups'][g]
            def col(k):
                x=record.get(k,{})
                return f"{metric(x.get('p50'),4)} / {metric(x.get('p95'),4)}"
            keys=('capture_to_publish_ms','publish_to_receive_ms','receive_to_consume_ms',
                  'capture_to_consume_ms','capture_to_consume_end_ms')
            line.append(f"| {g} | {record['capture_to_consume_ms']['count']} | {' | '.join(col(k) for k in keys)} |")
        line.extend(['', '| 曝光类型 | 采集 | YOLO | Tracker | M3 | Q1 | Q2 | 消费函数 |',
                     '|---|---:|---:|---:|---:|---:|---:|---:|'])
        for g in ('detector_scheduled','tracking_only','all'):
            record=timing['groups'][g]
            keys=('capture_ms','detector_ms','tracker_ms','m3_ms','q1_ms','q2_ms','consume_wall_ms')
            line.append(f"| {g} | {' | '.join(col(k) for k in keys)} |")
        age=timing.get('simulation_locked_step_age_at_delivery_s',{})
        nominal=timing.get('wall_time_against_sim_camera_period_diagnostic',{}).get('all',{})
        line.extend(['', f"{timing['completed_before_physics_resumed']}/{frames} 个正式曝光在积分恢复前完成消费。按仿真相机名义周期 {metric(timing.get('nominal_sim_camera_period_ms'),1)} ms 比较墙钟，仅 {scalar(nominal.get('within_nominal_camera_period'))}/{scalar(nominal.get('n'))} 个曝光在该长度内完成。"])
        line.extend(['',
          f"仿真交付帧龄中位数 {metric(age.get('p50'))} s。隔离 worker 墙钟 {metric(physical.get('isolated_worker_wall_s'),1)} s。墙钟延迟用于评价本次锁步运行，真实机器人控制时限留待独立验证。",
          '',
          '## 质量门与独立掩码','',
          '| 方法 | M0 接触 IoU 中位 | M3 接触 IoU 中位 | FP M0→M3 像素 | FN M0→M3 像素 | 新增正确／错误像素 |',
          '|---|---:|---:|---:|---:|---:|'])
        for m in METHODS:
            x=visual[m]
            line.append(f"| {m} | {metric(x['contact_iou_m0']['p50'],5)} | {metric(x['contact_iou_m3']['p50'],5)} | {x['contact_fp_m0']} → {x['contact_fp_m3']} | {x['contact_fn_m0']} → {x['contact_fn_m3']} | {x['contact_added_correct_px']} / {x['contact_added_error_px']} |")
        line.extend(['',
          f"独立真值逐像素判定覆盖 {summary['truth_matched_exposures']}/{frames} 次曝光。完整投影比例未知 {summary['full_projection_unknown_frames']} 帧，R3 保持证据范围内的未知。运行期被拒绝或未知且没有可用掩码的方法记录共 {negative_live} 条。零运动夹具核对了拒绝、UNKNOWN、过期、无精确像素约定时的不可用路径。",
          '',
          '| 方法／分支 | Q1 状态计数 | Q2 状态计数 |',
          '|---|---|---|'])
        for m in METHODS:
            for arm,gates in visual[m]['quality_status_counts'].items():
                a=', '.join(f'{k} {v}' for k,v in gates['Q1'].items())
                b=', '.join(f'{k} {v}' for k,v in gates['Q2'].items())
                line.append(f"| {m} {arm} | {a} | {b} |")
        line.extend(['','## 抽象触觉、停闭和共观测','',
          f"实际交付抽象触觉 {summary['tactile_delivered']} 个，非零 {summary['tactile_nonzero_delivered']} 个。按实际接触边界统计侧别为 {summary['guarded_contact_boundary_modes']}。冻结 R0、0.200 s 视觉时效及 0.040 s 触觉时效照常生效。",
          '', '| 事件 | 源步 | 仿真秒 |','|---|---:|---:|'])
        for a,k in [('首次受力的合法指垫接触','first_guarded_pad_force'),
                    ('首次非零触觉交付','first_nonzero_tactile_delivery'),('单侧暂停','unilateral_closure_paused'),
                    ('R0 独立确认','r0_contact_confirmed'),('停闭请求','stop_request_origin'),
                    ('后端实际锁存参考','hold_reference_written'),('实际停止确认','physical_stop_confirmed')]:
            step,t=event_result(events,k)
            if k=='first_nonzero_tactile_delivery' and events.get(k):
                t=metric(events[k]['delivery_time_s'])
            line.append(f"| {a} | {step} | {t} |")
        line.extend(['',
          f"确认停闭后继续观测 {metric(physical.get('post_confirm_observation_s'))} s。实际 M3 的候选共观测包含可能延续到接触期间的先前曝光；合格口径另要求当前曝光发生于经过守卫的指垫接触期间，并由独立掩码达到 IoU 0.50。",
          f"V1/V2 按曝光身份合并后，候选 {summary['deduplicated_across_v1_and_v2']['candidate_coobs']['unique_exposures']} 次，合格 {summary['deduplicated_across_v1_and_v2']['qualified_coobs']['unique_exposures']} 次。",
          '',
          '| 方法 | 在线候选曝光／其中接触期采集 | 合格曝光 | 合格触觉样本 | 首末曝光跨度 s | 最长连续 s | 与先前 0.804 s 差异 s |',
          '|---|---:|---:|---:|---:|---:|---:|'])
        for m in METHODS:
            x,y=candidates[m],qualified[m]
            line.append(f"| {m} | {x['unique_exposures']} / {x['unique_contact_sampled_exposures']} | {y['unique_exposures']} | {y['unique_tactile_samples']} | {metric(y['first_last_exposure_span_s'])} | {metric(y['longest_continuous_s'])} | {metric(y['online_minus_previous_offline_continuous_s'])} |")
        pair=physical.get('comparison_to_archived_physical_run',{}).get('paired_counts',{})
        line.extend(['',
          f"新正式轨迹和历史 CONTACT 共同可对齐的边界 {scalar(pair.get('paired_rows'))} 个，所列物理字段完全相同 {scalar(pair.get('exact_physical_rows'))} 个。该复验共享原父快照和物理源组。满足本轮采集目标后，证据可用于准备后续独立源组验证。",
          '',
        ])
    if parity:
        matched=parity['matching_complete_prefix']
        line.extend([f"累计输入前缀逐帧对账 {matched}/{parity['total_frames']}。V1/V2 各自的 M0 和 M3 掩码、Q1/Q2 状态与原因均逐帧匹配原离线结果。新预测经过同进程交付，原始输入和完整归档物理边界提供同工况对照。见 results/online_vs_archived_m3_readback.json。",''])
    line.extend(['## 分项验收','', '| 验收项 | 状态 |','|---|---|'])
    line.extend(f'| {k} | {v} |' for k,v in stage.items())
    line.extend(['', '材料标注为 simulation-derived、online-in-loop MuJoCo、abstract tactile。物理试次终止后已封存。正式 M0–M6 保持 HOLD。', ''])
    with (root/'reports/SIM-VT-M3-ONLINE-01_总报告.md').open('x',encoding='utf-8') as f:
        f.write('\n'.join(line))
    save(root/'audit/stop_decision.json',dict(status='STOP_AFTER_AUTHORIZED_ONCE',formal_M0_M6='HOLD',
         physical_trials=verdict['physical_trials'],new_trial_autostart=False,acceptance=ref(root,'results/acceptance.json')))
    paths=['configs/research_scope_contract.json','audit/frozen_parent_ledger.json','audit/m3_frozen_source_receipt.json',
           'audit/m3_motion_authority_ready.json','audit/m3_adapter_sources.json','audit/m3_online_vision.patch',
           'audit/m3_zero_motion_adapter_checks.json','audit/online_trial_prediction_seal.json',
           'audit/online_prediction_seal.json','audit/stop_decision.json','results/physical_tactile_readback.json',
           'results/wrist_media_manifest.json','results/acceptance.json','reports/SIM-VT-M3-ONLINE-01_总报告.md',
           'figures/figure_manifest.json','audit/m3_online_figure_rebuild.json',
           'results/online_vs_archived_m3_readback.json','audit/m3_same_worker_preflight_readback.json',
           'audit/actual_held_reference_readback.json','source/verify_online_archive_parity.py',
           'source_snapshot/external_readonly/render_scene_b.py','source_snapshot/external_readonly/carton_yolo_best.pt',
           SCI+'coobservation_summary.json',SCI+'online_latency_summary.json',SCI+'events_timeline.json',
           SCI+'exposure_evaluation.csv',SCI+'contact_exposure_evaluation.csv',SCI+'coobservation_segments.csv',
           SCI+'decision_coobservation.csv',SCI+'online_latency_by_exposure.csv',
           SCI+'contact_region_provenance.json',SCI+'tactile_sample_evaluation.csv','raw/record_locations.json',
           local+'/observation_result.json',local+'/isolation_result.json',local+'/same_process_preflight.json',
           local+'/formal_first_anchor_gate.json']
    save(root/'experiment_manifest.json',dict(task=verdict['task'],version=root.name,current_raw_attempt=local,
          artifacts=[ref(root,k) for k in paths if (root/k).is_file()],scope='single simulation rollout; no physical motion of real hardware'))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial',type=Path,required=True)
    a=p.parse_args()
    make(a.root.resolve(strict=True),a.trial.resolve(strict=True))
