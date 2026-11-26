"""Produce the current Chinese summary, figure and source inventory and stopping receipt."""
import argparse
import json
from pathlib import Path

from verify_online_physics import sha,read,save
from write_m3_indep_report import latency_text,write_lines

KEYS=('parent_snapshot_id','initialization_group_id','physical_source_group_id','object_instance_id','rollout_id','camera_condition_id')
METHODS=('V1','V2')

def get(root,name):
    p=root/name
    return read(p) if p.is_file() else {}

def label(flag,fail='BLOCKED'):
    return 'PASS' if flag else fail

def f(v,places=3):
    return '未观测' if v is None else f'{v:.{places}f}'

def ref(root,p):
    return dict(path=p.relative_to(root).as_posix(),sha256=sha(p))

def event(x):
    return f"第 {x['frame_id']} 帧、源步 {x['source_step']}、仿真 {x['time_s']:.3f} s" if x else '未取得'

def plan_report(root,a):
    g=get(root,'plans/approach/reappearance_gate.json'); x=get(root,'plans/approach/preregistered_excursion.json').get('selection')
    lines=['# 观察轨迹及原生规划报告','']
    if a and g and x:
        lines.extend([
          f"几何盲选定 Joint{x['joint_index']+1} 相对起点 {x['delta_deg']:+d}° 往返，终点完整投影包络与画幅最小外侧间隔 {x['endpoint']['exterior_gap_px']:.3f} px。所有路径在正式推理前冻结。",
          '选择利用当前冻结相机内参、机械臂正运动学、纸盒盒体与单骨骼印刷顶面。几何包络与像素画幅求凸多边形交集。',
          f"原 MoveIt/FCL 使用本轮源状态、机构两指实测读回和冻结碰撞模型。逐值核验 {a['checked_reference_count']} 个不同的 {a['exact_reference_grid_s']*1000:.0f} ms 参考边界，时长 {a['duration_s']:.3f} s。最小环境／自碰距离分别为 {a['min_world_distance_m']*1000:.3f}／{a['min_self_distance_m']*1000:.3f} mm。",
          '动态阶段继续受原实时物理守卫约束。回到完整入画参考姿态的准入使用已经实际消费的视觉回执。该窗需有指定数量的不可用观察、实际新检测和多个当前帧恢复输出。',
          '', '| 预登记边界 | 本地步 |','|---|---:|'])
        for k,v in (('outside_evidence_first','出画观察窗起点'),('outside_evidence_end_exclusive','出画观察窗排除终点'),
                    ('reentry_anchor_first','回入后的新锚点窗起点'),('continue_approach_step','原生接近准入')):
            lines.append(f'| {v} | {g[k]} |')
    write_lines(root/'reports/观察轨迹及原生规划报告.md',lines)

def main(root):
    base='raw/contact_attempt_001'; trial=root/base
    data=lambda name:get(root,name)
    i=data('results/init/independent_initialization.json'); init=data('raw/independent_settled/settling_result.json')
    a=data('plans/approach/native_admission.json'); ni=data('plans/approach/isolation_result.json')
    first=data(base+'/formal_first_anchor_gate.json'); pre=data(base+'/same_process_preflight.json'); worker=data(base+'/observation_result.json')
    p=data('results/physical_tactile_readback.json'); s=data('results/reappearance/summary.json')
    c=data('results/coobs/coobservation_summary.json'); timings=data('results/coobs/online_latency_summary.json'); e=data('results/coobs/events_timeline.json')
    fig=data('figures/figure_manifest.json'); build=data('audit/m3_online_figure_rebuild.json')
    ex=data(base+'/runtime_exception.json') or data(base+'/worker_exception.json')
    simulator_status=data(base+'/isolation_result.json'); outer=data('audit/formal_outer_receipt.json')
    camera=data('audit/init/independent_camera_settled/camera_settled_receipt.json')
    support=data('audit/reappearance_support_contact_readback.json')
    stages={
      'NEW_INITIALIZATION':label(i.get('status')=='PASS'),
      'NEW_CAMERA_CONDITION':label(camera.get('status')=='PASS'),
      'NATIVE_PLANNING':label(a.get('status')=='PASS' and ni.get('passed')),
      'PARTIAL_OUT_OF_FRAME':label(s.get('excursion_partial_exposures',0)),
      'FULLY_OUT_OF_FRAME':label(s.get('largest_consecutive_full_out_exposures',0)>=4),
      'VISUAL_UNAVAILABLE_HANDLING':label(s.get('full_out_wrong_available_exposures')==0,'FAIL_FALSE_AVAILABILITY') if s.get('full_out_exposures') else 'NOT_OBSERVED',
      'REAPPEARANCE':label(s.get('first_reentry')),
      'NEW_YOLO_ANCHOR':label(s.get('first_new_anchor_after_reentry')),
      'TRACKER_REINITIALIZATION':label(s.get('old_anchor_superseded_and_passthrough')),
      'M3_RECOVERY_AFTER_REAPPEARANCE':label(s.get('qualified_current_post_anchor_updates',0)>=2),
      'Q1_Q2_BEHAVIOR':'OBSERVED' if s.get('full_out_exposures') else 'NOT_OBSERVED',
      'ONLINE_DELIVERY':label(timings.get('status')=='PASS','NOT_OBSERVED'),
      'TACTILE_DELIVERY':label(c.get('tactile_delivered',0)>0,'NOT_OBSERVED'),
      'QUALIFIED_COOBSERVATION':c.get('status','NOT_OBSERVED'),
      'STOPPING_FEEDBACK':label(e.get('physical_stop_confirmed'),'NOT_OBSERVED'),
      'LATENCY':'MEASURED' if timings.get('status')=='PASS' else 'NOT_OBSERVED',
      'ARTIFACT_REPRODUCIBILITY':label(build.get('status')=='PASS' and fig.get('figure_count')==6,'PARTIAL'),
    }
    steps=worker.get('real_mj_step_calls') or p.get('observed_steps') or ex.get('real_mj_step_calls',0)
    writes=worker.get('ctrl_write_calls') or p.get('observed_writes') or ex.get('ctrl_write_calls',0)
    status=worker.get('termination_reason') or ex.get('message') or 'NO_FORMAL_WORKER_RESULT'
    ids={k:i.get(k) for k in KEYS}
    rpt=dict(task='SIM-VT-M3-REAPPEAR-01',version=root.name,stages=stages,physical_trials=int(steps>0),
         actual_formal_dispatches=int((root/(base+'_launch.json')).exists()),mj_steps=steps,ctrl_writes=writes,
         new_independent_initializations=int(i.get('status')=='PASS'),new_object_instances=0,hardware_connected=False,
         formal_M0_M6='HOLD',online_figure_count=fig.get('figure_count',0),
         formal_exposures=c.get('formal_exposures',worker.get('complete_visual_capture_calls',0)),terminal_status=status,**ids)
    save(root/'results/acceptance.json',rpt)
    lines=['# SIM-VT-M3-REAPPEAR-01 中文总报告','',
      f"正式派发 {rpt['actual_formal_dispatches']} 次，发生积分的正式试次 {rpt['physical_trials']} 次，原积分 {steps} 步、参考写入 {writes} 次，正式曝光 {rpt['formal_exposures']} 次。终止状态 {status}。",
      '', '## 独立初始化与冻结路径','',
      f"重新建立同一 carton 名义初态和机器人状态，独立沉降 {init.get('steps','未取得')} 步。新增独立初始化 {rpt['new_independent_initializations']}，新增物体实例 0。通过 {a.get('checked_reference_count','未取得')} 个原生 2 ms 离散参考边界检查。",
      f"同进程零积分预检 {pre.get('status','未取得')}，独立正式首帧 {first.get('status','未取得')}。原物理守卫和冻结 M3、YOLO、Tracker、Q1/Q2、抽象触觉与 R0 保持原参数。"]
    if camera:
        x=camera['selected']
        lines.append(f"相对上轮初始腕部光心位移 {f(x['camera_translation_m']*1000)} mm，旋转 {f(x['rotation_difference_deg'])}°。")
    if simulator_status:
        lines.append(f"隔离进程返回码 {simulator_status['returncode']}，隔离守卫回执通过 {simulator_status['passed']}。")
    if outer.get('exit_code') not in (None,0):
        lines.append(f"外层 API 命令返回码 {outer['exit_code']}，其原因未核实，两份回执分别保留。")
    if s:
        d=s['independent_largest_out_block_2ms'] or {}
        lines.extend(['','## 完全出画与实际在线输出','',
          f"冻结观察段取得 {s['excursion_partial_exposures']} 次部分出画曝光，{s['excursion_full_out_exposures']} 次完全出画曝光。全试次同口径完全出画 {s['full_out_exposures']} 次。最长一段有 {s['largest_consecutive_full_out_exposures']} 次不同曝光，曝光首末跨度 {f(s['outside_exposure_span_s'])} s。",
          f"使用封存实际机器人和目标的 2 ms 状态复算，最大完全出画首末跨度 {f(d.get('span_s'))} s，区间 {f(d.get('first_s'))} 至 {f(d.get('last_s'))} s。",
          f"完全出画时实际发布任一路可用掩码 {s['full_out_wrong_available_exposures']} 次。冻结门计数 {s['full_out_quality_states']}，最末合法锚点的最大年龄 {f(s['full_out_last_anchor_age_max_s'])} s。",
          '完全出画要求覆盖盒体和印刷顶面的完整投影包络与画幅的几何交集为空，并且独立无遮拦栅格为零。遮挡、漏检、无效深度、门控和出画使用不同证据。',
          '', '## 重新入画与恢复','',
          f"首次回入 {event(s['first_reentry'])}。回入后首次实际 YOLO 调度 {event(s['first_scheduled_after_reentry'])}，首次合法新锚点 {event(s['first_new_anchor_after_reentry'])}。完整回入观察窗的准入新锚点 {event(s['guard_accepted_anchor'])}。",
          f"两路锚点透传、Tracker 重建和 M3 外观参考换锚核对为 {s['old_anchor_superseded_and_passthrough']}。首次新锚点关联的首个同锚合格 M3 为 {event(s.get('first_qualified_m3_after_first_new_anchor'))}，仿真间隔 {f(s.get('first_new_anchor_to_qualified_m3_sim_s'))} s、实际消费完成间隔 {f(s.get('first_new_anchor_to_qualified_m3_wall_ms'))} ms。",
          f"准入新锚点后的观察窗有 {s['usable_current_post_anchor_updates']} 次当前可用 M3 更新，两路独立 IoU 达到 0.50 的更新 {s['qualified_current_post_anchor_updates']} 次，首个为 {event(s.get('qualified_m3_first'))}。新增正确像素 {s['post_anchor_additional_tp_px']}，新增误覆盖 {s['post_anchor_additional_fp_px']}。",
          f"接近前回执为 {s['gate_status']}，原因列表 {s['gate_reasons']}。"])
    if support:
        ret=support['entire_out_by_geometry_first_intersection']
        if ret:
            t=float(ret['time_s'])
            lines.append(f"第 {ret['frame_id']} 帧在 {t:.3f} s 先出现几何交集，无遮拦栅格像素为 {ret['projected_in_frame_px']}。首个实际像素支持回入另记为 {event(support['first_positive_independent_target_raster'])}。")
        lines.append(f"独立读取封存支持栅格 {support['support_assets_by_scope']}。完全出画阶段两方法累加实际恢复像素 {support['joint_added_pixels_by_scope'].get('fully_out',0)}。实际 M3 扩展逐像素对照基础掩码与几何、外观支持的交集。")
    if c:
        lines.extend(['','## 抽象触觉与视触觉共观测','',
          f"抽象触觉实际交付 {c['tactile_delivered']} 个，其中有效非零 {c['tactile_nonzero_delivered']} 个。指侧实际边界计数 {c['guarded_contact_boundary_modes']}。",
          '', '| 方法 | 候选曝光 | 合格曝光／触觉样本 | 首末跨度 s | 连续 s | 接触 M0／M3 IoU 中位 |',
          '|---|---:|---:|---:|---:|---:|'])
        for m in METHODS:
            v=c['per_method_visual'][m]; k=c['per_method'][m]['M3']; z=k['qualified_coobs']
            lines.append(f"| {m} | {k['candidate_coobs']['unique_exposures']} | {z['unique_exposures']}／{z['unique_tactile_samples']} | {f(z['first_last_exposure_span_s'])} | {f(z['longest_continuous_s'])} | {f(v['contact_iou_m0']['p50'],4)}／{f(v['contact_iou_m3']['p50'],4)} |")
        for name,k in (('首次许可指垫接触','first_guarded_pad_force'),('首次有效非零抽象触觉','first_nonzero_tactile_delivery'),
                       ('停闭请求','stop_request_origin'),('实际停止反馈','physical_stop_confirmed')):
            x=e.get(k) or {}; lines.append(f"{name}为 {f(x.get('simulation_time_s',x.get('delivery_time_s')))} s。")
        lines.append(f"实际停止后观察 {f(p.get('post_confirm_observation_s'))} s。墙钟和锁步仿真时钟分开保存，详见时延报告。")
        if support:
            last=support['last_available_both_before_contact']
            lines.extend(['','### 接触期零候选的回执',
              f"V1 专项核对覆盖 {support['contact_exposures_per_method']} 个接触曝光。检测结果 {support['detector_schedule_and_result']}，实际 Q1 为 {support['contact_m3_q1_v1']}，Q2 为 {support['contact_m3_q2_v1']}，原因 {support['contact_q2_reason_v1']}。两路接触曝光实际可用掩码数合计 {support['contact_any_available']}。"])
            if last:
                lines.append(f"接触前最后一个两路均可用的曝光为第 {last['frame_id']} 帧，仿真 {float(last['time_s']):.3f} s。首次非零触觉时该帧龄 {f(support['last_available_age_s_at_first_nonzero_tactile'])} s，视觉时效门限 0.200 s。")
            lines.append('接触时仍有当前 RGB-D 与内部掩码候选。可用性判定和独立掩码评分均记录了该阶段证据缺口。')
    lines.extend(['','## 分项验收','', '| 项 | 状态 |','|---|---|']+[f'| {k} | {x} |' for k,x in stages.items()])
    lines.extend(['','证据范围为同一 carton、新独立初始化和一条观察轨迹。本轮已封存并停止，正式 M0–M6 保持 HOLD。'])
    write_lines(root/'reports/SIM-VT-M3-REAPPEAR-01_总报告.md',lines)
    write_lines(root/'reports/墙钟时延报告.md',[line.replace('SIM-VT-M3-INDEP-01','SIM-VT-M3-REAPPEAR-01') for line in latency_text(timings,worker,trial)])
    plan_report(root,a)
    save(root/'audit/stop_decision.json',dict(status='STOPPED_NO_AUTOMATIC_REPEAT',actual_formal_dispatches=rpt['actual_formal_dispatches'],
        actual_physical_trials=rpt['physical_trials'],new_independent_initializations=rpt['new_independent_initializations'],
        formal_M0_M6='HOLD',terminal_status=status,verdict=ref(root,root/'results/acceptance.json')))
    fixed=('results/acceptance.json','evidence/observed_start.json','configs/independent_source_contract.json',
        'audit/frozen_parent_ledger.json','audit/online_trial_prediction_seal.json','audit/online_prediction_seal.json',
        'supervision/visibility_summary.json','audit/m3_online_figure_rebuild.json','audit/stop_decision.json',
        'results/physical_tactile_readback.json','audit/formal_outer_receipt.json','raw/record_locations.json',
        'figures/figure_manifest.json','results/wrist_media_manifest.json','results/reappearance_wrist_media_manifest.json','results/init/independent_initialization.json',
        'plans/approach/native_admission.json','plans/approach/closure_admission.json','plans/approach/reappearance_gate.json',
        'plans/approach/preregistered_excursion.json','results/s0_s7_stage_matrix.csv','audit/reappearance_gate_readback.json','audit/reappearance_support_contact_readback.json')
    files=[*[root/n for n in fixed],*sorted((root/'reports').glob('*.md')),*sorted((root/'results/coobs').glob('*')),
           *sorted((root/'results/reappearance').glob('*')),*[trial/n for n in (
           'isolation_result.json','observation_result.json','reappearance_continuation.json',
           'same_process_preflight.json','formal_first_anchor_gate.json')]]
    save(root/'experiment_manifest.json',dict(task=rpt['task'],version=root.name,current_raw_attempt=base,
         actual_trial_count=rpt['physical_trials'],source_identity=ids,artifacts=[ref(root,k) for k in sorted(set(files)) if k.is_file()]))
    print(json.dumps(rpt,ensure_ascii=False,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',required=True,type=Path)
    a=p.parse_args(); main(a.root.resolve(strict=True))
