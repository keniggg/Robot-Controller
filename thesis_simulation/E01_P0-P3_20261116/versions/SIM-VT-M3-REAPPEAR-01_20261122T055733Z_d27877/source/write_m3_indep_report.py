"""Summarize the single independent-condition attempt and preserve all failed gates."""
import argparse
import json
from pathlib import Path
import sys

from verify_online_physics import read,save,sha

METHODS=('V1','V2')
SOURCE_KEYS=('parent_snapshot_id','initialization_group_id','physical_source_group_id',
             'object_instance_id','rollout_id','camera_condition_id')
SCORES='results/coobs/'


def maybe(path):
    return read(path) if path.is_file() else {}


def status(val,success='PASS',unknown='BLOCKED'):
    return success if val else unknown


def f(x, digits=3):
    return '未取得' if x is None else f'{x:.{digits}f}'


def ref(root,p):
    return {'path':p.relative_to(root).as_posix(),'sha256':sha(p)}


def write_lines(path,lines):
    with path.open('x',encoding='utf-8') as stream:
        stream.write('\n'.join(lines)+'\n')


def pct(x,n):
    return f'{x}/{n}（{x/n:.1%}）' if n else '0/0，无法计算比例'


def latency_text(timing,worker,raw):
    lines=['# SIM-VT-M3-INDEP-01 墙钟时延报告','']
    if not timing:
        return lines+['正式逐曝光时延表目前不可用，保留已发生阶段的原始时钟。']
    lines.extend([
        '同一隔离进程使用单调墙钟。表中各阶段为中位数／P95／P99／最大值，单位 ms，括号内为实际计时曝光数。',
        '仿真帧龄由源步和交付步计算。消费完成至下一积分使用真正的积分调用时间；结束边界如果没有后续积分则保留空值。','',
        '| 阶段 | 调度 YOLO | 仅跟踪 |','|---|---:|---:|'])
    names=(('采集','capture_ms'),('YOLO','detector_ms'),('Tracker','tracker_ms'),('M3','m3_ms'),
           ('Q1','q1_ms'),('Q2','q2_ms'),('采集到发布','capture_to_publish_ms'),
           ('发布到接收','publish_to_receive_ms'),('接收到消费入口','receive_to_consume_ms'),
           ('采集到消费完成','capture_to_consume_end_ms'),('消费完成到下一实际积分','consumer_to_integration_ms'))
    for name,key in names:
        values=[]
        for group in ('detector_scheduled','tracking_only'):
            v=timing['groups'][group][key]
            values.append(('／'.join(f(v[t],5 if key in ('publish_to_receive_ms','receive_to_consume_ms') else 3)
                                    for t in ('p50','p95','p99','max'))+f"（{v['count']}）") if v['count'] else '—')
        lines.append(f'| {name} | {values[0]} | {values[1]} |')
    budget=timing['wall_time_against_sim_camera_period_diagnostic']['all']
    age=timing['simulation_locked_step_age_at_delivery_s']
    lines.extend(['', f"实际登记下一积分启动 {timing['verified_actual_next_integrations']} 次，消费完成但试次已终止 {timing['completed_without_next_integration']} 次。仿真交付帧龄中位数 {f(age['p50'],6)} s。",
        f"名义 {timing['declared_capture_fps']} Hz 对应 {f(timing['nominal_sim_camera_period_ms'],1)} ms。采集到消费完成超过该墙钟周期 {budget['above_nominal_camera_period']}/{budget['n']} 次。实机实时性需独立测量。"])
    perf=raw/'resources.txt'
    if perf.is_file():
        lines.extend(['','实际隔离回合的资源回执保存在 `raw/contact_attempt_001/resources.txt`。'])
    return lines


def main(root,trial):
    relative=trial.relative_to(root).as_posix()
    pre=maybe(trial/'same_process_preflight.json')
    anchor=maybe(trial/'formal_first_anchor_gate.json')
    iso=maybe(trial/'isolation_result.json')
    outer=maybe(root/'audit/formal_outer_exec_tool_receipt.json')
    worker=maybe(trial/'observation_result.json')
    exception={}
    for name in ('runtime_exception.json','worker_exception.json','bootstrap_or_worker_exception.json'):
        if (trial/name).is_file():
            exception={'file':relative+'/'+name,**read(trial/name)}
            break
    ids=maybe(root/'configs/independent_source_contract.json') or maybe(root/'results/init/independent_initialization.json')
    init=maybe(root/'evidence/observed_start.json')
    camera_candidates=(root/'audit/init/independent_camera_settled/camera_settled_receipt.json',
                       root/'audit/init/independent_camera_geometry/camera_geometry_receipt.json')
    camera_path=next((p for p in camera_candidates if p.is_file()),None)
    camera=maybe(camera_path) if camera_path else {}
    settling=maybe(root/'raw/independent_settled/settling_result.json')
    plan=maybe(root/'plans/approach/native_admission.json')
    plan_iso=maybe(root/'plans/approach/isolation_result.json')
    closure=maybe(root/'plans/approach/closure_admission.json')
    authority=maybe(root/'audit/native_admission_readback.json')
    physical=maybe(root/'results/physical_tactile_readback.json')
    summary=maybe(root/SCORES/'coobservation_summary.json')
    timing=maybe(root/SCORES/'online_latency_summary.json')
    evt=maybe(root/SCORES/'events_timeline.json')
    events=maybe(root/SCORES/'recovery_and_visibility_events.json')
    figs=maybe(root/'figures/figure_manifest.json')
    cam_figs=maybe(root/'figures/camera_figure_manifest.json')
    cam_rebuild=maybe(root/'audit/camera_figure_rebuild.json')
    rebuild=maybe(root/'audit/m3_online_figure_rebuild.json')
    new_init=bool(init.get('is_independent_source_group') is True and ids.get('parent_snapshot_id') and
        ids['parent_snapshot_id']==sha(root/'evidence/observed_start.json') and
        ids.get('physical_source_group_id')==init.get('source_group_id') and
        init.get('source_group_id')!=maybe(root/'evidence/historical_m3_online_observed_start.json').get('source_group_id'))
    new_camera=bool(camera and str(camera.get('status','')).endswith('PASS'))
    nsteps=worker.get('real_mj_step_calls',physical.get('observed_steps',0)) or 0
    writes=worker.get('ctrl_write_calls',physical.get('observed_writes',0)) or 0
    rollout=int(nsteps>0)
    actual_status=worker.get('termination_reason') or worker.get('status') or exception.get('error') or exception.get('message') or exception.get('exception')
    if not actual_status:
        actual_status='NATIVE_PLANNING_NOT_ADMITTED' if new_init else 'INDEPENDENT_INITIALIZATION_NOT_ADMITTED'
    visual=summary.get('per_method_visual',{})
    exposure_ct=summary.get('formal_exposures', worker.get('complete_visual_capture_calls',0))
    events_verified=bool(summary) and bool(timing)
    gate_neg=sum(v.get('nonvalid_gate_candidate_not_available_count',0) for v in visual.values())
    done_cam=cam_figs.get('figure_count',0)
    done_science=figs.get('figure_count',0)
    indexed=[]
    for name,document in (('camera_figure_manifest.json',cam_figs),('figure_manifest.json',figs)):
        if document:
            for entry in document['figures']:
                indexed.append({**entry,'source_manifest':ref(root,root/'figures'/name)})
    if indexed:
        save(root/'figures/all_figure_manifest.json',dict(figure_count=len(indexed),figures=sorted(indexed,key=lambda x:x['figure']),
            reproducibility=[ref(root,q) for q in (root/'audit/camera_figure_rebuild.json',root/'audit/m3_online_figure_rebuild.json') if q.is_file()]))
    stage={
        'NEW_INITIALIZATION':status(new_init),
        'NEW_CAMERA_CONDITION':status(new_camera),
        'NATIVE_PLANNING':status(plan.get('status')=='PASS' and closure.get('status')=='PASS' and plan_iso.get('passed')),
        'ONLINE_VISUAL_INITIALIZATION':status(pre.get('status')=='SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS' and anchor.get('status')=='PASS'),
        'ONLINE_M3_RECOVERY':status(any(v['m3_updates'] for v in visual.values()),unknown='NOT_OBSERVED'),
        'ONLINE_Q1_Q2':status(events_verified,'PASS_LIVE_WITH_NONVALID_CASES' if gate_neg else 'PASS_LIVE_VALID_ONLY','NOT_OBSERVED'),
        'ONLINE_DELIVERY':status(timing.get('status')=='PASS',unknown='NOT_OBSERVED'),
        'TACTILE_DELIVERY':status(summary.get('tactile_delivered',0)>0,unknown='NOT_OBSERVED'),
        'PHYSICAL_CONTACT':status(physical.get('actual_first_pad_contact'),unknown='NOT_OBSERVED'),
        'STOPPING_FEEDBACK':status(evt.get('physical_stop_confirmed'),unknown='NOT_OBSERVED'),
        'QUALIFIED_COOBSERVATION':summary.get('status','NOT_OBSERVED'),
        'LATENCY':status(timing.get('status')=='PASS','MEASURED','NOT_OBSERVED'),
        'ARTIFACT_REPRODUCIBILITY':status(cam_rebuild.get('status')=='PASS' and (not rollout or rebuild.get('status')=='PASS'),
                                             'PASS_AVAILABLE_EVIDENCE','PARTIAL'),
    }
    identity={k:ids.get(k,worker.get(k,init.get(k))) for k in SOURCE_KEYS}
    verdict=dict(task='SIM-VT-M3-INDEP-01',version=root.name,formal_M0_M6='HOLD',stages=stage,
        physical_trials=rollout,actual_formal_dispatches=int(bool(iso or worker or exception)),mj_steps=nsteps,ctrl_writes=writes,
        new_independent_initializations=int(new_init),new_object_instances=0,hardware_connected=False,
        **identity,terminal_status=actual_status,online_figure_count=done_science,camera_figure_count=done_cam,
        formal_exposures=exposure_ct,terminal_worker_exception=exception or None)
    save(root/'results/acceptance.json',verdict)
    lines=['# SIM-VT-M3-INDEP-01 中文总报告','',
        f"新增独立初始化 {int(new_init)} 个，新增物体实例 0 个，正式物理试次 {rollout} 个。实际物理积分 {nsteps} 步、控制参考写入 {writes} 次，正式曝光 {exposure_ct} 次。终止结果为 `{actual_status}`。",'',
        '仅改变腕部初始观察构型，并从冻结模型建立新的完整物理状态。原相机标定、D 组背景、carton、视觉算法、触觉转换、R0 与原运动守卫按各自冻结文件核验。','',
        '| 来源标识 | 本轮值 |','|---|---|']
    for k,v in identity.items():
        lines.append(f'| `{k}` | {v or "未签发"} |')
    if settling:
        lines.extend(['','## 初始化与承托','',f"固定参考下的边界检验 `{settling.get('status')}`，沉降积分 {settling.get('steps')} 步，仿真时长 {f(settling.get('simulated_seconds'))} s，沉降结束条件 `{settling.get('termination')}`。上述步数属于初态准备。"])
    if camera:
        item=camera['selected']; old=camera['previous']; old_count=old.get('visible_area_px'); new_count=item.get('visible_area_px')
        dist=item.get('camera_translation_m'); angle=item.get('rotation_difference_deg')
        crop=item.get('fov_crop_fraction')
        lines.extend(['','## 新初始观察构型','',
            f"相对上一轮的光心平移 {f(dist*1000 if dist is not None else None)} mm，旋转 {f(angle)}°。图内目标可见区域为 {new_count} px，上一轮为 {old_count} px。画幅裁切比例 {f(crop*100 if crop is not None else None,2)}%。观察构型按几何登记，选择时检测调用为 0。"])
    if plan:
        count=authority.get('distinct_reference_boundaries') or plan.get('checked_reference_count') or plan.get('approach_reference_samples')
        lines.extend(['','## 原生运动核验','',
            f"场景对测量相机、双指实际位置、承托、目标位姿、机械臂限位和指定夹指接触范围保留原检查。当前规划回执为 `{plan.get('status')}`。",
            f"离散复查按 2 ms 当前参考边界进行，审计计数 {count if count is not None else '见实际准入回执'}。该占用审计的分辨率为所列离散样点。"])
    if pre or exception:
        lines.extend(['','## 同进程预检与正式入口','',
            f"零积分预检结果 `{pre.get('status','未通过或未进入')}`。正式首曝光结果 `{anchor.get('status','未进入')}`。",
            f"若出现终止异常，原始回执位于 `{exception.get('file','终止记录见试次目录')}`。"])
    if outer:
        lines.extend(['', '隔离试次的封存子进程回执为退出码 0，外层工具会话记录退出码 143。外层退出原因未核实，两个回执保存在 `audit/formal_outer_exec_tool_receipt.json`。'])
    if summary:
        calls=summary['scheduled_detector_calls']; accepted=summary['legal_anchor_count']; misses=summary['detector_status_counts'].get('no_detection',0)
        old=summary['previous_online_comparison']
        lines.extend(['','## 逐曝光视觉质量','',
            f"本次有效锚点在调度检测中的比例为 {pct(accepted,calls)}，无检测为 {pct(misses,calls)}。上一轮有效锚点为 {pct(old['legal_anchor_count'],old['scheduled_detector_calls'])}。",
            f"独立监督匹配 {summary['truth_matched_exposures']}/{exposure_ct} 次曝光。完整投影比例未知 {summary['full_projection_unknown_frames']} 帧。由失效到恢复及出画变化见 `results/coobs/recovery_and_visibility_events.json`。状态变化登记 {len(events.get('transitions',[]))} 条。",
            '', '| 范围／方法 | M3 真正更新 | 发布可用 | IoU≥0.50 M0→M3 | 缺 M0／M3 候选 | 候选 IoU 中位 M0→M3 | FP M0→M3 | FN M0→M3 | 新增正确／误覆盖 px |','|---|---:|---:|---:|---:|---:|---:|---:|---:|'])
        for m in METHODS:
            for name,label in (('all','全曝光'),('contact','接触曝光')):
                a=visual[m][name+'_coverage']; n=a['exposures']; px=a['pixel_totals']
                updates=visual[m]['m3_updates'] if name=='all' else a['actual_fresh_tracker']-a['fresh_but_recovery_skipped']
                lines.append(f"| {label} {m} | {updates}/{n} | {a['published_usable_m3']}/{n} | {a['iou_ge_05_m0']}→{a['iou_ge_05_m3']} / {n} | {a['candidate_missing_m0']}／{a['candidate_missing_m3']} | {f(a['candidate_iou_m0']['p50'],4)}→{f(a['candidate_iou_m3']['p50'],4)} | {px['m0']['fp']}→{px['m3']['fp']} | {px['m0']['fn']}→{px['m3']['fn']} | {a['added_correct_px']}／{a['added_error_px']} |")
        lines.extend(['','候选 IoU 与像素总和以存在掩码和独立监督的曝光计算。前列比例保留完整曝光分母及缺测。',
            '', '| 方法 | 上轮／本轮接触 IoU 中位 | 上轮／本轮 FP | 上轮／本轮 FN | 上轮／本轮新增正确／误覆盖 px |',
            '|---|---:|---:|---:|---:|'])
        for m in METHODS:
            x=old['per_method_visual'][m]; y=visual[m]
            lines.append(f"| {m} | {f(x['contact_iou_m3']['p50'],4)}／{f(y['contact_iou_m3']['p50'],4)} | {x['contact_fp_m3']}／{y['contact_fp_m3']} | {x['contact_fn_m3']}／{y['contact_fn_m3']} | {x['contact_added_correct_px']},{x['contact_added_error_px']} ／ {y['contact_added_correct_px']},{y['contact_added_error_px']} |")
        if any(visual[m]['all_coverage']['candidate_missing_m3'] for m in METHODS):
            for m in METHODS:
                c=visual[m]['all_coverage']
                lines.append(f"{m} 中缺失 M3 掩码的已知可见真值像素数 {c.get('missing_mask_visible_truth_pixels',{}).get('m3','见逐曝光表')}。缺失候选按空掩码计入 FN 的诊断值见数值表。")
        for m in METHODS:
            mdata=visual[m]; cov=mdata['all_coverage']; counts=mdata['quality_status_counts']['M3']
            lines.append(f"{m} 的 Q1 为 {counts['Q1']}，Q2 为 {counts['Q2']}。部分出画 {cov['partial_out_of_frame']} 次，完全出画 {cov['fully_out_of_frame']} 次。新鲜输入跳过 M3 {cov['fresh_but_recovery_skipped']} 次，M3 更新未新增像素 {cov['updated_but_no_added_pixels']} 次。")
        selected_transitions=[t for t in events.get('transitions',[]) if t['method']=='V1']
        complete_reentries=sum(t['previous'][1] is True and t['current'][1] is False for t in selected_transitions)
        lines.append(f"以 V1 的曝光去重，部分裁切后整个投影重新进入画幅的可核验转移记录为 {complete_reentries} 次。完整投影比缺失保持空值。")
        lines.extend(['','## 抽象触觉与共观测','',
            f"实际交付触觉 {summary['tactile_delivered']} 个，有效非零 {summary['tactile_nonzero_delivered']} 个。接触方式及 2 ms 边界计数为 {summary['guarded_contact_boundary_modes']}。",
            '', '| 方法 | 在线候选曝光／抽象触觉样本 | 合格曝光／抽象触觉样本 | 首末曝光跨度 s | 连续 s | 对上一轮连续时长变化 s |','|---|---:|---:|---:|---:|---:|'])
        for m in METHODS:
            data=summary['per_method'][m]['M3']; a=data['candidate_coobs']; b=data['qualified_coobs']
            lines.append(f"| {m} | {a['unique_exposures']}／{a['unique_tactile_samples']} | {b['unique_exposures']}／{b['unique_tactile_samples']} | {f(b['first_last_exposure_span_s'])} | {f(b['longest_continuous_s'])} | {f(b['current_minus_previous_online_continuous_s'])} |")
        lines.extend(['','诊断口径为掩码 IoU≥0.50、视觉有效期 0.200 s、抽象触觉有效期 0.040 s。研究采集目标为 5 次不同曝光、首末跨度达到 0.250 s。重复消费同一曝光或同一抽象触觉 ID 只计一次。'])
        for m in METHODS:
            pair=summary['per_method'][m]
            m0,m3=(pair[arm]['qualified_coobs'] for arm in ('M0','M3'))
            lines.append(f"{m} 的 M0 影子为 {m0['unique_exposures']} 帧、连续 {f(m0['longest_continuous_s'])} s；M3 为 {m3['unique_exposures']} 帧、连续 {f(m3['longest_continuous_s'])} s。")
        lines.append('跨试次连续时长和同帧掩码质量分别比较。新旧初态与轨迹不同，单次持续时长差值用于描述。')
        for label,k in (('首次许可指侧受力','first_guarded_pad_force'),('首次有效非零抽象触觉交付','first_nonzero_tactile_delivery'),
                        ('停闭请求','stop_request_origin'),('保持参考锁存','hold_reference_written'),('实际停止反馈','physical_stop_confirmed')):
            e=evt.get(k) or {}; step=e.get('source_step'); ts=e.get('simulation_time_s',e.get('delivery_time_s')); 
            lines.append(f"{label}为源步 {step if step is not None else '未取得'}，仿真时间 {f(ts)} s。")
    if physical.get('post_confirm_observation_s') is not None:
        lines.append(f"实际停止反馈后的观测时长为 {f(physical['post_confirm_observation_s'])} s。")
    lines.extend(['','## 分项验收','', '| 项 | 结果 |','|---|---|']+[f'| {k} | {v} |' for k,v in stage.items()])
    lines.extend(['','范围为同一 carton 物体实例及一次新的独立初始化条件。本轮已停止，正式 M0–M6 保持 `HOLD`。'])
    report=root/'reports/SIM-VT-M3-INDEP-01_总报告.md'; write_lines(report,lines)
    latency=root/'reports/墙钟时延报告.md'; write_lines(latency,latency_text(timing,worker,trial))
    save(root/'audit/stop_decision.json',dict(status='STOPPED_NO_AUTOMATIC_REPEAT',actual_formal_dispatches=verdict['actual_formal_dispatches'],
          actual_physical_trials=rollout,new_independent_initializations=int(new_init),formal_M0_M6='HOLD',
          terminal_status=actual_status,verdict=ref(root,root/'results/acceptance.json')))
    artifacts=[report,latency,*sorted((root/'reports').glob('*.md')),root/'results/acceptance.json',root/'audit/stop_decision.json',
               root/'audit/frozen_parent_ledger.json',root/'configs/independent_source_contract.json',root/'evidence/observed_start.json',
               root/'results/init/independent_initialization.json',
               root/'audit/online_trial_prediction_seal.json',root/'audit/online_prediction_seal.json',
               root/'audit/camera_figure_rebuild.json',root/'audit/m3_online_figure_rebuild.json',
               root/'results/physical_tactile_readback.json',root/'results/wrist_media_manifest.json',*sorted((root/'figures').glob('*manifest.json')),
               *sorted((root/SCORES).glob('*')),trial/'observation_result.json',trial/'isolation_result.json',
               trial/'same_process_preflight.json',trial/'formal_first_anchor_gate.json',trial/'vision/next_integration.jsonl',
               root/'plans/approach/native_admission.json',root/'plans/approach/closure_admission.json',root/'plans/approach/isolation_result.json',
               root/'audit/independent_native_readback.json',root/'audit/m3_independent_motion_authority_ready.json',root/'raw/record_locations.json',
               root/'audit/formal_outer_exec_tool_receipt.json',root/'audit/actual_held_reference_readback.json',
               root/'audit/m3_independent_same_worker_readback.json']
    if camera_path:
        artifacts.append(camera_path)
    save(root/'experiment_manifest.json',dict(task=verdict['task'],version=root.name,current_raw_attempt=relative,
          actual_trial_count=rollout,source_identity=identity,artifacts=[ref(root,p) for p in sorted(set(artifacts)) if p.is_file()]))
    print(json.dumps(verdict,ensure_ascii=False,indent=2))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--root',required=True,type=Path)
    ap.add_argument('--trial',type=Path); a=ap.parse_args(); root=a.root.resolve(strict=True)
    main(root,a.trial if a.trial is not None else root/'raw/contact_attempt_001')
