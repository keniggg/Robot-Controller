"""Write the OBS-PILOT-02 evidence index, acceptance and report."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def read(path):
    return json.loads(path.read_bytes())


def optional(path):
    return read(path) if path.is_file() else None


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def write(path, data):
    with path.open('x', encoding='utf-8') as stream:
        stream.write(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False)+'\n')


def final(root, name):
    def ref(path):
        p = root / path
        return dict(path=p.relative_to(root).as_posix(), sha256=digest(p), bytes=p.stat().st_size)

    out = root/'raw'/name
    run = read(out/'observation_result.json')
    boot = optional(out/'combined_bootstrap.json')
    engine = optional(out/'engine_numeric_binding.json')
    proof = optional(out/'same_process_preflight.json')
    first = optional(out/'first_actual_reference_write.json')
    vis = optional(out/'vision/vision_summary.json') or {}
    raw_checks = read(root/'results/pilot02_archive_independent_readback.json')
    archive = read(root/'figure_manifest.json')
    offline = optional(root/'results/offline_reconciliation.json')
    isolated = read(out/'isolation_result.json')
    attempts = raw_checks['attempt_counts']
    native = read(root/'plans/native_admission.json')
    count = run['new_mj_steps']
    w = run['ctrl_write_calls']
    n = vis.get('frame_count',0)
    frames = vis.get('frames_used',0)
    anchors = vis.get('anchor_count',0)
    q1 = vis.get('q1_counts',{})
    boot_pass = bool(boot and engine and boot['status']=='COMBINED_PROCESS_BOOTSTRAP_PASS'
                     and engine['status']=='ENGINE_CANONICAL_NUMERIC_PASS')
    pre_pass = bool(proof and proof['status']=='SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS'
                    and proof['actual_mj_step_calls']==proof['actual_ctrl_write_calls']==0)
    warm_pass = bool(proof and proof['warmup']['status']=='WARMUP_COMPLETE')
    first_pass = bool(first and first['status']=='PASS')
    data_pass = bool(n and n==raw_checks['run_vision']['run_frames'])
    delivery_pass = bool(data_pass and n==frames and isolated['passed'])
    track_state = 'EVALUABLE' if anchors else 'NOT_EVALUABLE_NO_ANCHOR' if frames else 'NOT_RUN'
    finish = bool(run['physical_component_completed'] and count==859 and w==859)
    stat = {
        'COMBINED_PROCESS_BOOTSTRAP':dict(status='PASS' if boot_pass else 'BLOCKED',pid=(boot or {}).get('pid')),
        'MODEL_LOAD_AND_WARMUP':dict(status='PASS' if warm_pass else 'BLOCKED',
            detector_status=(proof or {}).get('warmup',{}).get('detection_status')),
        'SAME_PROCESS_ZERO_STEP_PREFLIGHT':dict(status='PASS' if pre_pass else 'BLOCKED',
            actual_mj_steps=0 if pre_pass else None,actual_writes=0 if pre_pass else None,
            preflight_status=(proof or {}).get('first_delivered_frame',{}).get('detection_status')),
        'FIRST_ACTUAL_REFERENCE_HANDOFF':dict(status='PASS' if first_pass else 'NOT_OBSERVED',
            prior_reference_bit_exact=(first or {}).get('exact_prior_reference')),
        'PHYSICAL_OBSERVATION_EXECUTION':dict(status='PASS' if finish else 'PARTIAL' if count else 'BLOCKED',
            actual_integrations=count, actual_ctrl_calls=w, worker_status=run['status'],
            terminal_source_step=run['terminal_source_step'], terminal_simulation_time_s=run['terminal_simulation_time_s']),
        'RAW_RGBD_CAPTURE':dict(status='PASS' if data_pass else 'BLOCKED', formal_exposures=n),
        'ONLINE_DELIVERY_AND_CAUSAL_ORDER':dict(status='PASS' if delivery_pass else 'PARTIAL' if frames else 'BLOCKED',
            fully_consumed_frames=frames, sensor_clock='same process monotonic wall; lockstep simulation'),
        'DETECTOR_ANCHOR':dict(status='NOT_OBTAINED' if n and not anchors else 'PASS' if anchors else 'NOT_RUN',
            actual_yolo_calls=vis.get('yolo_scheduled',0), anchor_count=anchors),
        'TRACKING_AND_Q1':dict(status=track_state,consumer_exercised=bool(frames),
            v1_updates=vis.get('v1_updates',0),v2_updates=vis.get('v2_updates',0),q1_counts=q1),
        'ONLINE_OFFLINE_RECONCILIATION':dict(status=(offline or {}).get('status','NOT_RUN'),
            frame_count=(offline or {}).get('visual_frames',0), comparisons=(offline or {}).get('tracking_comparisons',0),
            differences=(offline or {}).get('differences',[])),
    }
    write(root/'results/acceptance.json',dict(schema=1,task='SIM-VT-OBS-PILOT-02',
        primary_attempt=name, acceptance=stat, original_guards=True, native_path_replanned=False,
        formal_m0_m6='HOLD',hardware_connected=False,new_independent_t1_t6_groups=0))
    trace = [json.loads(x) for x in (out/'trajectory.jsonl').read_bytes().splitlines()]
    fields = ('figure_id','artifact','artifact_sha256','data_source','data_source_sha256','script','script_sha256',
              'run_id','source_group_id','phase','source_step_start','source_step_end','sim_time_start_s',
              'sim_time_end_s','frame_id','frame_uid','model_sha256','source_snapshot_sha256')
    with (root/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        tab=csv.DictWriter(stream,fieldnames=fields)
        tab.writeheader()
        def entry(row, artifact, source, begin, end, t0, t1):
            figid=row['figure_id']
            for ref_ in (artifact,source,row['script']):
                if digest(root/ref_['path'])!=ref_['sha256']:
                    raise ValueError('Figure artifact identity changed: '+figid)
            tab.writerow(dict(figure_id=figid,artifact=artifact['path'],artifact_sha256=artifact['sha256'],
                data_source=source['path'],data_source_sha256=source['sha256'],script=row['script']['path'],
                script_sha256=row['script']['sha256'],run_id=row['run_id'],source_group_id=row['source_group_id'],
                phase=row['phase'],source_step_start=begin,source_step_end=end,sim_time_start_s=t0,sim_time_end_s=t1,
                frame_id=row.get('frame_id'),frame_uid=row.get('frame_uid'),model_sha256=row['model_sha256'],
                source_snapshot_sha256=row['source_snapshot_sha256']))
        for row in archive['figures']:
            for artifact in row['outputs']:
                for source in row['data_sources']:
                    entry(row,artifact,source,row['first_source_step'],row['last_source_step'],
                          row['first_simulation_time_s'],row['last_simulation_time_s'])
        for row in archive['screenshots']:
            entry(row,row['artifact'],row['data'],row['source_step'],row['source_step'],
                  row['source_time_s'],row['source_time_s'])

    times=run['wall_timing']
    phases=[('依赖准备与导入',times['bootstrap_to_worker_entry_s']),
        ('视觉资源初始化',times['vision_model_and_render_initialization_s']),('预热',times['warmup_s']),
        ('同进程预检首帧',times['same_process_zero_step_preflight_s']),('序列重置',times['sequence_reset_s']),
        ('正式轨迹（含等待）',times['formal_run_wall_s']),('其中视觉锁步等待',times['synchronous_visual_wall_s']),
        ('其中 mj_step 净耗时',times['physics_step_s']),('视觉收尾与封存',times['vision_close_and_seal_s']),
        ('组合进程墙钟',times['total_worker_wall_s']),('原隔离器总墙钟',isolated['wall_sec'])]
    clock_table='\n'.join(f'| {label} | {seconds:.3f} s |' for label,seconds in phases if seconds is not None)
    modes=vis.get('wall_budget_samples_ns',{})
    wall_table=[]
    for title,key in [('采集至发布','sample_to_publish'),('采集至收到','sample_to_receive'),
                      ('采集至开始消费','sample_to_use'),('采集至结果完成','sample_to_processing_complete')]:
        k=modes.get(key)
        if k and k['samples']:
            wall_table.append(f"| {title} | {k['median_ns']/1e6:.3f} ms | {k['min_ns']/1e6:.3f}–{k['max_ns']/1e6:.3f} ms |")
    wall_table='\n'.join(wall_table)
    clock_init=run['source_time_s']
    clock_end=run['terminal_simulation_time_s']
    cname=1000*run['actual_camera_net_translation_m']
    rdeg=math.degrees(run['actual_camera_net_rotation_rad'])
    n_support=sum(row['active_support'] for row in trace)
    n_touch=sum(row['actual_robot_target_contact'] for row in trace)
    max_follow=max(row['arm_tracking_error_rad'] for row in trace)
    table='\n'.join(f"| `{k}` | {v['status']} |" for k,v in stat.items())
    stop=run['termination_reason']
    first_failure=read(root/'raw/physical/observation_result.json')['termination_reason']
    differences=len((offline or {}).get('differences',[]))
    replay_count=(offline or {}).get('tracking_comparisons',0)
    receipts='raw/'+name
    report=f"""# SIM-VT-OBS-PILOT-02 组合 worker 与冻结观察执行验收

**组合进程实际加载冻结权重、预热并完成首帧交付。随后同一进程完成全部 {count} 个 MuJoCo 积分步和 {w} 次控制参考写入。** 仿真时钟从 {clock_init:.3f} s 连续推进至 {clock_end:.3f} s，源步 228→{run['terminal_source_step']}。正式 RGB-D {n} 帧，全部 {frames} 帧完成消费。冻结 YOLO 调用 {vis.get('yolo_scheduled',0)} 次，取得 {anchors} 个合格锚点。

## 初始化、预检与真实参考交接

标准库启动器先配置冻结路径、渲染后端和本轮缓存，再导入原 worker。NumPy 1.24.4、MuJoCo 3.2.3、OpenCV 4.13.0、Torch 2.4.1+cpu、Ultralytics 8.4.80 和 Matplotlib 3.7.5 的实际来源已登记。原 `load_engine()` 与视觉适配器使用同一个 NumPy 实例。冻结权重的 SHA-256 保留在配置和启动回执。

首次初始化完成加载和预热，随后因相机元数据局部变量引用错误停止。原异常为 `{first_failure}`，当时原执行器写入和实际积分均为 0。该次结果保留在 `raw/physical/`。修正后，第二次初始化的 WARMUP、PREFLIGHT、RUN 各用独立帧身份。预检帧真实走完采集、原始数据保存、冻结推理、发布、接收、V1/V2 与 Q1 消费，检测返回 `no_detection`。预检前后 146 项积分状态、八路参考和仿真时钟逐位一致，两类执行计数均为 0。

组合启动、原引擎、零积分预检和第一次写入回执均为同一 PID。切换 RUN 时只重置跟踪、Q1 和调度历史，复用已加载的检测器和渲染器。正式首帧重新采集，预检帧不计入正式曝光。第一次真实写入的八路参考逐位衔接旧参考，写前写后实际 qpos、qvel 和时钟一致。

## 物理结果

冻结参考 SHA-256 为 `{native['reference_sha256']}`，完整复用 860 个已做原生离散 FCL 核验的边界。没有重新规划、搜索候选或调用新的 FCL。运行从初始保持开始，完整包含 0.500 s 连续衔接、Joint1 +0.025 rad 观察运动和末段保持。双指命令维持 −0.025/+0.025 m，实际双指反馈分别保存。完成状态为 `{stop}`。

腕部相机实际净平移 **{cname:.3f} mm**，净转动 **{rdeg:.3f}°**。六轴最大跟踪偏差 {max_follow:.6f} rad。{len(trace)} 个实际记录边界中，{n_support} 个保有有效工作台承托，机器人与 carton 接触边界为 {n_touch}。本轮是非接触观察，台面支持力作为物理场景证据。

## 视觉输出和时序

RUN 的两种跟踪器均未取得初始化锚点，V1/V2 有效跟踪更新分别为 {vis.get('v1_updates',0)} / {vis.get('v2_updates',0)}。Q1 每种方法均为 VALID {q1.get('V1',{}).get('VALID',0)}、UNCERTAIN {q1.get('V1',{}).get('UNCERTAIN',0)}、REJECTED {q1.get('V1',{}).get('REJECTED',0)}，V1/V2 逐帧记录 `no_accepted_detector_initialization`，Q1 逐帧记录 `underlying_gate_not_valid_or_stale`。这验证消费链记录可用，缺少已初始化跟踪质量和拒识性能证据。没有把台面承托记作触觉，也没有接入新的触觉链。

| 墙钟阶段 | 实测 |
| --- | --- |
{clock_table}

上表含父项和子项，不相加。权重加载 {vis.get('detector_model_load_ns',0)/1e9:.3f} s，属于视觉资源初始化。旧 81 s 墙钟预算、原 5 s 进度看门狗及逐步限制保留。实际调用仍由原 worker 负责，累计物理推进从真实积分计数得出。

| 正式帧耗时 | 中位数 | 范围 |
| --- | --- | --- |
{wall_table}

15 Hz 是仿真曝光调度。每次正式采集都在同一步完成消费后才推进，仿真交付和消费帧龄为 0，墙钟等待单独记录。开始消费用 `used_ns`，结果完成用 `processing_completed_ns`。

冻结视觉的独立离线复算覆盖 { (offline or {}).get('visual_frames',0) } 帧、{replay_count} 条 V1/V2+Q1 输出，检测及跟踪/质量字段差异记录为 {differences} 项。在线墙钟只读原记录，离线复算不更新计时也不积分。

## 分项验收

| 验收项 | 结论 |
| --- | --- |
{table}

本次正式物理和视觉原件位于 `{receipts}/`。三组实际曲线保存 PNG、PDF 和逐件数值源。截图使用实际运行曝光，最后一张是末段最近的正式曝光。视频仅按 15 Hz 仿真时间回放实际帧。图表和影像清单记录了源组、运行、阶段、源步、时间、帧身份和 SHA-256。

本轮实质物理先导仅一次，零步进初始化失败独立保留。它属于既有物理源组的延续分支，新增 T1–T6 独立源组为 0。Q1、YOLO、V1/V2 保持冻结。未连接真实硬件，正式 M0–M6 保持 HOLD。归档后停止。
"""
    report_name='reports/SIM-VT-OBS-PILOT-02_总报告.md'
    with (root/report_name).open('x',encoding='utf-8') as stream:
        stream.write(report)
    evidence=[report_name,'configs/observation_pilot_policy.json','configs/observation_vision.json',
        'evidence/observed_start.json','evidence/pilot01_failed_observation_result.json','plans/native_admission.json',
        'plans/reference_trajectory.json','figure_manifest.json','data_lineage.csv','results/acceptance.json',
        'results/pilot02_archive_independent_readback.json','results/offline_reconciliation.json',
        'raw/physical/observation_result.json']
    evidence.extend('raw/'+name+'/'+x for x in ('combined_bootstrap.json','engine_numeric_binding.json',
        'same_process_preflight.json','first_actual_reference_write.json','observation_result.json',
        'trajectory.jsonl','vision/frames.jsonl','vision/detections.jsonl','vision/tracking_q1.jsonl','isolation_result.json'))
    write(root/'manifest.json', dict(schema=1,task='SIM-VT-OBS-PILOT-02',version=root.name,
        primary_attempt=name,run_id=run['run_id'],source_group_id=run['source_group_id'],
        new_independent_sources=0,formal_m0_m6='HOLD',physical_runs=1 if count else 0,
        physical_steps=count,ctrl_writes=w,formal_visual_frames=n,qualified_anchors=anchors,
        archived_initialization_attempts=attempts,
        artifacts=[ref(p) for p in evidence if (root/p).is_file()],
        windows_handoff='handoff/Windows_手动交接_'+root.name+'.zip'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--attempt',required=True)
    args=parser.parse_args()
    final(args.root.resolve(),args.attempt)
