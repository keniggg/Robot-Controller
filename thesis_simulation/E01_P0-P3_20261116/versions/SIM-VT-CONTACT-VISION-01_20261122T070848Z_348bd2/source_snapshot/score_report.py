"""Write the paired diagnostics report from verified scoring outputs."""
import json
from pathlib import Path
import sys

root=Path(sys.argv[1])
stats=json.loads((root / 'results/paired_summary.json').read_text())
a,b=[stats['branches'][br] for br in ('A','B')]
n=a['archived_capture_to_consume']['n']
lines=['# 接触期掩码、触觉因果对账与计算成本',
       '',f'本轮共有 {n:,} 次不同曝光，独立物理源组 1 个。A、B 分别持有冻结估计器状态，V1、V2 共享相同物理曝光。触觉时间线包含 {stats["delivered_tactile"]:,} 次有效交付，其中 {stats["valid_nonzero_tactile"]} 次有效非零。','',
       '## 调度与锚点','',
       f'A 使用 {a["calls"]} 条封存检测消息，B 共调度 {b["calls"]} 次。B 额外实际调用 {b["additional_yolo"]} 次，阈值与 NMS 后新增检测框 {b["extra_anchor_candidates"]} 个，新增合法锚点 {len(b["extra_anchor_fids"])} 个，新增未接收调用 {len(b["extra_miss_fids"])} 次。']
for rec in b['trigger_frames']:
    lines.append(f'B 在原曝光 f{rec["frame_id"]} 上新增推理，冻结检测调用实耗 {rec["additional_call_ms"]:.3f} ms。')
if not b['extra_anchor_fids']:
    lines.extend(['','本次触发未产生新锚点。相对上一锚点的更新间隔、该锚点后首次 Tracker/M3 更新、Q1/Q2 恢复，以及恢复是否过晚，均无事件可评价。'])
else:
    for method in ('V1','V2'):
        for x in stats['methods']['B_'+method]['extra_anchor_followup']:
            lines.append(f'{method} 新锚点 f{x["extra_anchor_frame"]}，{x["extra_anchor_s"]:.3f} s。与上一锚点 f{x["previous_anchor_frame"]} 相隔 {x["previous_anchor_interval_s"]} s。锚点帧掩码 IoU 为 {x["anchor_iou"]}，Q1/Q2 为 {x["anchor_q1"]}/{x["anchor_q2"]}。同锚后继首次 Tracker 有效、首次 M3 更新、首次公开有效曝光分别为 {x["first_tracker"]}、{x["first_m3"]}、{x["first_valid_q1_q2"]}。接触期仍依此锚点放行 {x["available_during_contact_from_this_anchor"]} 次。')
lines.extend(['','## 接触期配对','',
    '| 分支与方法 | 接触曝光 | Q1 / Q2 | IoU 中位 | IoU ≥0.50 | 公开可用 | 新增误扩张像素，相对 A |',
    '|---|---:|---|---:|---:|---:|---:|'])
for key,m in stats['methods'].items():
    med='缺测' if m['contact_iou_median'] is None else f'{m["contact_iou_median"]:.6f}'
    lines.append(f'| {key} | {m["contact_exposures"]} | {m["contact_q1"]} / {m["contact_q2"]} | {med} | {m["contact_iou_qualified"]} | {m["contact_usable"]} | {m["contact_false_added_vs_A"]} |')
lines.extend(['','误扩张逐曝光统计 B 新覆盖且落在独立目标真值之外的像素，最后一列为各帧之和。逐帧表另列 M3 相对同一分支 M0 的新增错误像素。监督来自封存的可见表面栅格，经帧 ID、源步、采集状态与文件摘要核对。','',
              '## 触觉与视觉时效','',
              '| 分支与方法 | 当前内部掩码 × 非零触觉 | 门放行的公开候选 × 非零触觉 | 当前内部 IoU 达标 × 非零触觉 | 合格曝光 / 唯一触觉 | 首末跨度 s | 总时长 / 最长连续时长 s |','|---|---:|---:|---:|---:|---:|---:|'])
for key,m in stats['methods'].items():
    t=m['nonzero_touch_pairs']; q=t['qualified']
    vals=[t[x]['unique_exposures'] for x in ('current_mask_and_nonzero','gate_allowed_and_nonzero','current_iou_pass_and_nonzero')]
    lines.append(f'| {key} | {vals[0]} | {vals[1]} | {vals[2]} | {q["unique_exposures"]} / {q["unique_tactile"]} | {q["first_to_last_exposure_span_s"] if q["first_to_last_exposure_span_s"] is not None else "null"} | {q["total_s"]} / {q["longest_s"]} |')
lines.extend(['',
    '内部掩码与非零触觉交叠计入的 14 个曝光包括仍在 0.200 s 诊断窗内的接触前最后一次曝光 f1410，以及接触期的 f1411–f1423。接触期掩码评价只对后 13 次曝光评分。',
    f'原始公开候选决策数为 {stats["archived_public_candidate_decisions_by_method"]}，A 按冻结取用条件逐决策复算后的不一致数为 {stats["A_archived_public_candidate_disagreements"]}。',
    '逐曝光触觉采用原始曝光开始前已收到且年龄 ≤0.040 s 的最近样本。另列同一源步决策原本取用的触觉 ID。配对以每个归档决策的仿真时刻为准，要求该触觉的采样和交付均早于或等于决策。各分支最近交付视觉的年龄上限为 0.200 s，新到达的不可用结果也会替换前一结果。A/B 的发布与消费使用各自独立的离线单调墙钟。',
    '公开候选要求两门放行、当前可用掩码和有效非零触觉。最终合格还要求曝光与决策时都发生许可的实际夹指接触，且曝光掩码独立 IoU ≥0.50。不同决策复用同一曝光或触觉样本各只计一次。持续时长从决策至下个物理边界，截断于视觉或触觉过期时点，不外推末帧。',
    '','## 增量计算成本','',
    '| 口径 | 调度或曝光数 | 总时长 s | 中位 ms | P95 ms | P99 ms | 最大 ms |','|---|---:|---:|---:|---:|---:|---:|'])
for name,series in [('A 原调度 YOLO 实测',a['archived_yolo']),('B 唯一新增 YOLO 实测',b['actual_extra_yolo']),
            ('B 全部调度 YOLO 记账',b['accounted_yolo']),('A 原采集至消费实测',a['archived_capture_to_consume']),
            ('B 原采集至消费加算估计',b['modeled_capture_to_consume']),
            ('A 离线读帧至消费实测',a['measured_offline_read_to_consume']),('B 离线读帧至消费实测',b['measured_offline_read_to_consume'])]:
    fmt=lambda v:'—' if v is None else f'{v:.3f}'
    lines.append('| '+' | '.join([name,str(series['n']),fmt(series['total_ms']/1000)]+[fmt(series[x]) for x in ('median_ms','p95_ms','p99_ms','max_ms')])+' |')
lines.extend(['',f'原采集至消费超过名义 15 Hz 周期 66.67 ms 的曝光为 {a["archived_over_15hz"]}/{n}。离线读帧至消费超过此周期的 A/B 曝光分别有 {a["offline_over_15hz"]}/{n}、{b["offline_over_15hz"]}/{n}。',
    '原调度 YOLO 来自本次复用的父试次墙钟。B 检测记账值按每次原推理实耗加实际新增推理汇总。B 采集至消费按原曝光耗时加对应帧新增检测耗时估计，未测得新调度实机或在线端到端延迟。A/B 文件回放另测哈希读取、冻结处理至模拟结果消费的进程墙钟，旧检测直接取消息。两次进程实测差还受并发负载、缓存和操作系统调度影响。'])
for method in ('V1','V2'):
    va=stats['methods']['A_'+method]; vb=stats['methods']['B_'+method]
    delta=vb['usable_vision_hold_s']-va['usable_vision_hold_s']
    cdelta=vb['nonzero_touch_pairs']['qualified']['total_s']-va['nonzero_touch_pairs']['qualified']['total_s']
    lines.append(f'{method} 全程可用视觉维持时间 A/B 分别为 {va["usable_vision_hold_s"]:.3f}/{vb["usable_vision_hold_s"]:.3f} s，增量 {delta:+.3f} s。与非零触觉重叠的合格时长增量为 {cdelta:+.3f} s。')
(root/'reports/专项统计.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')

