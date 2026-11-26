"""Summarize reproduced tracking and bounded mechanism evidence."""
import argparse
import csv
import json
from pathlib import Path

from diagnose_contact_masks import digest, save


def read_json(root, path):
    return json.loads((root/path).read_bytes())


def publish(root):
    d='results/diagnosis'
    pixel=read_json(root,d+'/pixel_quality_receipt.json')
    tr=read_json(root,d+'/traced_affine_supervision.json')
    series=read_json(root,d+'/traced_subpixel_composition.json')
    with (root/d/'pixel_quality_full.csv').open(newline='', encoding='utf-8-sig') as f:
        rows={int(r['frame_id']):r for r in csv.DictReader(f) if r['method']=='V1'}
    trace=tr['focused']
    selected=(279,340,341,344,345,621,802,803,999,1000,1012)
    table=[]
    for f in selected:
        a=rows[f]
        change=trace.get(str(f),{}).get('V1',{}).get('archived_candidate_raster_changed_pixels')
        table.append(f"| {f} | {float(a['sim_time_s']):.3f} | {a['last_detector_anchor']} | {float(a['mask_iou']):.4f} | "
                     f"{int(a['tp_px']):,} / {int(a['fp_px']):,} / {int(a['fn_px']):,} | "
                     f"{'截断' if a['fov_truncated']=='True' else '完整投影入画'} | {change if change is not None else '—'} |")
    counter=pixel['by_method']['V1']
    f341=trace['341']['V1']
    f803=trace['803']['V1']
    f1000=trace['1000']['V1']
    f999=trace['999']['V1']
    i803=f803['inlier_counts']
    q1ref='source_snapshot/frozen_visual/quality_gate.py'
    trackref='source_snapshot/frozen_visual/tracking_algorithms.py'
    shape=next(x['observations'][-1] for x in series['windows']
               if x['method']=='V1' and x['start']==790 and x['end']==815)
    g=f803['max_affine_u_v_shift_in_prior_mask_px']
    report=f"""# P2 封存接触序列跟踪失配诊断

两种方法各有 **799 个合格候选和 214 个不合格候选**。不合格区间为 341–344 和 803–1012，13 个接触曝光全部落在第二段。冻结回放保留检测接收顺序，状态和掩码与原件逐帧对账。独立像素核验完成 {pixel['total_rows']} 条候选，缺失完整投影比例的 {counter['null_full_projection_ratio_count']} 次曝光维持空值，原生可见掩码继续评分。接触、物体和掩码标签仅用于离线诊断。

## 误覆盖与漏覆盖

IoU 诊断门槛为 0.50。相机姿态差异取自实际观测参数。候选与可见掩码中心的二维差值属于像素误差。逐帧表额外记录面积比、像素精确率、召回率、质心和误差像素范围。两个 error_rasters 文件保存每帧 FP/FN 位图，格式及按帧解包方式见回执。

| 曝光 | 仿真时间 s | 最后锚点 | IoU | TP / FP / FN px | 图像视场 | 本次候选变化 px |
|---|---:|---:|---:|---:|---|---:|
{chr(10).join(table)}

## 首次短暂失配

第 279 帧接收了实际检测锚点。第 341 帧变换的 {f341['inlier_counts']['total']} 个内点在前后图中均落在离线可见目标像素上。实际拟合和栅格随曝光更新，本次变化 {f341['archived_candidate_raster_changed_pixels']} px。到第 341 帧已出现 2,471 个误覆盖及 2,756 个漏覆盖像素。局部匹配通过时全区域仍可失配。第 345 帧接收新的实际锚点后，参考切换到当前检测掩码，IoU 回到 0.7571。此段发生在夹指接触前，完整投影位于原生图内。

## 持续失配与栅格重复

第 621 帧最后一个有效检测锚点的 IoU 为 0.9214。每种方法有 {counter['same_pred_raster_different_rgb']} 次相邻曝光的 RGB 和深度均变化而候选栅格相同，最长相同段为 741–936 帧。记录了旧参考、计算配对、前后向状态、内点、残差和仿射。{tr['observed_rows']} 条观察记录的参考 ID 与原始日志对应，{tr['exact_affine_raster_rebuilds']} 次按原方向和最近邻采样复算的仿射位图及几何结果均核对通过。

第 803 帧相比参考第 802 帧，RGB 有 {f803['rgb_changed_pixels']:,} px 变化，轴向深度有 {f803['depth_changed_pixels']:,} px 数值变化，相机平移 {f803['camera_translation_mm']:.4f} mm。浮点仿射在上一帧预测域的最大横纵分量位移为 {g[0]:.3f} / {g[1]:.3f} px。最近邻重采样给出与上一帧相同的位图，引用状态确实更新到第 803 帧。第 790–815 帧的浮点仿射在旧掩码质心上顺序复合后，位移分量达 ({shape['float_center_shift'][0]:.3f}, {shape['float_center_shift'][1]:.3f}) px，该段逐帧实际递推位图的质心位移均为 0。这是次像素变化无法累积为栅格移动的直接诊断。复合仿射只用于离线数值核对。

第 803 帧的 {i803['total']} 个内点中有 {i803['outside_target_at_both']} 个在前后帧均位于离线可见区域之外。V2 稠密重投影仍保留整个候选，世界中一致的投影表面也可能来自背景。第 999 帧的仿射几乎为单位变换，实际 RGB 仅有 {f999['rgb_changed_pixels']} px 变化，近静止时的相同栅格符合相邻观测几何。第 1000 帧出现 {f1000['archived_candidate_raster_changed_pixels']} 个栅格变化像素，随后仍逐帧更新参考且位图保持相同。接触期误覆盖多于漏覆盖。第 1000 帧预测 10,846 px、图内可见 8,044 px，误覆盖 4,970 px、漏覆盖 2,168 px。

跟踪器第 188–247 行在预测区内选点、检查 LK 前后向误差、用局部相似变换对整个上一帧掩码做最近邻重采样。第 269–299 行依据上一帧预测区的深度表面检查几何一致性。第 379–397 行负责失败、替换状态及更新时间。原日志无失败回退，直接复算和引用追踪未发现方向颠倒、缓存引用错误、过期帧替代或遗漏参考更新的证据。裁切、失去重新锚定和局部形状模型的贡献仍缺少受控对照。 [跟踪器冻结源码]({root/trackref}:188)

## Q1 的量测覆盖范围

- 第 51–64 行从掩码外有界环形区域依据锚点颜色和轴向深度邻接查找候选。第 67–102 行要求该边历史触边、当前间隙增长和向内的连通支持。接触期持续触及底边，没有有效重新显露边。第 803、1000 帧的外部支持为 8,439、8,282 px，重新显露边均为空。 [Q1 冻结源码]({root/q1ref}:51)
- 第 141–185 行对当前证据有效、没有等待新锚点且无重新显露触发的候选记录 no_admitted_coverage_risk_cue。该范围未检查预测区内的目标归属。Q-age 同时检查当前证据和最后检测锚点时间。接触期取用当前 RGB-D 的仿真年龄为 0 s，距最后检测锚点已超过 25 s。 [Q1 冻结源码]({root/q1ref}:141)
- 第 69–82 行量测掩码内深度范围和有效支持。第 341、803、1000 帧的掩码深度覆盖率均为 1.0，背景也可提供合法深度。 [深度统计定义]({root/trackref}:69)

## 最小修正分支依据

已核验的实现行为符合冻结规则。区域身份支持不足，依据选择分支 B，保留候选生成和跟踪历史。辅助离线诊断只用实际已交付检测掩码和外部固定环进行颜色统计。第 1000 帧仅判断锚点色阶出现时，约 99.8% 的正确覆盖像素及 100% 的误覆盖像素都命中。比较锚点区内外归一色阶频率时，约 72.7% 的正确覆盖和 0% 的误覆盖像素属于区内相对富集色阶。该代表帧诊断支持继续检查区内外的对比信息。Q2 的特征和参数另有预登记。此诊断未选其阈值。

[逐帧数据](../results/diagnosis/pixel_quality_full.csv) · [像素对账](../results/diagnosis/pixel_quality_receipt.json) · [变换及参考复核](../results/diagnosis/traced_affine_supervision.json) · [次像素核验](../results/diagnosis/traced_subpixel_composition.json) · [辅助颜色诊断](../results/diagnosis/observed_appearance_probe.json) · [图表来源](../figures/F01_manifest.json)
"""
    out=root/'reports/P2_跟踪失配机制诊断.md'
    with out.open('x',encoding='utf-8') as f:
        f.write(report)
    entry=['results/baseline/causal_replay_receipt.json','results/baseline/prefix_consistency.json',
           d+'/pixel_quality_receipt.json',d+'/pixel_quality_full.csv',d+'/traced_affine_supervision.json',
           d+'/traced_subpixel_composition.json',d+'/observed_appearance_probe.json',
           'figures/F01_manifest.json',str(out.relative_to(root)),q1ref,trackref]
    save(root/'audit/P2_diagnosis_receipt.json',dict(status='DIAGNOSIS_COMPLETE_OBSERVATION_MODEL_AND_GATE_SCOPE',
        branch='B_REGION_SUPPORT_GATE_ON_IDENTICAL_CANDIDATES',
        no_explicit_archived_implementation_fault_supported=True,
        reason='deterministic nearest-neighbor recurrence, observation identity insufficiency, narrow Q1 reveal cue',
        exact_raster_readback_count=tr['exact_affine_raster_rebuilds'],
        diagnostics_sources={p:digest(root/p) for p in entry},
        diagnostic_iou_min=.5,new_renders=0,new_integrations=0,new_yolo_calls=0))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    publish(p.parse_args().root.resolve(strict=True))
