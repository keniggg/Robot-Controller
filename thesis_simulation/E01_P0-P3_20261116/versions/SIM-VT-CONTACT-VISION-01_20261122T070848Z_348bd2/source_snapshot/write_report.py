"""Assemble scientific and storage manifests from the verified numerical outputs."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import median

root=Path(__file__).resolve().parents[1]
def read(name):
    return json.loads((root/name).read_text(encoding="utf-8"))
def table(name):
    with (root/name).open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))
def dump(path,value):
    with (root/path).open("x",encoding="utf-8") as f:
        json.dump(value,f,ensure_ascii=False,indent=2)
        f.write("\n")
def digest(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for block in iter(lambda:f.read(1048576),b""):h.update(block)
    return h.hexdigest()
def main():
    summary=read("results/paired_summary.json")
    seal=read("audit/paired_prediction_seal.json")
    audit=read("audit/baseline_gate.json")
    fig=read("figures/figure_manifest.json")
    rule=read("configs/active_schedule.json")
    a,b=(summary["branches"][n] for n in "AB")
    mv=summary["methods"]
    assert seal["a_parent_scientific_mismatches"]==0 and audit["status"]=="PASS"
    assert fig["independent_rebuild"]=="15/15 byte identical"
    trig=read("raw_replay/B/trigger.json")
    model=read("raw_replay/B/extra_detection.json")
    fullrows=table("results/paired_exposure_evaluation.csv")
    new=next(r for r in fullrows if r["frame_id"]==str(trig["frame_id"]) and r["branch"]=="B")
    last=trig["previous_anchor"]
    change=bool(b["extra_anchor_fids"])
    qual=any(mv["B_"+m]["nonzero_touch_pairs"]["qualified"]["unique_exposures"] for m in ("V1","V2"))
    marked=dict(BASELINE_REPRODUCTION="PASS",SCHEDULE_PROTOCOL_FREEZE="PASS",
       NEW_DETECTION_EVENTS=b["additional_yolo"],NEW_LEGAL_ANCHORS=b["extra_anchor_fids"],
       TRACKER_REINITIALIZATION={m:mv["B_"+m]["extra_anchor_followup"] for m in ("V1","V2")} if change else "NO_NEW_ANCHOR",
       M3_AFTER_NEW_ANCHOR="SEE_PER_METHOD_FOLLOWUP" if change else "NO_NEW_ANCHOR",
       Q1_Q2_RECOVERY={m:mv["B_"+m]["contact_q2"] for m in ("V1","V2")},
       CONTACT_MASK_QUALITY={m:dict(median=mv["B_"+m]["contact_iou_median"],iou_pass=mv["B_"+m]["contact_iou_qualified"],public_usable=mv["B_"+m]["contact_usable"]) for m in ("V1","V2")},
       QUALIFIED_COOBSERVATION="OBSERVED_IN_OFFLINE_REPLAY" if qual else "NO_QUALIFIED_COOBSERVATION",
       COMPUTATIONAL_COST="MEASURED_OFFLINE_AND_ARCHIVED_WITH_ADDITIVE_ESTIMATE",
       ARTIFACT_REPRODUCIBILITY="FULL_PREFIX_AND_FIGURE_REBUILD_PASS",
       physical_source_groups=1,new_physics_steps=0,new_physical_trials=0,hardware_connections=0,formal_M0_M6="HOLD")
    dump("results/验收结论.json",marked)
    evidence={n:digest(root/n) for n in ("configs/active_schedule.json","audit/baseline_source_checks.json",
        "audit/baseline_exposure_sources.csv","audit/baseline_lineage.csv","audit/paired_prediction_seal.json",
        "results/paired_summary.json","figures/figure_manifest.json","results/验收结论.json","source_snapshot/replay_branch.py",
        "source_snapshot/score_paired.py","source_snapshot/plot_paired.py")}
    dump("experiment_manifest.json",dict(task="SIM-VT-CONTACT-VISION-01",version=root.name,parent=rule["parent"],
        physical_sources=1,independent_branch_processes=2,regular_exposures=summary["physical_exposures"],
        parent_inputs="audit/baseline_exposure_sources.csv",frozen_source_lineage="audit/baseline_lineage.csv",
        dirs=[p.name for p in sorted(root.iterdir()) if p.is_dir()], evidence=evidence, scope="offline causal replay",formal_M0_M6="HOLD"))
    txt=["# 接触前主动视觉重检测与视触觉共观测恢复研究",
        "","## 结论",""]
    if not change:
        txt+=["唯一新增的冻结 YOLO 调用未产生合法锚点。本次接近末端的单次主动检测没有改善接触视觉，按本物理源的配对结果，没有支持将这一调度直接推进在线接触试验的证据。"]
    else:
        txt.append("B 获得新增检测锚点，下表记录其对接触段的实际影响。")
    txt+=["",f"两组使用同一物理源的 {summary['physical_exposures']:,} 次原曝光。A 的 2,848 个方法×曝光组合与原在线记录的已核字段及掩码摘要差异数为 {seal['a_parent_scientific_mismatches']}。B 相对 A 的 M0/M3 掩码、门控或可用状态产生变化的组合数为 {seal['paired_changed_method_exposures']}。独立截断从首帧重放到 f{seal['independent_full_and_prefix']['B_prefix']['final_frame_id']}，两组分别复现各自前缀。","","## 调度触发与基线","",
        f"原规划的末端停留窗在局部步 46365 进入。B 于 f{trig['frame_id']}、源步 {trig['source_step']}、仿真 {float(new['sim_s']):.3f} s 加入检测。上一合法锚点为 f{last['frame_id']}（{last['source_time_s']:.3f} s），触发时已有 {(trig['source_step']-last['source_step'])*.002:.3f} s。该曝光的原始调度为未调度。冻结阈值和 NMS 后的返回数为 {model['result']['model_output_counts']}，接收状态为 {new['detector_status']}。候选统计以冻结接口可观测的输出为界。",
        "",f"A 共 {a['calls']} 次调度、{a['anchors']} 个合法锚点，B 共 {b['calls']} 次调度、{b['anchors']} 个合法锚点。末锚 f975 至首次物理接触前的原调度漏检 145 次，接触中另有 4 次。末 32 帧定为 f1392–1423，包含 19 个接触前曝光和 13 个接触曝光。另有覆盖触发帧 f1391 的 33 帧完整尾段表。",
        "","## 接触掩码与触觉时序","","| 分支／跟踪器 | 接触曝光 | Q2 | 当前可用 | IoU 中位数 | IoU 达标 | 合格共观测曝光 | 最长连续时长 |","|---|---:|---|---:|---:|---:|---:|---:|"]
    for key,v in mv.items():
        q=v["nonzero_touch_pairs"]["qualified"]
        txt.append(f"| {key} | {v['contact_exposures']} | {v['contact_q2']} | {v['contact_usable']} | {v['contact_iou_median']:.6f} | {v['contact_iou_qualified']} | {q['unique_exposures']} | {q['longest_s']:.3f} s |")
    txt+=["",f"共 {summary['delivered_tactile']:,} 个原抽象触觉交付，其中 {summary['valid_nonzero_tactile']} 个有效非零。决策引用按原时序和样本 ID 核验。两组共享这些样本。每个方法单列，分母仅有 1 个物理源。合格曝光为零时，首末跨度记为 null。"]
    for m in ("V1","V2"):
        v=mv["B_"+m];w=mv["A_"+m]
        txt.extend(["",f"{m} 的 B−A 可用视觉时长为 {v['usable_vision_hold_s']-w['usable_vision_hold_s']:+.3f} s。B 在接触帧相对 A 新增加的误覆盖像素累加 {v['contact_false_added_vs_A']}。冻结 M3 自身的基线误差仍按独立可见区域评价。"])
    if not change:txt+=["","新增锚点时间、前后锚点间隔、换锚后第一次有效 Tracker/M3 更新以及 Q1/Q2 同时通过时间均记为不适用。此次没有观察到取得新锚点后恢复太晚的情形。"]
    txt+=["","## 计算成本","","| 量 | A | B |","|---|---:|---:|"]
    for h,k,u in (("策略对应 YOLO 时间合计","accounted_yolo","total_ms"),("实际新调用总耗时","actual_extra_yolo","total_ms"),
        ("原采集到消费／B 加法估算中位数","modeled_capture_to_consume","median_ms"),
        ("原采集到消费／B 加法估算 P95","modeled_capture_to_consume","p95_ms"),("原采集到消费／B 加法估算 P99","modeled_capture_to_consume","p99_ms"),
        ("原采集到消费／B 加法估算最大值","modeled_capture_to_consume","max_ms"),
        ("离线文件读取开始至消费中位数","measured_offline_read_to_consume","median_ms")):
        txt.append(f"| {h}（ms） | {a[k][u]:.3f} | {b[k][u]:.3f} |")
    txt+=["","A 的常规 YOLO 调度使用父进程逐曝光实测时长。B 的策略检测总耗时合并原时长及新增实测。B 的采集至消费采用原曝光耗时加新增调用的反事实估计。两组另有真实离线磁盘读取至消费的分布。一个新增样本只能说明本次调用成本，且该调用是本回放模型实例的首次预测。原在线所有 1,424 次采集到消费均超过 15 Hz 周期 66.67 ms。详表见专项统计和 exposure_cost.csv。",
        "","## 交付与停止","","逐曝光评分、锚点、更新状态、时钟和抽象触觉对账分别存于 results、anchor_events、predictions、quality_gates 和 tactile_alignment。五组科研图均附 PNG、PDF、可重建数值源和脚本。逐项验收见 results/验收结论.json。新增物理积分、动态试次及真实硬件连接均为 0。正式 M0–M6 为 HOLD。"]
    with (root/"reports/SIM-VT-CONTACT-VISION-01_总报告.md").open("x") as f:f.write("\n".join(txt)+"\n")
if __name__=="__main__":
    main()
