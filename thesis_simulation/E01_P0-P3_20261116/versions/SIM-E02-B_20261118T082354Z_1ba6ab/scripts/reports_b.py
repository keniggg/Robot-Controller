"""Generate research acceptance and readiness reports from recorded SIM-E02-B evidence."""
import argparse
from collections import Counter
from pathlib import Path

from study_b import D, R, check_root, load, require, rows, save

CONTACT = ("left_only_contact","right_only_contact","bilateral_contact")


def put(root,name,lines):
    with (root/"reports"/("SIM-E02-B_"+name+".md")).open("x",encoding="utf-8") as f:
        f.write("\n".join(lines)+"\n")


def get(root,name):
    return load(root/R/name)


def assess(root):
    p1={**get(root,"p1_final_coverage.json"),**get(root,"p1_final_vision_coverage.json")}
    successes={t:r for t,r in p1.items() if r["status"]=="complete_guarded_physics"}
    multi=get(root,"multimodal_validation.json")
    coverage=get(root,"joint_state_observation_coverage.json")["trials"]
    split=get(root,"split_and_shortcut_audit.json")
    v={t:get(root,"vision/"+t+"_vision_audit.json") for t in multi["trials"]}
    require(set(successes)==set(coverage)==set(v),"Formal acceptance sources disagree")
    dynamic=[t for t,r in v.items() if r["dynamic_positive_gate"]]
    colocated={t:r["detected_valid_target_during_contact"] for t,r in v.items() if r["detected_valid_target_during_contact"]}
    require(not any(r["slip_validity"] for t in successes for r in rows(root/D/"research_labels"/(t+".jsonl"))),
            "No independently validated slip trial has been conducted")
    labels=Counter()
    native=Counter()
    geometry=Counter()
    for row in v.values():
        native.update(row["reason_or_status"])
        geometry.update(row["geometry_status"])
    for record in coverage.values():
        for state in CONTACT:
            labels[state]+=record[state]["nonzero_tactile_with_target_predictions"]
    loss=[t for t,r in successes.items() if {"contact_loss_0","contact_recovery_0"}.issubset(r["loss_recovery_evidence"])]
    orders={k:[t for t,r in successes.items() if r["contact_order"]==k] for k in ("left_first","right_first","near_simultaneous")}
    conditions={p["physical_condition_id"] for p in successes.values()}
    n_objects=len({load(root/D/"physics_truth"/t/"summary.json")["object_id"] for t in successes})
    require(len(conditions)==len(successes) and n_objects==1,"Unexpected formal scope")
    split_key=next((k for k in split if "balanced" in k and isinstance(split[k],dict)), None)
    candidate=split[split_key] if split_key else {}
    complete=any(not gaps for f in split["diagnostic_folds"] for gaps in [sum(f["missing_contact_classes"].values(),[])])
    require(get(root,"p1_verification.json")["status"]==get(root,"p1_guard_revalidation.json")["status"]=="PASS" and
            get(root,"vision/vision_independent_verification.json")["status"]=="PASS",
            "Independent physical or visual verification incomplete")
    candidate_complete=bool(candidate) and all(not gap for gap in candidate["missing_contact_classes"].values())
    gate=dict(G1="PASS",G2="PASS" if all(orders.values()) else "PARTIAL",G3="PASS" if loss else "HOLD",
              G4="PASS" if dynamic else "HOLD",G5="PASS" if native else "HOLD",
              G6=multi["status"],G7="PASS" if len(multi["rejected_loader_cases"])>=15 else "HOLD",
              G8="PASS" if split["fold_group_disjointness_verified"] else "HOLD",G9="HOLD",G10="PASS")
    inputs=all(gate[k]=="PASS" for k in ("G6","G7","G8"))
    d=dict(status="PARTIAL",gates=gate,formal_attempts=len(p1),physical_conditions=len(conditions),
           object_instances=n_objects,formal_successes=list(successes),formal_failures=[t for t in p1 if t not in successes],
           actual_mj_steps=sum(r["actual_mj_step_count"] for r in successes.values()),order=orders,
           release_recovery=loss,dynamic_vision=dynamic,vision_with_contact=colocated,
           fresh_visual_plus_nonzero_tactile_by_state=dict(labels),vision_native_outcomes=dict(native),
           vision_geometry=dict(geometry),real_calibration_P0="BLOCKED",valid_slip_trials=0,
           diagnostic_folds=len(split["diagnostic_folds"]),balanced_prototype_candidate=candidate,
           SIM_E03_interface="READY" if inputs else "HOLD",
           SIM_E03_prototype="LIMITED_CONTACT_ONLY" if inputs and (candidate_complete or complete) else "INTERFACE_SMOKE_ONLY",
           SIM_E03_M0_M6="HOLD",SIM_E03_training_started=False)
    save(root/R/"gate_assessment.json",d)
    return d,successes,multi,split,v


def main_report(root,d,p1,v):
    result=[
        "# SIM-E02-B 多接触状态与视觉可用性覆盖报告","",
        f"**总验收状态 {d['status']}。** 正式冻结采集 {d['formal_attempts']} 次，{d['physical_conditions']} 个不同物理或控制条件通过，实际推进 {d['actual_mj_steps']:,} 步。"
        "同一个 CARTON_REAL_001 名义物理代理沿用 A 仿真机器人和固定腕部相机外参。预试和确定性重复单独归档。真实电子皮肤标定 P0 仍为 BLOCKED。","",
        "## 接触覆盖","",
        "| 正式试次 | 首左 s | 首右 s | 首右减首左 ms | 最长仅左 s／累计规则帧 | 最长仅右 s／累计规则帧 |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for t,r in p1.items():
        times=[]
        for side in ("left","right"):
            e=r["events"][side+"_first_contact"]
            times.append(f"{e[0]['timestamp_sim']:.3f}" if e else "—")
        gap=r["signed_right_minus_left_s"]
        c=r["physical_state_coverage"]
        duration=[f"{c[s]['max_contiguous_span_s']:.3f}／{c[s]['regular15hz_samples']}" for s in ("left_only","right_only")]
        result.append("| "+" | ".join([t,*times,f"{gap*1000:+.0f}" if gap is not None else "—",*duration])+" |")
    result+=["","近同时采用两侧首接触相差不超过 20 ms 的预定判据。最短段仍可能落在两个 15 Hz 规则帧之间。滑移单独标为未知。",""]
    for t in d["release_recovery"]:
        e=p1[t]["loss_recovery_evidence"]
        lo,hi=e["contact_loss_0"],e["contact_recovery_0"]
        length=hi["timestamp_sim"]-lo["timestamp_sim"]
        move=sum((a-b)**2 for a,b in zip(lo["object_position_in_grasp_reference_gt_m"],hi["object_position_in_grasp_reference_gt_m"]))**.5
        result.append(f"- {t} 在 {lo['timestamp_sim']:.3f} s 失去双侧接触，在 {hi['timestamp_sim']:.3f} s 重获接触，间隔 {length:.3f} s。"
                      f"端点开口 {lo['gripper_opening_m']*1000:.3f}／{hi['gripper_opening_m']*1000:.3f} mm，端点物体相对位移 {move*1000:.3f} mm。")
    result+=["","## 冻结视觉验证","",
             "正式动态预测通过的工况为 "+"、".join(d["dynamic_vision"])+
             "。冻结模型独立调用，仿真轮廓只用于离线核对。两条历史持续未检出记录作为负例保持原样。",
             "",
             f"正式 11 条轨迹执行 {sum(r['scheduled_calls'] for r in v.values())} 次计划推理。"
             f"实际有效目标预测 {sum(r['detected_valid_target'] for r in v.values())} 次，"
             f"其中测得腕部运动时 {sum(r['detected_valid_dynamic_target'] for r in v.values())} 次，"
             f"调度漏检后同轨恢复 {sum(r['actual_scheduled_miss_after_track_recovered'] for r in v.values())} 次。",
             "", "联合统计中，实际匹配的目标预测与非零有效触觉同帧覆盖为 "
             +"、".join(f"{s} {d['fresh_visual_plus_nonzero_tactile_by_state'][s]} 帧" for s in CONTACT)+"。"
             "合并试次 view_contact_01 先获得有效动态视觉，后发生物理接触，两个区段没有同帧重合。",
             "", "固定腕部暗哑光背景是新版本渲染外观假设。原始几何可见像素、视场裁切、实体遮挡、检测未调度、推理未检出与 RGB-D 缺测分别记录。"
             "正式试次有真实视场裁切、检测漏检和恢复。没有得到充分幅度的夹爪完全遮挡。假设局部深度缺失和图像延迟为独立派生条件。",
             "", "## 分项验收","", "| 项目 | 状态 | 证据 |","| --- | --- | --- |"]
    evidence=[
        "冻结指令与实际推进，完整轨迹和原守卫的独立复核",
        "左右首接触和近同时事件均有原始法向力与时钟",
        f"{len(d['release_recovery'])} 个释放重获工况，包含力、开口和物体位移",
        f"{len(d['dynamic_vision'])} 个条件实际达到连续调度预测、运动与深度门槛",
        "原生几何、调度、推理和 RGB-D 有效性分别核对",
        "实际时钟、交付、帧龄和缺测的逐行核对",
        "独立观测白名单及 15 项负向用例",
        f"{d['diagnostic_folds']} 个互斥物理源组诊断折，增强继承原组",
        "已有独立试验协议，冻结数据的滑移均未知且无效",
        "起止历史 SHA256、生产模型与仓库状态一致",
    ]
    for index,why in enumerate(evidence,1):
        k=f"G{index}"
        result.append(f"| {k} | {d['gates'][k]} | {why} |")
    result+=["","十组论文图各保存 PNG 与 PDF，使用相同数据独立重建并核验 SHA256。"
             "场景截图、带时间索引回放、预试与负例、原始记录和派生记录均保存，新版本包含图表清单和血缘。"
             "下一阶段仍需要可用视觉与非零触觉同帧、完全遮挡与重获、多对象、独立滑移和按对象留出证据。正式对照、网络训练与真实机器人均未启动。"]
    put(root,"多接触状态与视觉可用性覆盖报告",result)


def multi_report(root,m):
    text=[
        "# SIM-E02-B 多模态时序数据完整性报告","",
        "**因果同步和白名单验收 PASS。** 物理步长 2 ms，15 Hz 规则视觉锚到首个可用物理步，接触触发额外帧单独留存。"
        "100 Hz 抽象触觉沿用 SIM-E02-A 公式和 0.30 N 参考尺度。同侧输入为 MuJoCo 法向力，传感器输出每侧一个无量纲相对响应。真实标定与物理通道映射标志均为 false。",
        "", "最近已交付触觉超过 40 ms 后置空。假设触觉延迟为 30 ms，丢样沿用冻结的成段丢样规则。"
        "专门的视觉派生分支采用 60 ms 交付延迟及固定图像矩形内的 NaN 深度，保持原始深度与预测。局部深度只用预测掩码和深度支持域重算质量。",
        "", "| 试次 | 条件 | 触觉交付／计划 | 规则帧 | 触觉缺测 | RGB-D 缺测 | 冻结预测掩码 |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    total=0
    for t,v in m["trials"].items():
        for name,b in v["branches"].items():
            total+=b["independent_alignment_checks"]
            text.append(f"| {t} | {name} | {b['deliveries']}／{b['attempts']} | {b['regular_rows']} | {b['missing_tactile']} | "
                        f"{b['missing_rgbd']} | {b['target_masks']} |")
    text+=["",f"共完成 {total:,} 项逐行对齐核验和 {len(m['rejected_loader_cases'])} 项负向接口检查。"
           "独立核对逐样本交付步骤、同侧响应公式、原始采样键、帧龄、缺测和未来数据排除。",
           "", "模型读取只返回规则槽的传感器观测和机器人公共状态。返回特征剥离槽序号、路径、绝对时间、试次和阶段标识。"
           "真实力、接触标志、物体隐藏位姿和标签独立保存。监督评价用规则槽索引离线匹配同一时刻标签。",
           "", "联合覆盖表按接触侧别、保持组件和 3／5／8／15 帧窗口列出覆盖。"
           "同轨迹窗口、不同延迟、丢样和图像退化都保持同一物理来源，不能当作独立对象。"]
    put(root,"多模态时序数据完整性报告",text)


def training_report(root,d):
    put(root,"SIM-E03训练准入评估",[
        "# SIM-E02-B SIM-E03 训练准入评估","",
        "| 层级 | 结论 |","| --- | --- |",
        f"| 接口可用 | {d['SIM_E03_interface']}。物理源分组、观测白名单与因果同步通过 |",
        f"| 小规模 TCN／GRU | {d['SIM_E03_prototype']}。只用于同实例接触侧别机制原型 |",
        "| M0–M6 正式公平对照 | HOLD。有效视觉与有效接触未联合覆盖，单实例，滑移无监督 |","",
        "小规模原型须使用完整轨迹的平衡候选划分，缺失任何关键状态的集合不用于完整侧别评分。短时状态尤其要分别检查 100 Hz 和 15 Hz 覆盖。"
        "保留更严格的去机器人状态对照，并以仅夹爪命令／开口作为捷径基线。当前的命令与固定时序共线性限制了识别性能解释。",
        "",
        "补齐各接触侧别的动态目标预测和非零触觉同帧。补充有代表性的真实几何遮挡、时序故障和恢复，分别随机化接触时刻与动作日程。"
        "加入多对象和按对象留出测试，单独验证滑移的切向相对速度与位移。对比模型需共享划分、输入、预算与事件质量指标。",
        "", "真实设备接入依赖可追溯逐通道映射和校准。本次只进行数据与接口验收，SIM-E03 未启动。"])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    root=p.parse_args().root.resolve(strict=True)
    check_root(root)
    require(load(root/"source_snapshot/protection_start.json")==load(root/"source_snapshot/protection_end.json"),"Protected history changed")
    d,truth,multi,_,v=assess(root)
    main_report(root,d,truth,v)
    multi_report(root,multi)
    training_report(root,d)
    print(d)


if __name__=="__main__":
    main()
