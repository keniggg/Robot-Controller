"""Audit complete-trial grouping, event coverage and robot shortcut exposure."""
import argparse
from collections import Counter, defaultdict
from itertools import combinations
from math import isclose
from pathlib import Path

from audit_p0 import (E01, RAW, TRIALS, advance_normalized_hash, contact_events, digest,
                      ensure, lines, read_json, write_json)

DATA = Path("datasets/SIM_E02_B")
RESULT = Path("results/SIM_E02_B")
CLASSES = ("no_contact","left_only_contact","right_only_contact","bilateral_contact")
CONTACT = {
    (False,False): "no_contact",
    (True,False): "left_only_contact",
    (False,True): "right_only_contact",
    (True,True): "bilateral_contact",
}

def ground_class(row):
    flags = row["left_contact_gt"], row["right_contact_gt"]
    if not all(type(x) is bool for x in flags):
        return None
    return CONTACT[flags]

def comparable(row):
    """Use unrestricted physical sources for duplicate detecting, never as model features."""
    return {
        k: row[k] for k in (
            "step","timestamp_sim","qpos","qvel","ctrl","left_contact_gt","right_contact_gt",
            "left_contact_force_gt","right_contact_force_gt","object_pose_gt","gripper_opening_m",
        )
    }

def base_record(trial, folder, meta, eligible, excluded_reason=None):
    orig_path, visual_path = folder/"steps.jsonl", folder/"sampled_steps.jsonl"
    raw = lines(orig_path)
    sampled = lines(visual_path)
    ensure(raw and all(x["step"] == i for i,x in enumerate(raw)), f"Broken dense timeline: {orig_path}")
    times = [r["timestamp_sim"] for r in raw]
    ensure(all(b > a and isclose(b-a,0.002,abs_tol=1e-10) for a,b in zip(times,times[1:])),
           f"Unexpected physical clock for {trial}")
    regular = []
    for s in sampled:
        if s.get("regular_sample", False):
            i = s["step"]
            ensure(s["timestamp_sim"] == times[i], "Original sampled clock differs from physics")
            regular.append(raw[i])
    if not regular:
        ensure(not eligible, f"Trial {trial} has no qualified sampled rows with declared regular flag")
    onset = {}
    for side in ("left", "right"):
        first = next((r for r in raw if r[f"{side}_contact_gt"] is True), None)
        onset[side] = first["timestamp_sim"] if first else None
    events = contact_events(raw)
    cfg_key = meta.get("physical_condition_id") or meta.get("condition_id")
    ensure(cfg_key or not eligible, f"Missing qualified source condition ID for {trial}")
    return dict(
        trial_id=trial, control_condition_id=cfg_key, eligible_for_diagnostic=eligible,
        exclusion_reason=excluded_reason, object_id=meta.get("object_id",raw[0].get("object_id")),
        trajectory_sha256=advance_normalized_hash((comparable(x) for x in raw)),
        physical_source=str(orig_path), physical_source_sha256=digest(orig_path), config=meta,
        counts=dict(Counter(ground_class(x) or "unknown" for x in raw)),
        regular_class_counts=dict(Counter(ground_class(x) or "unknown" for x in regular)),
        first_left_s=onset["left"], first_right_s=onset["right"],
        loss_s=[times[k] for k in events["contact_loss"]], recovery_s=[times[k] for k in events["contact_recovery"]],
        _dense=raw, _regular=regular,
    )

def attach_regular_flags(record, source, trial):
    """Map original E01 raw sample steps against authenticated annotation cadence."""
    raw = record["_dense"]
    regular = [r for r in lines(source/RAW/"annotations"/trial/"multimodal_frames.jsonl") if r["regular_sample"]]
    selected = []
    for r in regular:
        sample = raw[r["physics_step"]]
        ensure(sample["timestamp_sim"] == r["timestamp_sim"], "Legacy visual clock and physics disagree")
        selected.append(sample)
    record["_regular"] = selected
    record["regular_class_counts"] = dict(Counter(ground_class(x) or "unknown" for x in selected))

def combine(records):
    groups = [{i} for i in range(len(records))]
    def merge_by(key):
        engaged = defaultdict(list)
        for index,r in enumerate(records):
            if r.get(key):
                engaged[r[key]].append(index)
        for peers in engaged.values():
            matching = [cluster for cluster in groups if cluster.intersection(peers)]
            union = set().union(*matching)
            for m in matching:
                groups.remove(m)
            groups.append(union)
    for name in ("control_condition_id", "trajectory_sha256"):
        merge_by(name)
    data = {}
    for ids in sorted(groups, key=lambda ids: min(records[i]["trial_id"] for i in ids)):
        members = [records[i] for i in sorted(ids)]
        key = min(r.get("control_condition_id") or r["trial_id"] for r in members)
        ensure(key not in data, f"Source group assignment collision {key}")
        data[key] = members
    ensure(sorted(r["trial_id"] for members in data.values() for r in members) ==
           sorted(r["trial_id"] for r in records), "Source group partition is not a bijection")
    return data

def counter_join(counters):
    result = Counter()
    for member in counters:
        result.update(member)
    return result

def role_visual(group_ids, groups):
    return dict(
        clean_target_observation_frames=sum(m.get("clean_target_masks",0) for g in group_ids for m in groups[g]),
        clean_target_observation_groups=sum(any(m.get("clean_target_masks",0) for m in groups[g]) for g in group_ids),
        clean_target_agreement_frames=sum(m.get("clean_target_agreement_frames",0) for g in group_ids for m in groups[g]),
        clean_target_agreement_groups=sum(any(m.get("clean_target_agreement_frames",0) for m in groups[g]) for g in group_ids),
        clean_jointly_valid_contact_groups=sum(any(m.get("clean_jointly_valid_contact_frames",0) for m in groups[g])
                                               for g in group_ids),
    )

def make_fold(groups, roles, fold_id):
    sets = list(map(set,roles.values()))
    ensure(not any(x.intersection(y) for i,x in enumerate(sets) for y in sets[i+1:]) and
           set.union(*sets) == set(groups), "Group leakage across split roles")
    role_classes = {role:dict(counter_join(m["regular_class_counts"] for g in ids for m in groups[g]))
                    for role,ids in roles.items()}
    visual_support = {role:role_visual(ids,groups) for role,ids in roles.items()}
    event_support = {
        role:{"loss":sum(any(m["loss_s"] for m in groups[g]) for g in ids),
              "recovery":sum(any(m["recovery_s"] for m in groups[g]) for g in ids)}
        for role,ids in roles.items()
    }
    deficits = {role:[c for c in CLASSES if counts.get(c,0)==0]
                for role,counts in role_classes.items() if role != "embargo"}
    return dict(fold_id=fold_id, groups=roles, regular_frame_state_counts=role_classes,
                missing_contact_classes=deficits, nominal_visual_support=visual_support,
                physical_event_source_groups=event_support, decision="coverage_diagnostic_only_no_training_authorized")

def fold_assignment(groups):
    ready = sorted(name for name,members in groups.items() if all(m["eligible_for_diagnostic"] for m in members))
    embargo = sorted(set(groups) - set(ready))
    folds = []
    for i,test in enumerate(ready if len(ready) >= 3 else []):
        dev = ready[(i+1) % len(ready)]
        train = [k for k in ready if k not in (test, dev)]
        roles = dict(train=train, validation=[dev], test=[test], embargo=embargo)
        folds.append(make_fold(groups, roles, f"diagnostic_holdout_{test}"))
    return folds, ready, embargo

def propose_balanced_contact_split(groups, ready, embargo):
    # Contact prototype requires distinct two-sided validation/test groups.
    contact = [g for g in ready if any(t.get("qualified_grasp") for t in groups[g])]
    context_only = sorted(set(ready)-set(contact))
    if len(contact) < 6:
        return None
    pairs = list(combinations(contact,2))
    candidates = []
    for test in pairs:
        for val in pairs:
            if set(test).intersection(val):
                continue
            train = sorted(set(contact)-set(test)-set(val))
            role = dict(train=train,validation=list(val),test=list(test),embargo=sorted(embargo+context_only))
            fold = make_fold(groups,role,"balanced_contact_prototype_candidate")
            if any(fold["missing_contact_classes"].values()):
                continue
            health = fold["physical_event_source_groups"]
            visual = fold["nominal_visual_support"]
            rare = min(fold["regular_frame_state_counts"][group][side] for group in ("train","validation","test")
                       for side in ("left_only_contact","right_only_contact"))
            score = (int(min(health["test"].values()) > 0),int(min(health["train"].values()) > 0),
                     sum(visual[role]["clean_jointly_valid_contact_groups"]>0 for role in ("train","validation","test")),
                     rare, tuple(train),tuple(val),tuple(test))
            candidates.append((score,fold))
    return max(candidates,key=lambda x:x[0])[1] if candidates else None

def shortcut(rows, key):
    contingency = defaultdict(Counter)
    for r in rows:
        state = ground_class(r)
        if state is not None:
            contingency[key(r)][state] += 1
    count = sum(sum(c.values()) for c in contingency.values())
    return dict(rows=count, unique_keys=len(contingency),
                empirically_pure_keys=sum(len(c)==1 for c in contingency.values()),
                conflicting_keys=sum(len(c)>1 for c in contingency.values()),
                rows_in_empirically_pure_keys=sum(sum(c.values()) for c in contingency.values() if len(c)==1),
                rows_in_conflicting_keys=sum(sum(c.values()) for c in contingency.values() if len(c)>1),
                row_majority_fit_upper_bound=(sum(max(c.values()) for c in contingency.values())/count if count else None))

def visual_key(command):
    return tuple(round(v*1e6) for v in command)

def coverage_statistics(records):
    report = {}
    for stream in ("_dense","_regular"):
        rows = [r for t in records for r in t[stream]]
        report[stream[1:]] = {
            "command_only_exact": shortcut(rows,lambda r:tuple(r["gripper_command"])),
            "command_only_1um_bins": shortcut(rows,lambda r:visual_key(r["gripper_command"])),
            "opening_only_0p1mm_bins": shortcut(rows,lambda r:round(r["gripper_opening_m"]*1e4)),
            "command_and_opening": shortcut(rows,lambda r:(visual_key(r["gripper_command"]),
                                                            round(r["gripper_opening_m"]*1e4))),
            "absolute_physics_step_only": shortcut(rows,lambda r:r["step"]),
            "control_segment_excluded_diagnostic": shortcut(rows,lambda r:r["control_segment"]),
            "phase_excluded_diagnostic": shortcut(rows,lambda r:r["phase"]),
        }
    return report

def record_safe(record):
    return {k:v for k,v in record.items() if not k.startswith("_")}

def split_report(out):
    o = [
        "# SIM-E02-B 数据划分与防泄漏方案","",
        f"从完整物理轨迹构建 {len(out['groups'])} 个源组，涉及 {out['object_count']} 个物体实例。"
        f"用于候选诊断留组的源组有 {len(out['eligible_diagnostic_groups'])} 个。"
        f"冻结 YOLO 通过目标一致性核对的干净规则帧来自 {out['nominal_yolo_positive_source_count']} 个源组，"
        f"其中 {out['nominal_yolo_positive_contact_source_count']} 个源组在物理接触期间有有效视觉与触觉。"
        "当前分组仅为接触覆盖评估和后续试验预登记提供索引。","",
        "|源组|试次|规则帧状态统计|候选诊断分组|",
        "|---|---|---|---|",
    ]
    for name, group in out["groups"].items():
        count = "，".join(f"`{k}` {v}" for k,v in group["regular_contact_counts"].items())
        o.append(f"| `{name}` | " + "、".join(f"`{x}`" for x in group["trial_ids"]) +
                 f" | {count or '无规则帧'} | {'可候选' if name in out['eligible_diagnostic_groups'] else '排除'} |")
    o += [
        "",
        "源组由启动条件标识和去除试次名后的物理轨迹指纹共同约束。任一标识相同的试次归在同一源组。"
        "两个历史重复处于同一历史源组。窗口、帧、延迟、丢样、参考力和图像压力派生物继承起始试次的源组。"
        "禁止将任何增强结果单独分配。预试与失败证据留在开发或审计集合。",
        f"本次逐一核对 {out['checked_variant_model_files']} 个规则模型文件均能追溯到已登记完整试次。",

        "",
        f"已构造 {len(out['diagnostic_folds'])} 个候选的按源组留出诊断折。训练、验证、测试与排除集合逐折做全集和交叉为空校验。"
        "JSON 逐折列出每个集合缺失的状态，任何稀缺状态缺失的结果只可报告为覆盖缺口。"
        "同一物体实例上的条件差异支持机制诊断。跨物体验证需要新的物体来源组。",
        "",
        "|试次|首左接触 s|首右接触 s|接触丢失 s|接触重获 s|",
        "|---|---:|---:|---|---|",
    ]
    def sec(value):
        return f"{value:.3f}" if value is not None else "—"
    for row in out["trials"]:
        o.append(f"| `{row['trial_id']}` | {sec(row['first_left_s'])} | {sec(row['first_right_s'])} | "
                 f"{'、'.join(map(sec,row['loss_s'])) or '—'} | {'、'.join(map(sec,row['recovery_s'])) or '—'} |")
    timing = out["new_trial_event_ranges_s"]
    fmt = lambda pair: "–".join(f"{x:.3f}" for x in pair) if pair else "—"
    o += [
        "",
        "新守卫通过试次的首接触时间范围为左侧 " + fmt(timing["first_left_s"]) + " s、右侧 " +
        fmt(timing["first_right_s"]) + " s。每个阶段和控制段的起始物理步在 JSON 中单列。",
        "",
        "捷径筛查只在已保存数据上统计同一输入键对应的标签混合程度。"
        "指令以 1 μm 分箱，开口以 0.1 mm 分箱，同一个键内取主类比例给出同源拟合上界。"
        "绝对物理步仅作泄漏诊断，模型接口禁止读取绝对时刻、步骤、阶段编号、路径、试次名和任何真值或标签。"
        "上界不能解释为模型准确率，样本存在轨迹内相关性。",
        "",
        "|输入键|新试次密集步同源拟合上界|规则帧同源拟合上界|",
        "|---|---:|---:|",
    ]
    shortcuts = out["shortcut_audit_new_trials"]
    names = {"command_only_exact":"仅夹爪命令原浮点值",
             "command_only_1um_bins":"仅夹爪命令 1 μm 分箱","opening_only_0p1mm_bins":"仅开口",
             "command_and_opening":"命令与开口","absolute_physics_step_only":"仅绝对物理步",
             "control_segment_excluded_diagnostic":"仅控制段（隔离诊断）","phase_excluded_diagnostic":"仅阶段（隔离诊断）"}
    for key,name in names.items():
        estimates = [shortcuts[stream][key]["row_majority_fit_upper_bound"] for stream in ("dense","regular")]
        o.append("| "+name+" | "+" | ".join(f"{x:.3f}" if x is not None else "—" for x in estimates)+" |")
    clean = [row for row in out["diagnostic_folds"] if not any(row["missing_contact_classes"].values())]
    balanced = out["balanced_contact_prototype_candidate"]
    o += [
        "",
        f"四类接触在训练、验证、测试均有规则帧覆盖的候选折共有 {len(clean)} 个。"
        f"视觉目标预测与接触状态覆盖见每折 `nominal_visual_support`，用于独立评估正例来源。",
        ("已有完整源组拼成四类接触均跨训练、验证和测试的候选小规模原型诊断划分。"
         "同源切分只据实际覆盖预登记，保持正式泛化比较未准入。" if balanced else
         "当前无完整源组划分能满足四类接触均跨训练、验证和测试。"),
        "",
        "预登记同条件对照包括视觉和抽象触觉及其各自质量、去掉全部机器人状态、仅保留夹爪命令与开口、"
        "仅视觉、仅触觉。以整源组留出的状态覆盖、事件延迟和跨条件差异判断机器人或时钟捷径。"
        "接触时序和命令日程仍需去相关干预，尤其应跨试次打散开始时间与闭合速度。"
        "对同一任务固定标签顺序的源组做泄漏回归检查。",
        "",
        "状态主任务保留接触侧别。接触丢失或重获是事件，保持组件按持续条件单独评价，滑移无效样本不纳入正负监督。"
        "观测白名单与标签拼接只能在独立试次分组完成后工作。由规则槽索引离线查同刻标签，标签不得出现在模型返回值。",
        "",
        "以上诊断折、源组与每项计数保存在 `results/SIM_E02_B/split_and_shortcut_audit.json`。"
        "没有运行任何模型训练。",
        "",
    ]
    return "\n".join(o)

def get_success(summary):
    return (summary["status"] == "complete_guarded_physics" and summary["failure"] is None and
            not summary["pilot"] and summary["actual_mj_step_count"] > 0)

def stages(rows, field):
    starts = []
    previous = None
    for row in rows:
        v = row[field]
        if previous != v:
            starts.append({"value":v,"step":row["step"],"timestamp_sim":row["timestamp_sim"]})
        previous = v
    return starts

def verify_physics_events(record, summary):
    dense = record["_dense"]
    events = summary["events"]
    for prefix, flag in (("left_first_contact","left_contact_gt"), ("right_first_contact","right_contact_gt"),
                         ("contact_loss",None), ("contact_recovery",None)):
        for row in (e for e in events if e["event"] == prefix):
            idx = row["physics_step"]
            r = dense[idx]
            state = ground_class(r)
            ensure(row["timestamp_sim"] == r["timestamp_sim"], f"Incorrect event clock {prefix}")
            if flag:
                ensure(r[flag] is True and not any(x[flag] for x in dense[:idx]), f"Incorrect first {flag}")
            elif prefix == "contact_loss":
                ensure(idx > 0 and state == "no_contact" and
                       ground_class(dense[idx-1]) != "no_contact", f"Loss lacks physical transition")
            else:
                ensure(idx > 0 and state != "no_contact" and
                       ground_class(dense[idx-1]) == "no_contact", f"Recovery lacks physical transition")
    # Distinguish prescribed release/reclosure events from isolated contact-state transitions.
    for name, key in (("contact_loss","loss_s"), ("contact_recovery","recovery_s")):
        discovered = record[key]
        selected = [e["timestamp_sim"] for e in events if e["event"] == name]
        ensure(all(value in discovered for value in selected), f"{name} lacks independent step corroboration")
        record["all_raw_form_"+key] = discovered
        record[key] = selected

def map_model_variants(root, groups):
    per_trial = {r["trial_id"]:(name,r) for name, group in groups.items() for r in group}
    multimodal = root/RESULT/"multimodal_validation.json"
    audit = read_json(multimodal)
    ensure(audit["status"] == "PASS","Multimodal interface approval required for split inventory")
    observations = root/DATA/"sensor_observation"
    assignments = []
    for p in sorted(observations.glob("*/*/camera_model_input.jsonl")):
        branch, trial = p.parent.parent.name,p.parent.name
        ensure(trial in per_trial and trial in audit["trials"], f"Unassigned model source {trial}")
        group, rec = per_trial[trial]
        r = audit["trials"][trial]
        if trial not in TRIALS:
            ensure(r["physical_source_group"] == rec["control_condition_id"], "Model variant changed whole-trial group")
        index_path = p.parent/"regular_slot_index.jsonl"
        indices = lines(index_path)
        ensure(all(item["trial_id"]==trial and item["regular_sample"] and item["slot"]==i for i,item in enumerate(indices)),
               f"Variant indexes reference another source: {p}")
        declared = r["branches"][branch]
        ensure(len(indices) == declared["regular_rows"] == len(rec["_regular"]),
               "Model source variant length differs from raw regular cadence")
        ensure(all(s["physics_step"] == r["step"] and s["timestamp_sim"] == r["timestamp_sim"]
                   for s,r in zip(indices,rec["_regular"])), "Model slot does not match its source physics")
        if "regular_slot_index.jsonl" in declared["audit_hashes"]:
            ensure(digest(index_path) == declared["audit_hashes"]["regular_slot_index.jsonl"],
                   "Regular slot artifact digest differs")
        h = digest(p)
        ensure(h == declared["audit_hashes"][p.name], "Model artifact digest differs")
        if branch=="nominal":
            rows = lines(p)
            visual_path = root/RESULT/"vision"/(trial+"_frames.jsonl")
            visual_agreement = {r["frame_id"]:r for r in lines(visual_path) if r["regular_sample"]}
            require_by_state = Counter()
            raw_mask_contact = 0
            verified_target_frames = 0
            visual_each = []
            for index,feature,dense in zip(indices,rows,rec["_regular"]):
                q = feature["sensor_observation"]
                vis = q["visual_observation"]["target_available"]
                visual_each.append(vis)
                state = ground_class(dense)
                evaluation = visual_agreement[index["frame_id"]]
                ensure(evaluation["step"] == dense["step"], "Visual integrity evidence has a different physical step")
                verified_target_frames += bool(vis and evaluation["target_prediction_agrees"])
                if vis and q["tactile_observation"]["quality"]["sensor_valid"] and state and state!="no_contact":
                    raw_mask_contact += 1
                    if evaluation["target_prediction_agrees"]:
                        require_by_state[state] += 1
            ensure(len(rows)==len(indices) and sum(visual_each)==declared["target_masks"],
                   "Nominal model feature count does not agree with frozen visual target count")
            rec["clean_target_masks"] = declared["target_masks"]
            rec["clean_target_agreement_frames"] = verified_target_frames
            rec["clean_raw_mask_and_valid_tactile_contact_frames"] = raw_mask_contact
            rec["offline_visual_eval_path"] = str(visual_path.relative_to(root))
            rec["offline_visual_eval_sha256"] = digest(visual_path)
            rec["clean_jointly_valid_contact_frames"] = sum(require_by_state.values())
            rec["clean_jointly_valid_frames_by_contact_state"] = dict(require_by_state)
        assignments.append({"source_group":group,"trial":trial,"branch":branch,
                            "artifact":str(p.relative_to(root)),"sha256":h,"regular_rows":len(indices)})
    ensure(assignments,"No model variants found to assign")
    nominal = {row["trial"] for row in assignments if row["branch"]=="nominal"}
    for trial,(_,record) in per_trial.items():
        if record["eligible_for_diagnostic"] and trial not in nominal:
            record["eligible_for_diagnostic"] = False
            record["exclusion_reason"] = "guarded_but_no_approved_model_observation"
    return assignments,digest(multimodal)

def run(root):
    prior = root.parent/E01
    p0 = read_json(root/RESULT/"p0_frozen_coverage.json")
    records = []
    for t in TRIALS:
        meta = {"physical_condition_id":"legacy_frozen_nominal_duplicated", "object_id":p0["object_id"]}
        record = base_record(t,prior/RAW/"physics_truth"/t,meta,False,"previously_inspected_frozen_negative")
        attach_regular_flags(record,prior,t)
        records.append(record)
    new = []
    formal = root/DATA/"physics_truth"
    for path in sorted(formal.glob("*/summary.json")):
        folder = path.parent
        cfg, summary = read_json(folder/"trial_config.json"), read_json(folder/"summary.json")
        eligible = get_success(summary)
        failure = None if eligible else summary["status"]
        if summary["actual_mj_step_count"]:
            record = base_record(folder.name,folder,cfg,eligible,failure)
            verify_physics_events(record,summary)
            record["qualified_grasp"] = summary["pregrasp_qualified"]
            record["phase_starts"] = stages(record["_dense"],"phase")
            record["control_segment_starts"] = stages(record["_dense"],"control_segment")
        else:
            record = dict(trial_id=folder.name, control_condition_id=cfg["physical_condition_id"],
                          eligible_for_diagnostic=False, exclusion_reason=failure,object_id=summary["object_id"],
                          trajectory_sha256=None,regular_class_counts={}, counts={},config=cfg,
                          first_left_s=None,first_right_s=None,loss_s=[],recovery_s=[],_dense=[],_regular=[])
        record["physics_trial_config_path"] = str(folder/"trial_config.json")
        record["physics_trial_config_sha256"] = digest(folder/"trial_config.json")
        record["physics_summary_path"] = str(folder/"summary.json")
        record["physics_summary_sha256"] = digest(folder/"summary.json")
        new.append(record)
    records.extend(new)
    groups = combine(records)
    assignments, multimodal_sha256 = map_model_variants(root,groups)
    folds, eligible, embargo = fold_assignment(groups)
    balanced = propose_balanced_contact_split(groups,eligible,embargo)
    grouped = {
        name: dict(trial_ids=[x["trial_id"] for x in members],
                   trajectory_hashes=sorted({x["trajectory_sha256"] for x in members}),
                   regular_contact_counts=dict(counter_join(t["regular_class_counts"] for t in members)))
        for name,members in groups.items()
    }
    event_ranges = {key:sorted(x[key] for x in new if x["eligible_for_diagnostic"] and x[key] is not None)
                    for key in ("first_left_s","first_right_s")}
    out = dict(input_root=str(root), object_count=len({t["object_id"] for t in records if t["object_id"]}),
               p0_frozen_coverage_sha256=digest(root/RESULT/"p0_frozen_coverage.json"),
               held_out_object_generalization=False, no_training_performed=True,
               available_new_trials=len(new), eligible_diagnostic_groups=eligible, embargo_groups=embargo,
               nominal_yolo_positive_source_count=sum(any(r.get("clean_target_agreement_frames",0) for r in peers)
                                                      for peers in groups.values()),
               nominal_yolo_positive_contact_source_count=sum(any(r.get("clean_jointly_valid_contact_frames",0) for r in peers)
                                                              for peers in groups.values()),
               balanced_contact_prototype_candidate=balanced,
               new_trial_event_ranges_s={k:[v[0],v[-1]] if v else None for k,v in event_ranges.items()},
               model_artifact_source_assignments=assignments, multimodal_validation_sha256=multimodal_sha256,
               checked_variant_model_files=len(assignments),
               groups=grouped, diagnostic_folds=folds, fold_group_disjointness_verified=True,
               shortcut_audit_new_trials=coverage_statistics([x for x in new if x["eligible_for_diagnostic"]]),
               trials=[record_safe(x) for x in records],
               variants_inherit_group=["all_frames","all_windows","visual_perturbations",
                                       "tactile_delay", "tactile_drops", "tactile_reference_force"],
               observation_scope="strict whitelist excludes trial clocks, IDs, file paths and hidden state from model features")
    write_json(root/RESULT/"split_and_shortcut_audit.json",out)
    with (root/"reports/SIM-E02-B_数据划分与防泄漏方案.md").open("x",encoding="utf-8") as f:
        f.write(split_report(out))
    print(f"{len(new)} new trials, {len(groups)} source groups, {len(folds)} diagnostic folds with no cross-role group overlap")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",required=True,type=Path)
    a = parser.parse_args()
    root = a.root.resolve(strict=True)
    from study_b import check_root
    check_root(root)
    run(root)
