"""Recompute SIM-E02-A state, visibility and causal-window coverage."""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import groupby
import json
from math import isclose
from pathlib import Path
from statistics import median

A = "SIM-E02-A_20261118T074737Z_40d724"
E01 = "SIM-E01-01_20261118T043732Z_87707d"
CAL = "SIM-E02-P0P1_20261118T052208Z_67d77e"
TRIALS = ("nominal_01", "nominal_02")
LENGTHS = (3, 5, 8, 15)
STATES = (
    "no_contact", "left_only_contact", "right_only_contact",
    "bilateral_contact", "bilateral_hold_component", "unknown",
)
EVENTS = ("contact_loss", "contact_recovery")
SLIP = ("slip_positive", "slip_negative", "slip_unknown")
METRICS = STATES + EVENTS + SLIP
DATA = Path("datasets/SIM_E02_A")
RAW = Path("datasets/SIM_E01")
RESULT = Path("results/SIM_E02_B")

def digest(path):
    h = sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024**2), b""):
            h.update(chunk)
    return h.hexdigest()

def ensure(test, detail):
    if not test:
        raise ValueError(detail)

def collect_seal(root):
    p = root / "SHA256SUMS"
    return dict(line.split("  ", 1)[::-1] for line in p.read_text().splitlines())

def read_json(p):
    return json.loads(p.read_text(encoding="utf-8"))

def lines(p):
    with p.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]

def write_json(p, j):
    with p.open("x", encoding="utf-8") as f:
        json.dump(j, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")

def advance_normalized_hash(rows, ignored=()):
    h = sha256()
    for row in rows:
        h.update(json.dumps({k: v for k,v in row.items() if k not in ignored},
                            sort_keys=True, separators=(",", ":")).encode("utf-8"))
        h.update(b"\n")
    return h.hexdigest()

class CheckedInputs:
    def __init__(self, base):
        self.base = base
        self.seals = {name: collect_seal(base/name) for name in (A, E01, CAL)}
        self.verified = {str(base/name/"SHA256SUMS"): digest(base/name/"SHA256SUMS") for name in self.seals}

    def path(self, name, relative):
        root = self.base/name
        relative = str(relative)
        p = (root/relative).resolve(strict=True)
        ensure(root in p.parents, f"Invalid prior reference {relative}")
        resolved = str(p.relative_to(root))
        h = digest(p)
        ensure(self.seals[name].get(resolved) == h, f"Sealed input mismatch {p}")
        self.verified[str(p)] = h
        return p

    def json(self, name, relative):
        return read_json(self.path(name, relative))

def contact_events(dense):
    out = dict(contact_loss=[], contact_recovery=[])
    ever_contact = False
    previous = False
    for row in dense:
        current = row["left_contact_gt"] or row["right_contact_gt"]
        if previous and not current:
            out["contact_loss"].append(row["step"])
        if not previous and current and ever_contact:
            out["contact_recovery"].append(row["step"])
        ever_contact = ever_contact or current
        previous = current
    return out

def contiguous_max(keys, labels, dt):
    best = {k: 0 for k in keys}
    for k, group in groupby(labels):
        best[k] = max(best[k], sum(1 for _ in group))
    return {k: round(v*dt, 9) for k,v in best.items()}

def count_windows(qualified_frames, state_by_step):
    result = {n: {"rgbd_tactile": Counter(), "target_rgbd_tactile": Counter()} for n in LENGTHS}
    for n in LENGTHS:
        for start in range(len(qualified_frames)-n+1):
            sub = qualified_frames[start:start+n]
            steps = [r["physics_step"] for r in sub]
            state = state_by_step[steps[-1]]
            if any(state_by_step[step] != state for step in range(steps[0],steps[-1]+1)):
                continue
            q = [r["sensor_observation"] for r in sub]
            available = all(x["visual_observation"]["rgbd_available"] and
                            x["tactile_observation"]["quality"]["sensor_valid"] for x in q)
            if available:
                result[n]["rgbd_tactile"][state] += 1
                if all(x["visual_observation"]["target_observation_available"] for x in q):
                    result[n]["target_rgbd_tactile"][state] += 1
    return result

def try_classify(label, row, threshold):
    left, right = row["left_contact_gt"], row["right_contact_gt"]
    if type(left) is not bool or type(right) is not bool:
        return label["state_valid"] is False and label["state_label"]=="unknown"
    ensure((row["left_contact_force_gt"] > threshold) == left and
           (row["right_contact_force_gt"] > threshold) == right, "Source flag/force discrepancy")
    state = {(False,False):"no_contact",(True,False):"left_only_contact",
             (False,True):"right_only_contact",(True,True):"bilateral_contact"}[(left,right)]
    return (label["state_valid"] is True and
            (label["state_label"] == state or
             (state == "bilateral_contact" and label["state_label"] == "bilateral_hold_component")))

def one_trial(checked, trial, dt, tol, f_ref, hold_minimum_s):
    raw = checked.path(E01, RAW/"physics_truth"/trial/"steps.jsonl")
    sampled = checked.path(E01, RAW/"physics_truth"/trial/"sampled_steps.jsonl")
    checked.path(E01, RAW/"physics_truth"/trial/"sample_states.npz")
    visual = checked.path(E01, RAW/"annotations"/trial/"multimodal_frames.jsonl")
    exported_truth = checked.path(A, DATA/"simulation_ground_truth"/(trial+".jsonl"))
    labels_path = checked.path(A, DATA/"research_labels"/(trial+".jsonl"))
    nominal = DATA/"sensor_observation"/"nominal"/trial
    tact = checked.path(A, nominal/"tactile_samples.jsonl")
    aligned = checked.path(A, nominal/"camera_aligned.jsonl")
    slot = checked.path(A, nominal/"regular_slot_index.jsonl")
    dense, truth, labels = lines(raw), lines(exported_truth), lines(labels_path)
    ensure(len(dense) == len(truth) == len(labels) and len(dense) > 0, "Frozen physical streams differ in length")
    hold_count = 0
    for i,(x,y,z) in enumerate(zip(dense,truth,labels)):
        ensure(x["step"] == y["physics_step"] == z["physics_step"] == i and
               x["timestamp_sim"] == y["timestamp_sim"] == z["timestamp_sim"] and
               isclose(float(x["timestamp_sim"]),i*dt,abs_tol=1e-10), "Physics time mismatch")
        ensure(all(x[k] == y[k] for k in ("left_contact_gt", "right_contact_gt", "left_contact_force_gt",
                                         "right_contact_force_gt", "object_pose_gt","gripper_command","phase")),
               "Exported physics is not identical")
        ensure(try_classify(z, x, tol) and z["phase"] == x["phase"], "Inconsistent contact label")
        hold_count = hold_count + 1 if (x["left_contact_gt"] and x["right_contact_gt"] and
                                       x["control_segment"] == "hold") else 0
        hold_confirmed = hold_count*dt >= hold_minimum_s
        ensure((z["state_label"] == "bilateral_hold_component") == hold_confirmed, "Hold attribution mismatch")
        ensure(z["slip_label"] == "unknown" and z["slip_validity"] is False and
               x["slip_state_gt"] == "unknown" and x["slip_label_validity"] is False,
               "Unexpected positive or negative slip evidence")
    camera, audit, sampled_source, reg_slot = lines(visual), lines(aligned), lines(sampled), lines(slot)
    ensure(len(camera) == len(audit) == len(sampled_source), "Original sample counts disagree")
    for x,y,z in zip(camera,audit,sampled_source):
        ensure(x["physics_step"] == y["physics_step"] == z["step"] and
               x["timestamp_sim"] == y["timestamp_sim"] == z["timestamp_sim"], "Frame and physics timing disagree")
    regular = [(x,y) for x,y in zip(camera,audit) if x["regular_sample"]]
    key = ("frame_id","physics_step","timestamp_sim")
    ensure([tuple(x[k] for k in key) for x,_ in regular] == [tuple(x[k] for k in key) for x in reg_slot],
           "Nonregular frame escaped index")
    label_values = [x["state_label"] for x in labels]
    states = Counter(label_values)
    runs = contiguous_max(STATES, label_values, dt)
    tactile_counts, camera_counts, target_counts = Counter(), Counter(), Counter()
    rgbd_counts, visible_counts, cropped_counts, occluded_counts = Counter(), Counter(), Counter(), Counter()
    detector, geometry, phase, control = Counter(), Counter(), Counter(), Counter()
    min_fov, max_fov = 1., 0.
    for r in lines(tact):
        source = r["physics_step"]
        t = r["tactile_observation"]
        if t["quality"]["sensor_valid"]:
            tactile_counts[label_values[source]] += 1
        ensure(r["delivery_step"] == source and all(
               t[f"virtual_tactile_{side}"] == dense[source][f"{side}_contact_force_gt"] /
               (dense[source][f"{side}_contact_force_gt"] + f_ref) for side in ("left","right")),
               "Frozen abstract response mismatch")
    for old, public in regular:
        s = label_values[old["physics_step"]]
        camera_counts[s] += 1
        v = public["sensor_observation"]["visual_observation"]
        detector[v["yolo_detection_status"]] += 1
        rgbd_counts[s] += int(v["rgbd_available"])
        target_counts[s] += int(v["target_observation_available"])
        g = old["simulation_visual_truth"]["geometric_visibility"]
        if g["fov_coverage"] is None:
            geometry["fov_fraction_undefined"] += 1
        else:
            min_fov = min(min_fov, g["fov_coverage"])
            max_fov = max(max_fov, g["fov_coverage"])
        if g["visible_area_px"] > 0:
            visible_counts[s] += 1
            geometry["target_pixels_present"] += 1
        if g["projected_area_px"] == 0:
            geometry["zero_projected_inside_raster"] += 1
        if g["fov_truncated"]:
            cropped_counts[s] += 1
            geometry["fov_truncated"] += 1
        if g["projected_area_px"] > 0 and g["visible_area_px"] < g["projected_area_px"]:
            occluded_counts[s] += 1
            geometry["occlusion_any"] += 1
            if g["visible_area_px"] == 0:
                geometry["occlusion_full_among_projected"] += 1
    for x in dense:
        phase[x["phase"]] += 1
        control[x["control_segment"]] += 1
    windows = count_windows([y for _,y in regular], label_values)
    losses = contact_events(dense)
    table = {
        s: dict(physical_steps=states[s], duration_s=round(dt*states[s],9), longest_contiguous_s=runs[s],
                tactile_100hz=tactile_counts[s], visual_15hz=camera_counts[s], rgbd_valid=rgbd_counts[s],
                target_valid=target_counts[s], target_visible_geometrically=visible_counts[s],
                fov_truncated=cropped_counts[s], geometry_occluded=occluded_counts[s],
                windows={n:{stream:counts[s] for stream,counts in w.items()} for n,w in windows.items()})
        for s in STATES
    }
    return dict(
        trial=trial, dense_rows=len(dense), valid_baseline_tactile_samples=sum(tactile_counts.values()),
        all_visual_frames=len(camera), regular_visual_frames=len(regular),
        trial_trajectory_sha256=advance_normalized_hash(dense,("run_id","trial_id")),
        state_table=table, contact_events=losses, slip_label_counts={"unknown_invalid":len(dense),"positive":0,"negative":0},
        yolo_status_counts=dict(detector), geometry_counts=dict(geometry), fov_coverage_range=[min_fov,max_fov],
        phases=dict(phase), control_segments=dict(control),
        median_regular_visual_period_s=median([y["timestamp_sim"]-x["timestamp_sim"] for (x,_),(y,_) in zip(regular,regular[1:])]),
    )

def report_text(out):
    trial = out["trial_results"][TRIALS[0]]
    m = trial["state_table"]
    lines = [
        "# SIM-E02-B P0 状态与视觉覆盖审计", "",
        "本表从冻结的 SIM-E01 物理步和视觉记录，与 SIM-E02-A 标签、基线触觉和原帧索引逐项对齐重算。"
        "两次归档试次均有相同的源轨迹指纹，共一个独立物理条件、一个物体实例。下表按单个源条件展示每次重复的证据。", "",
        "|状态或事件|含证据的归档试次 / 独立源条件|物理持续 s|100 Hz 触觉|15 Hz 规则视觉|8 帧 RGB-D + 触觉窗口|8 帧目标预测 + RGB-D + 触觉窗口|",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for state in STATES:
        row = m[state]
        present = "2 / 1" if row["physical_steps"] else "0 / 0"
        w = row["windows"][8]
        lines.append(f"| `{state}` | {present} | {row['duration_s']:.3f} | {row['tactile_100hz']} | "
                     f"{row['visual_15hz']} | {w['rgbd_tactile']} | {w['target_rgbd_tactile']} |")
    for event in EVENTS:
        lines.append(f"| `{event}` | 0 / 0 | — | — | — | — | — |")
    for state in SLIP:
        qualified = state != "slip_unknown"
        present = "0 / 0" if qualified else "2 / 1"
        time = "0.000" if qualified else f"{trial['dense_rows']*out['sample_periods_s']['physics']:.3f}"
        lines.append(f"| `{state}` | {present} | {time} | {'0' if qualified else trial['valid_baseline_tactile_samples']} | "
                     f"{'0' if qualified else trial['regular_visual_frames']} | 0 | 0 |")
    g, y = trial["geometry_counts"], trial["yolo_status_counts"]
    lines.extend([
        "",
        "接触状态按左右接触标志分层。保持组件使用独立持续阈值并保留控制段证据。"
        "表中 `unknown` 表示接触标签未知，`slip_unknown` 表示全程滑移标签无效。"
        "失去接触与重新接触是转移事件，表中横线表示持续与窗口指标不适用。",
        "",
        f"每个归档有 {trial['all_visual_frames']} 行视觉记录，{trial['regular_visual_frames']} 行进入规则网格。"
        f"规则帧中 {y.get('no_detection',0)} 帧运行了冻结 YOLO 但未检出，{y.get('not_scheduled',0)} 帧未调度。"
        f"几何真值显示 {g.get('target_pixels_present',0)} 帧仍有目标像素，{g.get('fov_truncated',0)} 帧视场截断，"
        f"{g.get('occlusion_any',0)} 帧具有遮挡，其中 {g.get('occlusion_full_among_projected',0)} 帧在画内投影范围中完全不可见。"
        f"另有 {g.get('zero_projected_inside_raster',0)} 帧画内投影为零。RGB-D 观测文件按原记录可用。"
        "这些几何计数允许重叠，且单独保留于离线核对层。",
        "",
        "窗口为规则视觉采样上的因果回看窗口，要求从首帧物理步到末帧物理步的标签一致，且各帧 RGB-D 和基线触觉有效。"
        "目标预测窗口还要求每帧目标观测有效。8 帧约跨 0.467 s，完整的 3、5、8、15 帧审计见 JSON。"
        "相邻窗口共享样本，计数表示可取窗口数量。持续时间按有效步数乘物理步长。",
        "",
        "目前缺少右侧单独接触、完全失去接触后重获、动态视觉正例、独立的滑移正负证据与其他物体实例。"
        "冻结重复与参考力、延迟或丢样派生结果共同进入一个源组。真实电子皮肤标定仍为 BLOCKED。",
        "",
        "复算记录与输入 SHA256 见 `results/SIM_E02_B/p0_frozen_coverage.json`。",
        "",
    ])
    return "\n".join(lines)

def run(root, base, write):
    checked = CheckedInputs(base)
    exp = checked.json(A,"sim_e02a_experiment_manifest.json")
    observation = checked.json(A,"sim_e02a_observation_manifest.json")
    label_manifest = checked.json(A,"sim_e02a_label_manifest.json")
    physics = checked.json(E01,"models/SIM_E01/carton_nominal/physics_config.json")
    predecessor = checked.json(E01,"sim_e01_experiment_manifest.json")
    gate = checked.json(CAL,"results/SIM_E02/p0_acceptance.json")
    config = checked.json(A,"configs/abstract_tactile_v1.json")
    checked.path(A,"reports/SIM-E02-A_抽象虚拟触觉与交互状态数据验收报告.md")
    checked.path(E01,"reports/SIM-E01-01_抓取阶段视觉可观测性仿真实验报告.md")
    checked.path(A,"scripts/build_observations.py")
    ensure(exp["status"] == "PASS" and gate["status"] == "BLOCKED" and not gate["P1_started"] and
           not observation["real_sensor_calibration_valid"] and not observation["physical_channel_mapping_valid"] and
           physics["dt_s"] == config["physics_dt_s"], "Frozen scope or clock disagrees")
    dt = physics["dt_s"]
    reports = {t:one_trial(checked,t,dt,label_manifest["contact_rule"]["tolerance_N"],
                            config["conditions"]["nominal"]["reference_force_N"],
                            label_manifest["label_policy"]["threshold_s"]) for t in TRIALS}
    group_count = len({row["trial_trajectory_sha256"] for row in reports.values()})
    ensure(group_count == 1 and len({json.dumps(row["state_table"],sort_keys=True) for row in reports.values()}) == 1,
           "Expected one condition group from identical archives")
    ensure(all(not row["contact_events"]["contact_loss"] and not row["contact_events"]["contact_recovery"]
               for row in reports.values()), "Unexpected historical event")
    out = dict(scope="frozen_state_coverage", independent_conditions=group_count, physical_objects=1,
               object_id=predecessor["object_id"], archived_trials=len(reports),
               sample_periods_s={"physics":dt,"abstract_tactile":dt*config["sample_every_steps"],
                                 "regular_visual_nominal":1/15},
               window_lengths_regular_frames=list(LENGTHS), real_calibration_p0_status=gate["status"],
               request_events=list(EVENTS), slip_labels_scope="all unknown and invalid",
               trial_results=reports, inputs_sha256=checked.verified)
    if write:
        write_json(root/RESULT/"p0_frozen_coverage.json",out)
        with (root/"reports/SIM-E02-B_P0状态与视觉覆盖审计.md").open("x",encoding="utf-8") as f:
            f.write(report_text(out))
    print(json.dumps({"archived_trials":len(reports), "independent_conditions":group_count,
                      "trial_summary":reports[TRIALS[0]],"source_count":len(checked.verified)},ensure_ascii=False))

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path)
    parser.add_argument("--prior-dir",type=Path,required=True)
    args = parser.parse_args()
    base = args.prior_dir.resolve(strict=True)
    root = args.root.resolve(strict=True) if args.root else None
    ensure(root is None or root.parent == base and root.name.startswith("SIM-E02-B_"),
           "Writable root must be a fresh adjacent SIM-E02-B version")
    run(root,base,root is not None)
