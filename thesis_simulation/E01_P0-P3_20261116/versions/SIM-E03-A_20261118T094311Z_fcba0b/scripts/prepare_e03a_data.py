"""Read sealed SIM-E02-B observations into disjoint causal 100 Hz streams."""
import argparse
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path

import numpy as np


PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
B = "SIM-E02-B_20261118T082354Z_1ba6ab"
A = "SIM-E02-A_20261118T074737Z_40d724"
STUDY = Path("datasets/SIM_E02_B")
RESULT = Path("results/SIM_E02_B")
DERIVED = Path("datasets/derived")
SEAL_B = Path("sim_e02b_experiment_manifest.json")
A_CONFIG = Path("configs/abstract_tactile_v1.json")

CONDITIONS = ("nominal", "delay30", "drop_burst")
CLASSES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")
FEATURES = ("left", "right", "valid_left", "valid_right", "missing", "expired", "age_s")
ROBOT = ("opening_m", "commanded_gap_m", "backward_opening_rate_m_s")
ATTEMPT_KEYS = ("run_id", "trial_id", "tactile_tick", "physics_step", "timestamp_sim",
                "delivery_step", "delivery_timestamp_sim", "attempt_status")
DELIVERED_KEYS = (*ATTEMPT_KEYS, "tactile_observation")
SENSOR_KEYS = ("source_type", "measurement_unit", "channel_count", "channel_order", "channel_mapping_status",
               "physical_layout_status", "calibration_status", "time_domain", "valid_mask", "virtual_tactile_left",
               "virtual_tactile_right", "source_step", "source_timestamp_sim", "delivery_step",
               "delivery_timestamp_sim", "quality")
SENSOR_ID = {
    "source_type": "abstract_simulation", "measurement_unit": "dimensionless relative response", "channel_count": 2,
    "channel_order": ["virtual_tactile_left", "virtual_tactile_right"], "channel_mapping_status": "abstract_left_right_only",
    "physical_layout_status": "unresolved", "calibration_status": "unavailable", "time_domain": "frozen_simulation_clock",
}
QUALITY_ID = {
    "observation_available": True, "new_sample": True, "missing": False, "missing_reason": None, "saturation": False,
    "sensor_valid": True, "mapping_valid": True, "calibration_valid": False, "physical_channel_mapping_valid": False,
}
LABEL_KEYS = ("run_id", "trial_id", "physics_step", "timestamp_sim", "state_label", "state_valid", "label_source",
              "contact_state", "interaction_events", "event_id", "slip_label", "slip_validity")
ROBOT_KEYS = ("robot_joint_state", "robot_ee_pose", "gripper_opening", "gripper_command")
JOINTS = tuple(f"Joint{i}" for i in range(1, 7)) + ("left_finger", "right_finger")
SLOT_KEYS = ("slot", "run_id", "trial_id", "frame_id", "physics_step", "timestamp_sim", "regular_sample",
             "visual_source_step", "visual_delivery_step")
NAMED_EVENTS = ("first_contact", "second_side_contact", "contact_loss", "contact_recovery")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def exact(obj, keys, context):
    require(isinstance(obj, dict) and set(obj) == set(keys), f"Unexpected or missing keys in {context}")


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def near(a, b, tolerance=1e-9):
    return finite(a) and finite(b) and abs(a - b) <= tolerance


def sha(path):
    with path.open("rb") as f:
        h = hashlib.sha256()
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
        return h.hexdigest()


def read_json(path):
    with path.open(encoding="utf-8") as f:
        return json.load(f)


def read_rows(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def save_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def save_npz(path, **arrays):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as f:
        np.savez_compressed(f, **arrays)


class Evidence:
    def __init__(self, source, source_a):
        self.b = source
        self.a = source_a
        self.anchors = {}
        self.verified = {}
        for root in (self.b, self.a):
            seal = root / "SHA256SUMS"
            records = [line.split("  ", 1) for line in seal.read_text(encoding="utf-8").splitlines()]
            hashes = {name: digest for digest, name in records}
            require(len(records) == len(hashes), f"Duplicate checksum entries in {root.name}")
            self.anchors[root] = hashes
        path_b = self.source(self.b, SEAL_B, "sealed parent inventory")
        self.b_manifest = read_json(path_b)
        require(self.b_manifest["release"] == self.b.name and self.b_manifest["status"] == "PARTIAL" and
                self.b_manifest["coverage_summary"]["real_calibration_P0"] == "BLOCKED",
                "Unexpected preceding release or real calibration authorization")
        match_a = self.b_manifest["frozen_history"][self.a.name]["manifest_sha256"]
        require(sha(self.a / "SHA256SUMS") == match_a, "Preceding E02-A inventory anchor differed")
        self.b_inventory = self.b_manifest["files"]

    def source(self, root, rel, role):
        rel = Path(rel)
        p = root / rel
        require(not p.is_symlink() and p.resolve(strict=True) == p and root in p.parents,
                f"Source escapes sealed root: {p}")
        expect = self.anchors[root][rel.as_posix()]
        if root == self.b and rel != SEAL_B:
            require(self.b_inventory[rel.as_posix()] == expect, f"Parent manifests disagree: {rel}")
        record = self.verified.get(str(p))
        if record is None:
            actual = sha(p)
            require(actual == expect, f"Source SHA256 mismatch: {p}")
            record = dict(path=str(p), sealed_release=root.name, sha256=actual, roles=[])
            self.verified[str(p)] = record
        if role not in record["roles"]:
            record["roles"].append(role)
        return p


def check_input_config(cfg, evidence):
    require(cfg["physics_dt_s"] == .002 and cfg["sample_every_steps"] == 5 and
            cfg["max_sample_age_s"] == .04 and cfg["measurement_unit"] == SENSOR_ID["measurement_unit"],
            "Unexpected source clock or tactile units")
    require(cfg["conditions"]["nominal"] == dict(reference_force_N=.3, delay_steps=0, dropping=None) and
            cfg["conditions"]["delay30"] == dict(reference_force_N=.3, delay_steps=15, dropping=None) and
            cfg["conditions"]["drop_burst"] == dict(reference_force_N=.3, delay_steps=0,
                dropping=dict(period_ticks=50, start_tick_mod=20, end_tick_mod_inclusive=25)),
            "Unexpected source stress conditions")
    anchor = evidence.b_manifest["abstract_config"]
    require(Path(anchor["path"]).name == A_CONFIG.name and anchor["sha256"] ==
            evidence.verified[str(evidence.a / A_CONFIG)]["sha256"], "Source abstract config disagrees with E02-B")


def attempt_clock(records, trial, expected_len, cfg, cond):
    require(len(records) == expected_len, f"Broken tactile tick count {trial}/{cond}")
    dt = cfg["physics_dt_s"]
    stride = cfg["sample_every_steps"]
    spec = cfg["conditions"][cond]
    attempted = {}
    last = -1.0
    for n, row in enumerate(records):
        exact(row, ATTEMPT_KEYS, "tactile attempt")
        require(row["run_id"] == "SIM_E02_B" and row["trial_id"] == trial, "Tactile source identity mismatch")
        step = row["physics_step"]
        t = row["timestamp_sim"]
        require(type(row["tactile_tick"]) is int and row["tactile_tick"] == n and type(step) is int and
                step == stride * n and near(t, step * dt) and t > last, "Invalid source tick cadence")
        last = t
        planned = step + spec["delay_steps"]
        status = row["attempt_status"]
        drop_rule = spec["dropping"]
        drops = drop_rule is not None and drop_rule["start_tick_mod"] <= n % drop_rule["period_ticks"] <= drop_rule["end_tick_mod_inclusive"]
        # Under the source protocol, a planned delivery can extend beyond the dense record, but
        # the exact dense end is verified offline separately from feature construction.
        if drops:
            require(status == "dropped_assumed", "Drop branch does not match the frozen interval")
        else:
            require(status in ("delivered", "delivery_after_recording"), "Unexpected delivery status")
        if status == "delivery_after_recording":
            require(row["delivery_step"] is None and row["delivery_timestamp_sim"] is None, "After-recording row exposes delivery")
        else:
            require(type(row["delivery_step"]) is int and row["delivery_step"] == planned and
                    near(row["delivery_timestamp_sim"], planned * dt) and row["delivery_timestamp_sim"] >= t,
                    "Tactile delivery disagrees with the frozen delay")
        attempted[n] = row
    return attempted


def delivered_packet(row, attempted):
    exact(row, DELIVERED_KEYS, "tactile delivery")
    tick = row["tactile_tick"]
    require(type(tick) is int and tick in attempted and attempted[tick]["attempt_status"] == "delivered" and
            all(row[k] == attempted[tick][k] for k in ATTEMPT_KEYS), "Delivered row differs from attempted clock or was dropped")
    sensor = row["tactile_observation"]
    exact(sensor, SENSOR_KEYS, "tactile observation")
    require(all(sensor[k] == value for k, value in SENSOR_ID.items()), "Unsupported physical sensor or mapping")
    quality = sensor["quality"]
    exact(quality, (*QUALITY_ID, "sample_age"), "tactile quality")
    require(all(quality[k] is value for k, value in QUALITY_ID.items()),
            "Only observed clean delivered packets use this source schema")
    require(near(quality["sample_age"], row["delivery_timestamp_sim"] - row["timestamp_sim"]),
            "Delivery quality used the wrong clock")
    require([sensor[k] for k in ("source_step", "source_timestamp_sim", "delivery_step", "delivery_timestamp_sim")] ==
            [row[k] for k in ("physics_step", "timestamp_sim", "delivery_step", "delivery_timestamp_sim")],
            "Inconsistent nested sampling or delivery time")
    values = (sensor["virtual_tactile_left"], sensor["virtual_tactile_right"])
    mask = sensor["valid_mask"]
    require(isinstance(mask, list) and len(mask) == 2 and all(flag is True for flag in mask) and
            all(finite(v) and 0 <= v <= 1 for v in values), "Invalid abstract tactile sample")
    return tick, row["physics_step"], row["timestamp_sim"], row["delivery_step"], row["delivery_timestamp_sim"], values


def parse_delivery(rows, attempted):
    packets = [delivered_packet(row, attempted) for row in rows]
    require([p[0] for p in packets] == [k for k, v in attempted.items() if v["attempt_status"] == "delivered"] and
            all(a[4] < b[4] for a, b in zip(packets, packets[1:])), "Missing, duplicate, or reordered delivered packets")
    return packets


def project(attempted, delivered, expires_s):
    clock = [(row["physics_step"], row["timestamp_sim"]) for row in attempted.values()]
    feature = np.zeros((len(clock), len(FEATURES)), np.float32)
    audit = {name: np.full(len(clock), np.nan, np.float64) for name in ("source_time_s", "delivery_time_s")}
    audit.update({name: np.full(len(clock), -1, np.int64) for name in ("source_tick", "source_step", "delivery_step")})
    audit["decision_step"] = np.asarray([s for s, _ in clock], np.int64)
    audit["decision_time_s"] = np.asarray([t for _, t in clock], np.float64)
    cursor = 0
    current = None
    for i, (step, now) in enumerate(clock):
        while cursor < len(delivered) and delivered[cursor][4] <= now:
            current = delivered[cursor]
            cursor += 1
        if current is None:
            feature[i, 4] = 1
            continue
        tick, source_step, source_time, delivery_step, delivery_time, response = current
        require(source_step <= delivery_step <= step and source_time <= delivery_time <= now,
                "A future sample entered the decision")
        age = round(now - source_time, 12)
        audit["source_tick"][i], audit["source_step"][i], audit["delivery_step"][i] = tick, source_step, delivery_step
        audit["source_time_s"][i], audit["delivery_time_s"][i] = source_time, delivery_time
        feature[i, 6] = age
        if age > expires_s:
            feature[i, 4:6] = 1
        else:
            feature[i, :2] = response
            feature[i, 2:4] = 1
    return feature, audit


def check_prefix(attempted, delivered, expires, full_x, full_audit):
    n = len(attempted)
    points = sorted({0, min(1, n - 1), min(3, n - 1), min(25, n - 1), n // 3, n // 2, n - 1} |
                    {i for i in range(1, n) if not np.array_equal(full_x[i, 2:6], full_x[i - 1, 2:6])})
    for i in points:
        truncated = {q: attempted[q] for q in range(i + 1)}
        cutoff = truncated[i]["timestamp_sim"]
        known = [p for p in delivered if p[4] <= cutoff]
        part_x, part_audit = project(truncated, known, expires)
        require(np.array_equal(part_x, full_x[:i+1]) and all(
                np.array_equal(value, full_audit[k][:i+1], equal_nan=True) for k, value in part_audit.items()),
                "Source projector failed a prefix consistency test")
    return len(points)


def parse_dense_labels(rows, trial, dt):
    y = []
    t = []
    named = []
    for i, row in enumerate(rows):
        exact(row, LABEL_KEYS, "independent labels")
        require(row["run_id"] == "SIM_E02_B" and row["trial_id"] == trial and row["physics_step"] == i and
                row["state_valid"] is True and near(row["timestamp_sim"], i * dt) and
                row["label_source"] == "mujoco_positive_contact_force" and
                row["contact_state"] in CLASSES, "Invalid causal label provenance")
        require(row["state_label"] == row["contact_state"] or
                row["state_label"] == "bilateral_hold_component" and row["contact_state"] == "bilateral_contact",
                "Unexpected state label")
        require(row["slip_label"] == "unknown" and row["slip_validity"] is False, "Invalid slip validity for this study")
        y.append(CLASSES.index(row["contact_state"]))
        t.append(row["timestamp_sim"])
        for name in row["interaction_events"]:
            require(name in ("contact_loss", "contact_recovery"), "Unexpected recorded interaction event")
            named.append((name, i))
    require(len(y) > 0 and all(a < b for a, b in zip(t, t[1:])), "Invalid physical label clock")
    return np.asarray(y, np.int64), np.asarray(t, np.float64), named


def physical_events(physical_y, physical_t, recorded, summary, dt):
    raw = summary["events"]
    known = {(e["event"], e["physics_step"]) for e in raw}
    require(set(recorded) == {e for e in known if e[0] in ("contact_loss", "contact_recovery")},
            "Independent label and physical summary event disagree")
    transitions = []
    start = [0, *(i for i in range(1, len(physical_y)) if physical_y[i] != physical_y[i-1]), len(physical_y)]
    by_step = {}
    for i, stop in zip(start, start[1:]):
        e = dict(physics_step=i, time_s=float(physical_t[i]), from_state=int(physical_y[i-1]) if i else None,
                 to_state=int(physical_y[i]), target_stop_step=stop,
                 target_stop_time_s=float(physical_t[stop]) if stop < len(physical_t) else float(physical_t[-1]+dt))
        by_step[i] = e
        if i:
            transitions.append(e)
    first_side_steps = sorted(s for e, s in known if e in ("left_first_contact", "right_first_contact"))
    target = list(recorded)
    if first_side_steps:
        target.append(("first_contact", first_side_steps[0]))
    if len(first_side_steps) == 2:
        target.append(("second_side_contact", first_side_steps[1]))
    events = []
    for name, step in sorted(target, key=lambda item: (item[1], NAMED_EVENTS.index(item[0]))):
        require(step in by_step, f"{name} is not a dense label transition")
        events.append(dict(event=name, **by_step[step]))
    return events, transitions


def command_sample(row, slot):
    exact(row, ("slot", "robot_state", "sensor_observation"), "sealed E02-B feature row")
    require(type(row["slot"]) is int and row["slot"] == slot, "Robot slot does not match causal audit")
    robot = row["robot_state"]
    exact(robot, ROBOT_KEYS, "robot-state diagnostic")
    exact(robot["robot_joint_state"], JOINTS, "public joints")
    exact(robot["robot_ee_pose"], ("position_m", "quaternion_wxyz", "frame"), "public pose")
    cmd = robot["gripper_command"]
    require(isinstance(cmd,list) and len(cmd) == 2 and all(finite(v) for v in cmd)
            and finite(robot["gripper_opening"]), "Invalid public gripper state")
    return robot["gripper_opening"], cmd[1] - cmd[0]


def robot_rows(regular_features, regular_index, trial, clock, dense_t):
    require(len(regular_features) == len(regular_index) and len(regular_index) > 0, "Missing regular feedback")
    stamps = []
    source = []
    last_step = -1
    for i, (row, index) in enumerate(zip(regular_features, regular_index)):
        opening, cmd = command_sample(row, i)
        exact(index, SLOT_KEYS, "regular feedback clock")
        t = index["timestamp_sim"]
        step = index["physics_step"]
        require(index["run_id"] == "SIM_E02_B" and index["trial_id"] == trial and index["slot"] == i and
                index["regular_sample"] is True and type(step) is int and last_step < step < len(dense_t) and
                t == dense_t[step], "Invalid regular public feedback clock")
        rate = (opening - source[-1][0]) / (t - stamps[-1]) if stamps else 0.
        source.append((opening, cmd, rate))
        stamps.append(t)
        last_step = step
    stamps = np.asarray(stamps)
    sf = np.searchsorted(stamps, clock, side="right") - 1
    require(np.all(sf >= 0) and np.all(stamps[sf] <= clock), "No legal source for robot diagnostic")
    return np.asarray(source, np.float32)[sf], stamps[sf]


def label_counts(y):
    return {c: int(np.sum(y == i)) for i, c in enumerate(CLASSES)}


def split_manifest(frozen, accumulated):
    groups = frozen["groups"]
    preexisting = frozen["balanced_contact_prototype_candidate"]["groups"]
    legacy = sorted(t for g, v in groups.items() if g == "legacy_frozen_nominal_duplicated" for t in v["trial_ids"])
    require(legacy == ["nominal_01", "nominal_02"], "Legacy repeat separation changed")
    mapped = {t: g for g, v in groups.items() for t in v["trial_ids"] if t in accumulated}
    require(set(mapped) == set(accumulated) and len(set(mapped.values())) == 11, "A source identity is missing or duplicated")
    by_trial = {x["trial_id"]: x for x in frozen["trials"]}
    require(len({by_trial[t]["trajectory_sha256"] for t in accumulated}) == 11 and
            all(mapped[t] == accumulated[t]["source_group_id"] for t in accumulated),
            "Sealed source IDs or normalized trajectory provenance disagree")
    roles = ("train", "validation", "test")
    initial = [list(preexisting[role]) for role in roles]
    no_contact = sorted(t for t in accumulated if all(row == 0 for row in accumulated[t]["physical_class_counts_list"][1:]))
    require(no_contact == ["view_a_01","view_a_02","view_clip_01"], "Pure no-contact source set changed")
    partitions = [sorted(group + [mapped[t]]) for group, t in zip(initial, no_contact)]
    require(sorted(g for part in partitions for g in part) == sorted(mapped.values()), "Partition is not disjoint/exhaustive")
    folds = []
    for i in range(3):
        assignment = {role: partitions[(i+j)%3] for j,role in enumerate(roles)}
        trials = {role: sorted(t for t, g in mapped.items() if g in assignment[role]) for role in roles}
        support = {role: {c: sum(accumulated[t]["decision_class_counts"][c] for t in trials[role]) for c in CLASSES}
                   for role in roles}
        require(all(all(p.values()) for p in support.values()), "At least one partition lost class support")
        folds.append(dict(fold_id=f"fold_{i}", **trials, source_groups=assignment, support=support))
    require(sorted(t for f in folds for t in f["test"]) == sorted(accumulated),
            "Outer test support duplicates or omits source groups")
    return dict(schema_version=1, policy="Rotate the three sealed balanced grasp role partitions, attach one pure no-contact trajectory to each role in trial-name order, outer tests disjoint",
                class_order=list(CLASSES), trial_to_source_group=mapped, folds=folds,
                historical_excluded={"legacy_frozen_nominal_duplicated":legacy}, derivative_inherits_source_group=True,
                eligible_unique_sources=11, same_object_only=True)


def test_injections(attempts, delivered, robot_feature, expires):
    raw = delivered[0]
    tests = []
    def rejects(name, fn):
        try:
            fn()
        except ValueError:
            tests.append(name)
        else:
            raise AssertionError(f"Data boundary allowed {name}")
    mutations = (("label_root", (), "state_label"), ("force_sensor", ("tactile_observation",), "left_contact_force_gt"),
                 ("label_quality", ("tactile_observation", "quality"), "state_label"),
                 ("time_proxy", ("tactile_observation",), "elapsed_from_trial_start"),
                 ("object_pose", ("tactile_observation",), "object_pose_gt"),
                 ("visual_feature", ("tactile_observation",), "yolo_confidence"))
    for name, branches, key in mutations:
        altered = deepcopy(raw)
        node = altered
        for branch in branches:
            node = node[branch]
        node[key] = 0.
        rejects(name, lambda: delivered_packet(altered, attempts))
    with_future = deepcopy(raw)
    with_future["delivery_timestamp_sim"] += .010
    rejects("future_delivery_metadata", lambda: delivered_packet(with_future, attempts))
    wrong_type = deepcopy(raw)
    wrong_type["tactile_observation"]["source_type"] = "real_skin"
    rejects("wrong_source_type", lambda: delivered_packet(wrong_type, attempts))
    wrong = deepcopy(robot_feature)
    wrong["robot_state"]["contact_state_gt"] = "bilateral"
    rejects("truth_in_robot_path", lambda: command_sample(wrong, 0))
    future = delivered_packet(raw, attempts)
    if future[4] > attempts[0]["timestamp_sim"]:
        # Full replay contains future packets but first decision must be unavailable.
        x, _ = project({0: attempts[0]}, [future], expires)
        require(tuple(x[0]) == (0.,0.,0.,0.,1.,0.,0.), "Future sample was consumed by first decision")
        tests.append("delivery_later_than_query_excluded")
    else:
        raise AssertionError("Future exclusion test needs the delayed condition")
    tests.append("quality_mask_checked_separately_from_zero")
    return tests


def docs(evidence):
    base = evidence.b
    roles = {
        "reports/SIM-E02-B_多接触状态与视觉可用性覆盖报告.md":"prior acceptance",
        "reports/SIM-E02-B_多模态时序数据完整性报告.md":"prior clock and interface",
        "reports/SIM-E02-B_数据划分与防泄漏方案.md":"prior full-source partition protocol",
        "reports/SIM-E02-B_SIM-E03训练准入评估.md":"prior scope and bounded training readiness",
        "scripts/multimodal_b.py":"previous 15 Hz observation whitelist",
    }
    for rel, role in roles.items():
        content = evidence.source(base, rel, role).read_text(encoding="utf-8")
        require(len(content) > 100, f"Missing sealed documentation {rel}")
    summary = read_json(evidence.source(base, RESULT/"gate_assessment.json", "scope authorization context"))
    require(summary["SIM_E03_prototype"] == "LIMITED_CONTACT_ONLY" and summary["real_calibration_P0"] == "BLOCKED",
            "Predecessor scope or real calibration status disagreed")


def build(output, source, source_a):
    evidence = Evidence(source, source_a)
    docs(evidence)
    cfg = read_json(evidence.source(source_a, A_CONFIG, "frozen 100 Hz observational model and stress alternatives"))
    check_input_config(cfg, evidence)
    frozen = read_json(evidence.source(source, RESULT/"split_and_shortcut_audit.json", "full-source group identity and partition plan"))
    verify = read_json(evidence.source(source, RESULT/"multimodal_validation.json", "earlier whitelist and sensor scope proof"))
    require(verify["status"] == "PASS" and verify["source_type"] == "abstract_simulation" and verify["channel_count"] == 2
            and not verify["physical_channel_mapping_valid"] and not verify["calibration_valid"] and
            len(verify["rejected_loader_cases"]) >= 15, "Prior whitelist/observation examination was incomplete")
    trials = sorted(t["trial_id"] for t in frozen["trials"] if t["eligible_for_diagnostic"])
    require(len(trials) == 11 and set(trials) == set(verify["trials"]), "New group eligibility changed")
    dt = cfg["physics_dt_s"]
    stride = cfg["sample_every_steps"]
    expire = cfg["max_sample_age_s"]
    accumulated = {}
    indices = {}
    injections = None
    for trial in trials:
        print(f"Validating {trial}", flush=True)
        binpath = STUDY/"physics_truth"/trial
        summary_path = evidence.source(source, binpath/"summary.json", "sealed physical event association and source ID")
        summary = read_json(summary_path)
        require(summary["trial_id"] == trial and summary["object_id"] == "CARTON_REAL_001" and summary["dt_s"] == dt
                and not summary["pilot"] and summary["status"] == "complete_guarded_physics",
                "Selected trial is outside the frozen formal scope")
        group = summary["physical_condition_id"]
        require(group == verify["trials"][trial]["physical_source_group"], "Formal source IDs differ")
        label_path = evidence.source(source, STUDY/"research_labels"/(trial+".jsonl"), "independent dense contact labels and truth events")
        physical_y, physical_t, recorded = parse_dense_labels(read_rows(label_path), trial, dt)
        require(summary["dense_full_truth_rows"] == len(physical_y), "Dense label count disagrees with source")
        events, transitions = physical_events(physical_y, physical_t, recorded, summary, dt)
        ys = physical_y[::stride]
        dspan = label_counts(physical_y)
        stat = dict(source_group_id=group, physical_steps=len(physical_y),
                    physical_class_counts=dspan, physical_class_counts_list=list(dspan.values()),
                    physical_class_durations_s={k:n*dt for k,n in dspan.items()},
                    decision_class_counts=label_counts(ys), decision_ticks=len(ys),
                    state_transition_count=len(transitions), event_counts=dict(Counter(e["event"] for e in events)),
                    contact_loss_s=[e["time_s"] for e in events if e["event"]=="contact_loss"],
                    contact_recovery_s=[e["time_s"] for e in events if e["event"]=="contact_recovery"],
                    conditions={})
        accumulated[trial] = stat
        save_npz(output/DERIVED/"labels"/(trial+".npz"), y=ys)
        save_json(output/DERIVED/"audit"/(trial+"_events.json"), dict(
            trial_id=trial, source_group_id=group, events=events, transitions=transitions, physical_step_s=dt,
            label_source=str(label_path), label_source_sha256=evidence.verified[str(label_path)]["sha256"],
            summary_source=str(summary_path), summary_sha256=evidence.verified[str(summary_path)]["sha256"],
            stability={"value":None,"valid":False}, slip={"value":None,"valid":False}))
        store = STUDY/"sensor_observation"/"nominal"/trial
        robot_source = evidence.source(source, store/"camera_model_input.jsonl", "separate public gripper diagnostics")
        robot_clock_path = evidence.source(source, store/"regular_slot_index.jsonl", "separate public feedback sampling clock")
        public_rows = read_rows(robot_source)
        public_clock = read_rows(robot_clock_path)
        index = dict(labels=str(label_path), physical_event_summary=str(summary_path), source_group_id=group,
                     robot_state=str(robot_source), robot_clock=str(robot_clock_path), tactile={})
        indices[trial] = index
        for cond in CONDITIONS:
            stack = STUDY/"sensor_observation"/cond/trial
            s_path = evidence.source(source, stack/"tactile_samples.jsonl", "eligible delivered abstract observation")
            a_path = evidence.source(source, stack/"tactile_attempts.jsonl", "100 Hz decision clock and delivery schedule only")
            check_b = verify["trials"][trial]["branches"][cond]["audit_hashes"]
            require(all(evidence.verified[str(p)]["sha256"] == check_b[p.name] for p in (s_path,a_path)),
                    "Tactile trace disagrees with predecessor branch provenance")
            raw_attempts = read_rows(a_path)
            raw_samples = read_rows(s_path)
            attempts = attempt_clock(raw_attempts, trial, len(ys), cfg, cond)
            packets = parse_delivery(raw_samples, attempts)
            x, audit = project(attempts, packets, expire)
            require(np.array_equal(audit["decision_time_s"], physical_t[::stride]), "100 Hz clock is not source physical time")
            delay_steps = cfg["conditions"][cond]["delay_steps"]
            require(all((row["attempt_status"] == "delivery_after_recording") ==
                        (row["physics_step"] + delay_steps >= len(physical_t)) for row in raw_attempts),
                    "Tactile schedule exceeded the saved time domain")
            require(np.all(x[:, 2] == x[:, 3]) and np.all((x[:, 2] + x[:, 4]) == 1) and
                    np.all(x[x[:, 4]>0,:2] == 0) and np.all(x[:,5]<=x[:,4]), "Invalid validity mask or placeholder contract")
            aligned_control, control_t = robot_rows(public_rows, public_clock, trial, audit["decision_time_s"], physical_t)
            audit["robot_source_time_s"] = control_t
            # Prefix comparison excludes the separate robot diagnostic clock, handled above with independent as-of.
            prefixes = check_prefix(attempts, packets, expire, x, audit)
            if cond == "nominal":
                save_npz(output/DERIVED/"robot"/(trial+".npz"), X=aligned_control)
                require(np.array_equal(audit["source_step"], audit["decision_step"]), "Unexpected nominal age")
            if cond == "delay30" and injections is None:
                injections = test_injections(attempts, raw_samples, public_rows[0], expire)
            save_npz(output/DERIVED/"observations"/cond/(trial+".npz"), X=x)
            save_npz(output/DERIVED/"audit"/cond/(trial+".npz"), **audit)
            usable = x[:,2] > 0
            expired = x[:,5] > 0
            stat["conditions"][cond] = dict(
                attempts=len(attempts), delivered=len(packets), attempt_outcomes=dict(Counter(a["attempt_status"] for a in raw_attempts)),
                decision_usable=int(np.sum(usable)), decision_missing=int(np.sum(~usable)),
                decision_expired=int(np.sum(expired)), decision_no_prior_delivery=int(np.sum(audit["source_tick"]<0)),
                decision_valid_target_support=label_counts(ys[usable]), prefix_checks=prefixes)
            index["tactile"][cond] = dict(attempt_clock=str(a_path), delivered_packets=str(s_path))
    split = split_manifest(frozen, accumulated)
    save_json(output/"configs/split_manifest.json", split)
    save_json(output/"configs/label_schema.json", dict(schema_version=1, classes={str(i):c for i,c in enumerate(CLASSES)},
              truth_label_field="contact_state", label_definition="MuJoCo positive normal contact force, left and right geometry",
              positive_normal_force_threshold_N=1e-6, bilateral_hold="bilateral_contact", stable_grasp_training_label=False,
              stability={"value":None,"valid":False}, slip={"value":None,"valid":False},
              histories_do_not_cross_trials=True))
    save_json(output/"configs/feature_schema.json", dict(schema_version=1,tactile_features=list(FEATURES),
              feature_partition="observations only; no absolute time, trial ID, force, contact label, scene, or robot feature",
              valid_mask_status="the source provides a shared pair mask; both mirrored values preserve the source availability",
              raw_age_s="actual simulation decision time minus accepted-past packet's sample time, inclusive 40 ms boundary",
              age_placeholder_when_no_history=0, response_placeholder_when_unusable=0,
              missing_includes_expired=True, expired_has_last_past_provenance=True,
              diagnostic_robot_features=list(ROBOT), robot_clock="strictly as-of 15 Hz sealed public gripper feedback",
              tactile_sampling_hz=100, sampling_assumed=True, source_type="abstract_simulation", channel_count=2,
              calibration_valid=False, physical_channel_mapping_valid=False))
    save_json(output/"audit/p0_source_manifest.json", dict(schema_version=1,source_inventories={
              root.name:sha(root/"SHA256SUMS") for root in (source,source_a)}, checked_files=evidence.verified, trial_sources=indices))
    save_json(output/"audit/p0_p1_data_audit.json", dict(status="PASS",decision_rate_Hz=100,logical_order="delivery at t becomes available before the decision at t",
              actual_observation_only_feature_array=True, source_group_disjoint_roles=True,
              outer_tests_disjoint_and_exhaustive=True, branch_count=len(trials)*len(CONDITIONS),
              all_100hz_tactile_ticks_preserved=True, explicit_zero_placeholder_with_validity=True, prototype_group_count=11,
              decoder_negative_checks=injections, prior_whitelist_rejections=verify["rejected_loader_cases"],
              selected_reports="verified by targeted SHA256, no recursive predecessor data scan",
              conditions=cfg["conditions"], trial_statistics=accumulated))
    print(f"Prepared {len(trials)} physical sources, {len(trials)*len(CONDITIONS)} causal observation streams.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--source", type=Path, default=PARENT/B)
    parser.add_argument("--source-a", type=Path, default=PARENT/A)
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    source = args.source.resolve(strict=True)
    source_a = args.source_a.resolve(strict=True)
    require(root != source and root != source_a and root not in source.parents and root not in source_a.parents and
            source not in root.parents and source_a not in root.parents, "Output must be isolated from prior versions")
    build(root, source, source_a)


if __name__ == "__main__":
    main()
