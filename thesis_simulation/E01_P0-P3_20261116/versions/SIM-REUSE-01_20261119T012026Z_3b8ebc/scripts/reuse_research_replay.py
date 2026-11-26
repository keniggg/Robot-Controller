"""Bridge native measurements to the frozen research consumers in shadow mode."""
import argparse
from collections import Counter
import hashlib
import importlib.util
from itertools import islice
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

E03 = "SIM-E03-A_20261118T094311Z_fcba0b"
E04 = "SIM-E04-A_20261118T101611Z_abd829"
R0 = "R0_quality"
PUBLIC = {
    "stamp_s", "step", "run_id", "model_sha256", "joint_position",
    "joint_velocity", "aperture_cad_m", "opening_m", "commanded_gap_m",
    "joint_limits_ok", "command_limits_ok",
}
JOINTS = [f"Joint{i}" for i in range(1, 7)] + ["left_finger", "right_finger"]


def require(condition, explanation):
    if not condition:
        raise ValueError(explanation)


def sha(path):
    checksum = hashlib.sha256()
    with Path(path).open("rb") as src:
        for block in iter(lambda: src.read(1 << 20), b""):
            checksum.update(block)
    return checksum.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def lines(path):
    with Path(path).open(encoding="utf-8") as stream:
        for row in stream:
            yield json.loads(row)


def write(path, doc):
    with path.open("x", encoding="utf-8") as dst:
        json.dump(doc, dst, ensure_ascii=False, allow_nan=False, indent=2)
        dst.write("\n")


def line(handle, doc):
    handle.write(json.dumps(doc, allow_nan=False, ensure_ascii=False, separators=(",", ":")) + "\n")


def load_verified_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class FrozenResearch:
    """Bind executable research modules and consumed data to sealed inventory."""

    def __init__(self, versions):
        self.versions = versions.resolve(strict=True)
        self.inputs = {}
        self.inventory = {}
        for name in (E03, E04):
            self.seal(name)
        self.rule = load_verified_module("sim_reuse_frozen_train_replay", self.file(E03, "scripts/train_replay.py"))
        self.controller = load_verified_module("shadow_controller", self.file(E04, "scripts/shadow_controller.py"))
        self.packet_tools = load_verified_module("sim_reuse_frozen_shadow_replay", self.file(E04, "scripts/shadow_replay.py"))
        self.train_cfg_path = self.file(E03, "configs/training_protocol.json")
        self.train_cfg = read(self.train_cfg_path)
        self.cfg_path = self.file(E04, "configs/control_decision_protocol.json")
        self.config = read(self.cfg_path)

    def seal(self, name):
        if name not in self.inventory:
            path = self.versions / name / "SHA256SUMS"
            self.inputs[str(path)] = sha(path)
            self.inventory[name] = {r: d for d, r in (ln.split("  ", 1)
                                    for ln in path.read_text().splitlines() if ln)}
        return self.inventory[name]

    def file(self, name, relative, expected=None):
        base = self.versions / name
        path = (base / relative).resolve(strict=True)
        require(base in path.parents, "Source escaped a sealed version")
        digest = self.seal(name).get(str(path.relative_to(base)))
        require(digest is not None and (expected is None or digest == expected), "Source not pinned in archive")
        if str(path) not in self.inputs:
            require(sha(path) == digest, "Archived source changed: " + str(path))
            self.inputs[str(path)] = digest
        return path

    def absolute_file(self, original, expected=None):
        relative = Path(original).relative_to(self.versions)
        return self.file(relative.parts[0], Path(*relative.parts[1:]), expected)

    def threshold(self, fold):
        file = self.file(E03, Path("models") / fold / "R0.json")
        picked = read(file)
        require(picked["config_sha256"] == sha(self.train_cfg_path)
                and picked["split_sha256"] == sha(self.file(E03, "configs/split_manifest.json")),
                "Frozen threshold provenance mismatch")
        return picked["selected"][R0], sha(file)

    def predict(self, work, x, clocks, fold):
        params, checkpoint = self.threshold(fold)
        age_limit = self.train_cfg["quality"]["tactile_max_age_s"]
        require(len(x) == len(clocks[0]) and x.ndim == 2 and x.shape[1] == 7
                and tuple(self.rule.FEATURES) == ("left", "right", "valid_left", "valid_right", "missing", "expired", "age_s"),
                "R0 schema or alignment changed")
        raw = self.rule.rule(x, params["threshold_left_right_relative"], params["release_to_entry_ratio"],
                             params["audit_hold_ticks"], age_limit, True)
        gated = np.where(self.rule.valid_rows(x, age_limit), raw, -1)
        method_id = f"{fold}/{R0}/{checkpoint[:16]}"
        self.rule.publish_trial(work, x, *clocks, {R0: (raw, gated, None)},
                                {R0: method_id}, sha(self.train_cfg_path)[:16], self.train_cfg)
        return checkpoint

    def shadow(self):
        return self.controller.ShadowController(self.config, sha(self.cfg_path))


def archived(versions, output, trial):
    research = FrozenResearch(versions)
    source_map = read(research.file(E04, "audit/p0_replay_source_manifest.json"))
    manifest = read(research.file(E04, "results/SIM_E04_A/replay_manifest.json"))
    scenarios = [row for row in source_map["streams"] if row["trial_id"] == trial]
    require(scenarios, "Chosen trial is not present in the sealed binding")
    source = source_map["trials"][trial]
    for key in ("camera_model_input", "regular_slot_index"):
        research.absolute_file(source[key], source_map["input_sources"][source[key]]["sha256"])
    camera = research.packet_tools.public_frames(trial, source, source_map["limits"])
    output.mkdir(parents=True, exist_ok=False)
    results = []
    for entry in scenarios:
        name, fold = entry["condition"], entry["fold_id"]
        fold_meta = next(x for x in read(research.file(E03, "configs/split_manifest.json"))["folds"]
                         if x["fold_id"] == fold)
        require(trial in fold_meta["test"] and trial not in fold_meta["train"] + fold_meta["validation"],
                "Trial is not held out for its frozen R0 fold")
        work = output / name
        work.mkdir()
        verified = {field: research.absolute_file(entry[field + "_path"], entry[field + "_sha256"])
                    for field in ("observation", "clock", "prediction")}
        x = research.rule.Inputs(research.versions / E03).tactile(trial, name)
        times, origins, deliveries = research.rule.Inputs(research.versions / E03).clocks(trial, name)
        clocks = (times, origins, deliveries)
        checkpoint = research.predict(work / "r0_estimates.jsonl", x, clocks, fold)
        actual = list(lines(work / "r0_estimates.jsonl"))
        prefix = len(times) // 2
        research.predict(work / "r0_prefix.jsonl", x[:prefix], tuple(c[:prefix] for c in clocks), fold)
        require(list(lines(work / "r0_prefix.jsonl")) == actual[:prefix], "Prefix diverged")
        expected = list(lines(verified["prediction"]))
        rec = next(m for m in manifest["outputs"] if m["trial_id"] == trial and m["condition"] == name)
        prior = list(lines(research.file(E04, rec["path"], rec["sha256"])))
        require(len(actual) == len(expected) == len(prior) == entry["rows"], "Prior stream length changed")
        controller = research.shadow()
        actions = Counter()
        asof = 0
        nil_vision = dict(observation_valid=False, target_localization_valid=False,
                          source_time_s=None, delivery_time_s=None)
        with (work / "shadow_decisions.jsonl").open("x", encoding="utf-8") as stream:
            for i, (p, frozen, advice) in enumerate(zip(actual, expected, prior)):
                t = float(times[i])
                estimate = p["methods"][R0]
                require(estimate == frozen["methods"][R0], "Frozen R0 differs at " + str(i))
                source_s, delivery_s = (research.packet_tools.scalar_or_none(a[i]) for a in (origins, deliveries))
                age_s = t - source_s if source_s is not None else None
                require((source_s is None and delivery_s is None) or source_s <= delivery_s <= t + 1e-8,
                        "Tactile timestamp arrived from the future")
                selected = research.packet_tools.estimate_for_packet(
                    estimate, R0, fold, x[i], t, age_s, source_map["estimator_config_tag"], checkpoint)
                while asof + 1 < len(camera) and camera[asof + 1][1] <= t + 1e-8:
                    asof += 1
                robot = camera[asof][2]
                require(robot == advice["robot_observation"], "Causal as-of robot selection differs")
                packet = dict(timestamp_sim=t, source_group_id=source["source_group_id"], estimator_id=R0,
                              controller_mode="SHADOW_EVALUATE",
                              contact=dict(**selected, source_time_s=source_s, delivery_time_s=delivery_s),
                              visual=nil_vision, robot=robot, planning=None)
                decision = controller.step(packet)
                require(decision == advice["methods"][R0]["advisory"], "Frozen E04-A advice differs at " + str(i))
                require(decision["motion_permitted"] is False, "Unexpected movement permission")
                line(stream, {"inputs": packet, "shadow": decision})
                actions[decision["proposed_action"]] += 1
        results.append(dict(condition=name, trial=trial, fold=fold, decisions=len(actual), prefix_matches=prefix,
                            exact_r0_matches=len(actual), exact_shadow_matches=len(actual), actions=dict(actions),
                            truth_fields_to_controller=0))
    write(output / "result.json", dict(
        status="PASS", scope="archived_E02_B_sensor_only_shadow", sources_sha256=research.inputs, streams=results,
        live_vision=False, new_physics_trials=0, motion_permissions=0, actuator_writes=0, training=False))
    print("Archived R0/E04 shadow", sum(r["decisions"] for r in results), "exact matching ticks")


def validate_native_mjcf(model):
    contents = ET.parse(model).getroot()
    joint_elements = {row.attrib["name"]: row for row in contents.findall("./worldbody//joint")
                      if "name" in row.attrib}
    actuator_elements = list(contents.find("actuator"))
    require([row.get("joint") for row in actuator_elements] == JOINTS and
            all(row.tag == "position" and row.get("gear", "1") == "1" for row in actuator_elements),
            "Unknown native actuator order or transmission")
    qranges = [tuple(map(float, joint_elements[name].attrib["range"].split())) for name in JOINTS]
    command = [tuple(map(float, x.attrib["ctrlrange"].split())) for x in actuator_elements]
    # The accepted A XML uses MuJoCo's default timestep. Bind its compiled
    # value to the original a_physics_worker scene receipt.
    scene = read(model.parent / "manifest.json")
    require(scene["model_sha256"] == sha(model) and scene["hardware_connected"] is False
            and scene["mujoco_version"] == "3.2.3"
            and [scene[key] for key in ("nq", "nv", "nu")] == [15, 14, 8],
            "Original A compiled scene receipt does not bind this XML")
    dt = float(scene["timestep_sec"])
    specified_dt = contents.find("option").get("timestep")
    require(abs(dt - 0.002) < 1e-10 and (specified_dt is None or float(specified_dt) == dt),
            "Unsupported or conflicting native simulation clock")
    require(all(len(pair) == 2 and all(math.isfinite(v) for v in pair) and pair[0] < pair[1]
                for pair in qranges + command), "Invalid native joint or actuator limits")
    return qranges, command, dt


def numeric_vector(row, key):
    values = row[key]
    require(type(values) is list and len(values) == 8 and all(
        type(n) in (int, float) and math.isfinite(n) for n in values), "Invalid native " + key)
    return [float(n) for n in values]


def project_native(trajectory, model, destination, max_steps=None):
    """Only this raw-file boundary opens the mixed native trajectory."""
    model_sha = sha(model)
    qb, cb, dt = validate_native_mjcf(model)
    last_time, last_step, run_id, cycle = -1.0, 0, None, None
    count = 0
    with destination.open("x", encoding="utf-8") as stream:
        for raw in islice(lines(trajectory), max_steps):
            stamp, step = raw["simulation_time_sec"], raw["real_mj_step_calls"]
            require(raw.get("mode") == "live_mj_step" and raw.get("hardware_connected") is False
                    and raw.get("model_sha256") == model_sha and type(stamp) in (int, float)
                    and type(step) is int and step == last_step + 1 and type(raw["round_step"]) is int
                    and raw["round_step"] == step and math.isfinite(stamp)
                    and stamp > last_time and abs(stamp - step * dt) < 1e-7,
                    "Unexpected native physics source, reset, step or time")
            if count == 0:
                run_id, cycle = raw["run_id"], raw["cycle"]
            require(raw["run_id"] == run_id and raw["cycle"] == cycle and type(run_id) is str and run_id,
                    "Native trace mixed run or cycle identities")
            feedback = raw["measurement"]
            q, v, ctrl = (numeric_vector(feedback, key) for key in ("joint_qpos", "joint_qvel", "ctrl"))
            gap = feedback["aperture_m"]
            require(type(gap) in (int, float) and math.isfinite(gap), "No native CAD aperture")
            projected = dict(stamp_s=stamp, step=step, run_id=run_id, model_sha256=model_sha,
                             joint_position=q, joint_velocity=v, aperture_cad_m=gap, opening_m=q[-1] - q[-2],
                             commanded_gap_m=ctrl[-1] - ctrl[-2],
                             joint_limits_ok=all(lo - 1e-9 <= p <= hi + 1e-9 for p, (lo, hi) in zip(q, qb)),
                             command_limits_ok=all(lo - 1e-9 <= p <= hi + 1e-9 for p, (lo, hi) in zip(ctrl, cb)))
            line(stream, projected)
            last_time, last_step, count = stamp, step, count + 1
    require(count > 0, "No finite native samples")
    return count, model_sha


def native(versions, output, trajectory, model, max_steps=None):
    require(max_steps is None or max_steps >= 5, "Native step prefix below one decision tick")
    research = FrozenResearch(versions)
    output.mkdir(parents=True, exist_ok=False)
    public_path = output / "public_joint_feedback.jsonl"
    n, model_sha = project_native(trajectory, model, public_path, max_steps)
    # No observer claims are needed from the native mixed trace after projection.
    frames = []
    for projected in lines(public_path):
        require(set(projected) == PUBLIC, "Nonpublic frame field in algorithm partition")
        if projected["step"] % 5 == 0:
            frames.append(projected)
    require(frames, "Native recording too short for a 100 Hz candidate tick")
    times = np.array([p["stamp_s"] for p in frames])
    unavailable = np.zeros((len(frames), 7), dtype=np.float32)
    unavailable[:, 4] = 1
    no_clock = np.full(len(frames), np.nan)
    # Fold_2 frozen parameters are used only to verify the all-missing interface.
    research.predict(output / "r0_estimates.jsonl", unavailable, (times, no_clock, no_clock), "fold_2")
    shadow = research.shadow()
    actions = Counter()
    reasons = Counter()
    with (output / "shadow_decisions.jsonl").open("x", encoding="utf-8") as stream:
        for row, prediction in zip(frames, lines(output / "r0_estimates.jsonl")):
            method = prediction["methods"][R0]
            require(method["decision_valid"] is False and method["contact_state"] is None,
                    "Unbound native tactile feed generated a contact estimate")
            t = row["stamp_s"]
            robot = dict(valid=row["command_limits_ok"], joint_limits_ok=row["joint_limits_ok"],
                         opening_m=row["opening_m"], commanded_gap_m=row["commanded_gap_m"],
                         source_time_s=t, delivery_time_s=t)
            packet = dict(timestamp_sim=t, source_group_id=row["run_id"], estimator_id=R0,
                          controller_mode="SHADOW_EVALUATE",
                          contact={**{k: method[k] for k in research.packet_tools.CONTACT_PACKET},
                                   "source_time_s": None, "delivery_time_s": None},
                          visual=dict(observation_valid=False, target_localization_valid=False,
                                      source_time_s=None, delivery_time_s=None),
                          robot=robot, planning=None)
            decision = shadow.step(packet)
            require(decision["motion_permitted"] is False, "Unexpected native movement permission")
            actions[decision["proposed_action"]] += 1
            reasons.update(decision["gate_reasons"])
            line(stream, dict(inputs=packet, shadow=decision))
    write(output / "result.json", dict(
        status="PASS_public_adapter_only", source=str(trajectory), source_sha256=sha(trajectory),
        model=str(model), model_sha256=model_sha, scene_receipt_sha256=sha(model.parent / "manifest.json"),
        frozen_research_sources_sha256=research.inputs,
        public_frames=n, shadow_decision_ticks=len(frames), step_prefix_limit=max_steps,
        action_counts=dict(actions), gate_reasons=dict(reasons),
        robot_public_clock_scope="original a_physics_worker simulation ticks; offline zero simulated transport lag",
        measured_opening_scope="joint gap; native CAD aperture separately retained in public trace",
        contact_scope="all missing: native simulator-side abstract tactile producer not yet attached",
        vision_scope="availability of native RGB-D is recorded by the original owner; no qualified localization in shadow",
        labels_loaded_by_estimator=False, estimator_fields_from_raw_contact=0, movement_permissions=0,
        new_actuator_writes=0, training=False, closed_loop=False))
    print("Native public adapter", n, "frames,", len(frames), "causal shadow decisions, no attached tactile producer")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    sub = parser.add_subparsers(dest="mode", required=True)
    archived_cli = sub.add_parser("archived")
    archived_cli.add_argument("--trial", default="loss_left_01")
    native_cli = sub.add_parser("native")
    native_cli.add_argument("--trajectory", type=Path, required=True)
    native_cli.add_argument("--model", type=Path, required=True)
    native_cli.add_argument("--max-steps", type=int)
    args = parser.parse_args()
    if args.mode == "archived":
        archived(args.versions, args.output, args.trial)
    else:
        native(args.versions, args.output, args.trajectory, args.model, args.max_steps)
