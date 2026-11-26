"""Independent checks on persisted SIM-E02-A observations, clocks and loader boundary."""
import argparse
from collections import Counter
from copy import deepcopy
from math import isclose
from pathlib import Path

from build_observations import checked_model_row, iter_model_inputs
from study import E01, TRIALS, check_root, jsonl, load, save

DATA = Path("datasets/SIM_E02_A")
SOURCE_DATA = Path("datasets/SIM_E01")
RESPONSE = ("virtual_tactile_left", "virtual_tactile_right")
FORCE = ("left_contact_force_gt", "right_contact_force_gt")
KEY = ("run_id", "trial_id", "frame_id", "physics_step", "timestamp_sim", "regular_sample")
UNIT = "dimensionless relative response"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def values(record):
    return tuple(record[key] for key in RESPONSE)


def camera_tactile(row):
    return row["sensor_observation"]["tactile_observation"]


def check_stream(dense, attempts, samples, condition, config):
    cadence, dt = config["sample_every_steps"], config["physics_dt_s"]
    reference, delay, rule = condition["reference_force_N"], condition["delay_steps"], condition["dropping"]
    stages = range(0, len(dense), cadence)
    require(len(stages) == len(attempts), "Incorrect scheduled attempts")
    samples_by_step = {row["physics_step"]: row for row in samples}
    require(len(samples_by_step) == len(samples), "Duplicate sample")
    classified = Counter()
    first = {}
    for source, attempt in zip(stages, attempts):
        tick = source // cadence
        due = source + delay
        dropped = rule and rule["start_tick_mod"] <= tick % rule["period_ticks"] <= rule["end_tick_mod_inclusive"]
        expected_status = "dropped_assumed" if dropped else "delivery_after_recording" if due >= len(dense) else "delivered"
        require((source, tick, dense[source]["timestamp_sim"], expected_status) ==
                tuple(attempt[key] for key in ("physics_step", "tactile_tick", "timestamp_sim", "attempt_status")),
                "Attempt schedule differs from frozen config")
        classified[expected_status] += 1
        if expected_status != "delivered":
            require(source not in samples_by_step, "Nondelivery emitted a measurement")
            continue
        row = samples_by_step[source]
        require(row["delivery_step"] == due and row["delivery_timestamp_sim"] == dense[due]["timestamp_sim"],
                "Delivery timestamp differs from source clock")
        observation = row["tactile_observation"]
        require(observation["channel_count"] == 2 and observation["measurement_unit"] == UNIT and
                observation["source_type"] == "abstract_simulation" and
                observation["channel_mapping_status"] == "abstract_left_right_only" and
                observation["calibration_status"] == "unavailable" and
                observation["physical_layout_status"] == "unresolved" and observation["valid_mask"] == [True, True],
                "Abstract descriptor mismatch")
        require(observation["quality"]["calibration_valid"] is False and
                observation["quality"]["physical_channel_mapping_valid"] is False, "Invalid physical scope")
        require(isclose(observation["quality"]["sample_age"], delay*dt, abs_tol=1e-12), "Wrong age at delivery")
        for side, value, key in zip(("left", "right"), values(observation), FORCE):
            f = dense[source][key]
            require(value == f/(f+reference) and 0 <= value < 1, "Wrong side, baseline or response")
            if value > 0 and side not in first:
                first[side] = [source, due]
    require(classified["delivered"] == len(samples), "Unexpected emitted sample")
    return dict(counts=dict(classified), first_positive_source_and_delivery_step=first)


def check_camera(frames, samples, aligned, config, model_only=False):
    require(len(frames) == len(aligned), "Incorrect number of aligned frames")
    index = 0
    previous = None
    stats = Counter()
    for frame, row in zip(frames, aligned):
        step = frame["physics_step"]
        if not model_only:
            require(tuple(frame[k] for k in KEY) == tuple(row[k] for k in KEY), "Changed original frame identity or time")
        while index < len(samples) and samples[index]["delivery_step"] <= step:
            index += 1
        sample = samples[index-1] if index else None
        age = round((step-sample["physics_step"])*config["physics_dt_s"], 12) if sample else None
        valid = sample is not None and age <= config["max_sample_age_s"]
        t = camera_tactile(row)
        q = t["quality"]
        reason = None if valid else ("stale" if sample else "no_prior_delivery")
        require(q["sample_age"] == age and q["observation_available"] == valid and q["missing"] == (not valid) and
                q["sensor_valid"] == valid and q["missing_reason"] == reason and t["valid_mask"] == [valid, valid],
                "Clock, expiry or validity differs from independent causal merge")
        require(values(t) == (values(sample["tactile_observation"]) if valid else (None, None)),
                "Causal merge used wrong sample or filled a missing value")
        current = sample["physics_step"] if valid else None
        require(q["new_sample"] == (valid and current != previous), "new_sample did not follow this frame stream")
        previous = current
        if not model_only:
            src, due = (sample["physics_step"], sample["delivery_step"]) if sample else (None, None)
            require(t["source_step"] == src and t["delivery_step"] == due, "Wrong sample provenance")
            require(src is None or src <= due <= step, "Future sample in aligned audit")
        v = row["sensor_observation"]["visual_observation"]
        require(v["rgbd_available"] and not v["target_observation_available"] and v["tracking_status"] == "lost" and
                v["predicted_bbox"] is None and v["visual_observation_age"] is None and
                v["tracking_confidence"] is None, "Lost visual target filled or data validity conflated")
        stats["available" if valid else reason] += 1
    return dict(stats)


def must_reject(name, check):
    try:
        check()
    except (ValueError, OSError):
        return name
    raise ValueError("Leakage boundary accepted " + name)


def reject_injections(path, trial, root):
    row = jsonl(path)[0]
    injections = [
        ("simulation_ground_truth root", (), "simulation_ground_truth", {}),
        ("research_labels root", (), "research_labels", {}),
        ("state label", ("sensor_observation",), "state_label", "bilateral_contact"),
        ("slip label", ("sensor_observation", "tactile_observation"), "slip_label", "unknown"),
        ("contact flag", ("sensor_observation", "tactile_observation", "quality"), "left_contact_gt", True),
        ("contact force", ("sensor_observation", "tactile_observation"), "left_contact_force_gt", 0.2),
        ("hidden carton pose", ("robot_state",), "object_pose_gt", [0,1,2]),
        ("full physics state", ("robot_state",), "qpos", [0,1,2]),
        ("event-derived phase", ("robot_state",), "phase", "S3"),
        ("event-triggered slot index", (), "slot", 9),
        ("label masquerading as image path", ("sensor_observation", "visual_observation"), "depth_path",
         "datasets/SIM_E02_A/research_labels/nominal_01.jsonl"),
        ("path traversal", ("sensor_observation", "visual_observation"), "rgb_path",
         "datasets/SIM_E01/rgb/nominal_01/../../simulation_ground_truth/nominal_01.png"),
    ]
    rejected = []
    for name, branch, key, payload in injections:
        altered = deepcopy(row)
        target = altered
        for k in branch:
            target = target[k]
        target[key] = payload
        rejected.append(must_reject(name, lambda: checked_model_row(altered, E01, trial, 0)))
    rejected.append(must_reject("ground truth partition", lambda: next(iter_model_inputs(
        root/DATA/"simulation_ground_truth"/(trial+".jsonl"), E01))))
    rejected.append(must_reject("research label partition", lambda: next(iter_model_inputs(
        root/DATA/"research_labels"/(trial+".jsonl"), E01))))
    rejected.append(must_reject("event-time audit file", lambda: next(iter_model_inputs(
        path.parent/"camera_aligned.jsonl", E01))))
    materialized = next(iter_model_inputs(path, E01, materialize_images=True))["sensor_observation"]["visual_observation"]
    require(materialized["rgb"].shape == (489,653,3) and materialized["depth"].shape == (489,653) and
            materialized["depth_support_mask"].shape == (489,653) and materialized["yolo_predicted_mask"] is None,
            "Approved original RGB-D/support could not be materialized")
    require(not any(k.endswith("_path") for k in materialized), "Loader returned source paths")
    return rejected


def verify(root):
    check_root(root)
    config = load(root/"configs/abstract_tactile_v1.json")
    trial_checks = {}
    model_hashes = {}
    for trial in TRIALS:
        dense = jsonl(E01/SOURCE_DATA/"physics_truth"/trial/"steps.jsonl")
        frames = jsonl(E01/SOURCE_DATA/"annotations"/trial/"multimodal_frames.jsonl")
        regular = [r for r in frames if r["regular_sample"]]
        require(len(frames) == 317 and len(regular) == 308 and
                all(a["timestamp_sim"] < b["timestamp_sim"] for a,b in zip(frames,frames[1:])), "Bad original frame timeline")
        labels = list(jsonl(root/DATA/"research_labels"/(trial+".jsonl")))
        require(len(labels) == len(dense) == 10247, "Dense timeline was not retained")
        require(all(r["slip_label"] == "unknown" and r["slip_validity"] is False and
                    r["physics_step"] == i and r["timestamp_sim"] == dense[i]["timestamp_sim"]
                    for i,r in enumerate(labels)), "Slip validity or label timestamp mismatch")
        condition_checks = {}
        for name, spec in config["conditions"].items():
            branch = root/DATA/"sensor_observation"/name/trial
            attempts = list(jsonl(branch/"tactile_attempts.jsonl"))
            samples = list(jsonl(branch/"tactile_samples.jsonl"))
            aligned = list(jsonl(branch/"camera_aligned.jsonl"))
            model_path = branch/"camera_model_input.jsonl"
            model_rows = list(jsonl(model_path))
            index = list(jsonl(branch/"regular_slot_index.jsonl"))
            require([slot["slot"] for slot in index] == list(range(len(regular))) and
                    [tuple(r[k] for k in KEY) for r in index] == [tuple(r[k] for k in KEY) for r in regular],
                    "Regular model slots include event-dependent rows or lack source linkage")
            check = check_stream(dense, attempts, samples, spec, config)
            check["audit_camera_quality"] = check_camera(frames, samples, aligned, config)
            check["model_camera_quality"] = check_camera(regular, samples, model_rows, config, model_only=True)
            vetted = list(iter_model_inputs(model_path, E01))
            require(len(vetted) == len(regular), "Observation loader skipped regular slots")
            comparable = [(r["robot_state"], r["sensor_observation"]) for r in vetted]
            if name in model_hashes:
                require(model_hashes[name] == comparable, "Repeat model observations differ")
            else:
                model_hashes[name] = comparable
            condition_checks[name] = check
        trial_checks[trial] = dict(dense_rows=len(dense), camera_rows=len(frames), regular_rows=len(regular),
                                  conditions=condition_checks)
    rejected = reject_injections(root/DATA/"sensor_observation/nominal/nominal_01/camera_model_input.jsonl",
                                 TRIALS[0], root)
    save(root/"results/SIM_E02_A/interface_validation.json",
         dict(status="PASS", trials=trial_checks, injected_leakage_cases_rejected=rejected,
              leakage_case_count=len(rejected), repeat_model_rows_equal_excluding_lineage=True,
              real_hardware_test=False, physical_steps_executed=0))
    print(f"Independent causal/observation checks passed for all branches in {len(TRIALS)} trials.")
    print(f"Strict model loader rejected {len(rejected)} injected leakage cases.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    verify(p.parse_args().root.resolve(strict=True))
