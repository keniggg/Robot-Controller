"""Independent read-only re-verification of archived VT observation causality."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def native_json(path):
    with path.open(encoding="utf-8") as source:
        return json.load(source)


def native_rows(path):
    with path.open(encoding="utf-8") as source:
        return [json.loads(line) for line in source]


def digest(path):
    hash_state = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            hash_state.update(chunk)
    return hash_state.hexdigest()


def require(predicate, reason):
    if not predicate:
        raise RuntimeError(reason)


def is_same_time(left, right):
    return abs(left - right) < 1e-10


def verify(root, output):
    sealed = {}
    with (root / "SHA256SUMS").open(encoding="utf-8") as source:
        for line in source:
            checksum, name = line.rstrip("\n").split("  ", 1)
            sealed[name] = checksum
    references = {}

    def inspect(path):
        relative = path.relative_to(root).as_posix()
        sha = digest(path)
        require(sealed.get(relative) == sha, f"Sealed hash mismatch for {relative}")
        references[relative] = sha
        return path

    for report in (
        "SIM-E03-B-VT-01_视触觉同步数据验收报告.md",
        "SIM-E03-B-VT-01_正式M0-M6数据准入评估.md",
        "P3_原入口及补充试次准入核验.md",
    ):
        inspect(root / "reports" / report)
    config = native_json(inspect(root / "configs/diagnostic_protocol.json"))
    guard_files = [inspect(receipt) for receipt in sorted((root / "audit").glob("p3_native*.json"))]
    guards = {p.stem: native_json(p) for p in guard_files}
    r27 = guards["p3_native_plan_r27_reference"]
    dimensions = guards["p3_native_plan_carton_dimensions"]
    ownership = guards["p3_native_plan_ownership"]
    compile_guard = guards["p3_native_compile_guard"]
    require(r27["returncode"] == 0 and r27["plan"]["operation"] == "plan" and not any(
        (r27["output_created"], r27["pointer_created"], r27["plan"]["hardware_connected"])
    ), "Archived r27 plan receipt was inconsistent")
    require(dimensions["matched"] and dimensions["returncode"] != 0
            and ownership["matched"] and ownership["returncode"] != 0,
            "Archived carton admission rejection was inconsistent")
    require(config["visual_time_age_candidate_s"] == .20 and config["tactile_age_s"] == .040
            and config["positive_visual_depth_score_candidate"] == .50
            and config["offline_prediction_completion_not_observed"] is True,
            "Diagnostic protocol no longer matches user-selected values")
    pair_index = native_json(inspect(root / "results/pair_summary.json"))
    summary = native_json(inspect(root / "results/aggregate_coverage.json"))
    nominal_groups = set()
    contact_counts = {"exposures": 0, "scheduled": 0, "predictions": 0}
    contact_misses = []
    records = 0
    t_first_touch = {}
    anchors = {}
    for info in pair_index:
        folder = root / info["observation_path"]
        camera = native_rows(inspect(folder / "visual_events.jsonl"))
        tactile = native_rows(inspect(folder / "abstract_deliveries.jsonl"))
        decisions = native_rows(inspect(folder / "paired_decisions.jsonl"))
        streams = (
            [row for row in camera if row["delivery_step"] is not None],
            [row for row in camera if row["delivery_step"] is not None and row["prediction_valid"]],
            tactile,
        )
        for stream in streams:
            require(all(r["source_step"] <= r["delivery_step"] for r in stream), "Negative delivery delay")
            require(all(a["delivery_step"] < b["delivery_step"] for a, b in zip(stream, stream[1:])),
                    "Delivery steps out of order")
        positions = [0, 0, 0]
        for row in decisions:
            step, stamp = row["decision_step"], row["decision_time_s"]
            v, touch = row["vision"], row["tactile"]
            require(step % 5 == 0 and is_same_time(stamp, step * .002),
                    "Decision does not match the simulation grid")
            recorded = [
                (v["source_step"], v["delivery_step"], v["age_s"]),
                (v["history_source_step"], v["history_delivery_step"], v["history_age_s"]),
                (touch["source_step"], touch["delivery_step"], touch["age_s"]),
            ]
            for i, stream in enumerate(streams):
                pos = positions[i]
                while pos < len(stream) and stream[pos]["delivery_step"] <= step:
                    pos += 1
                positions[i] = pos
                if pos:
                    latest = stream[pos - 1]
                    source, release = latest["source_step"], latest["delivery_step"]
                    expected = source, release, (step - source) * .002
                    require(recorded[i][:2] == expected[:2] and is_same_time(recorded[i][2], expected[2]),
                            f"Causal latest-sample mismatch: {info['name']} step {step}")
                else:
                    require(recorded[i] == (None, None, None), "Observed sample before delivery")
            records += 1
        if info["cohort"] != "E02B_CARTON_REAL_001_PROXY" or info["condition"] != "nominal":
            continue
        nominal_groups.add(info["source_group"])
        gt_folder = root / info["offline_supervision_path"]
        gt = {r["step"]: r for r in native_rows(inspect(gt_folder / "physics_labels.jsonl"))}
        geo = {r["frame_id"]: r for r in native_rows(inspect(gt_folder / "geometry_frames.jsonl"))}
        selected = []
        for frame in camera:
            contact_label = gt[frame["source_step"]]["contact_label"]
            if contact_label == "no_contact":
                continue
            geometry = geo[frame["frame_id"]]
            contact_counts["exposures"] += 1
            contact_counts["scheduled"] += frame["detection_scheduled"]
            contact_counts["predictions"] += frame["prediction_valid"]
            selected.append(frame)
            if frame["detection_scheduled"]:
                require(frame["detection_status"] == "no_detection" and not frame["prediction_valid"],
                        "Archived contact detector outcome changed")
                contact_misses.append({
                    "source_id": info["source_id"],
                    "source_group": info["source_group"],
                    "frame_id": frame["frame_id"],
                    "source_step": frame["source_step"],
                    "source_time_s": frame["source_time_s"],
                    "contact_label_offline": contact_label,
                    "original_detection_status": frame["detection_status"],
                    "visible_px_offline": geometry["visible_px"],
                    "geometry_status_offline": geometry["geometry_status"],
                    "source_rgb_relpath": frame["rgb"],
                    "source_ledger_sha256": references[(folder / "visual_events.jsonl").relative_to(root).as_posix()],
                })
        if info["source_id"] == "E02B__view_contact_01":
            physical = min(row["step"] for row in gt.values() if row["contact_label"] != "no_contact")
            bilateral = min(row["step"] for row in gt.values() if row["contact_label"] == "bilateral_contact")
            t_first_touch = next(row for row in tactile
                                 if row["valid_left"] and row["valid_right"]
                                 and max(row["left"], row["right"]) > 0)
            decision_step = t_first_touch["delivery_step"]
            decision = next(row for row in decisions if row["decision_step"] == decision_step)
            v = decision["vision"]
            t_first_touch = {
                "delivery_step": decision_step,
                "delivery_time_s": round(t_first_touch["delivery_time_s"], 6),
                "source_step": t_first_touch["source_step"],
                "left": t_first_touch["left"],
                "right": t_first_touch["right"],
                "rgbd_source_step": v["source_step"],
                "rgbd_source_time_s": round(v["source_time_s"], 6),
                "rgbd_age_s": v["age_s"],
                "last_positive_source_step": v["history_source_step"],
                "last_positive_source_time_s": round(v["history_source_step"] * .002, 6),
                "last_positive_age_s": v["history_age_s"],
                "current_prediction_diagnostic": v["current_candidate_valid"],
                "actual_online_visual_delivery_observed": False,
            }
            for label, step in (("first_right_contact", physical), ("subsequent_scheduled_miss", 5000),
                                ("first_bilateral_contact", bilateral)):
                row = next(x for x in selected if x["source_step"] == step)
                anchors[label] = {
                    "frame_id": row["frame_id"],
                    "source_step": step,
                    "time_s": round(row["source_time_s"], 6),
                    "detection_status": row["detection_status"],
                    "visible_px_offline": geo[row["frame_id"]]["visible_px"],
                    "contact_label_offline": gt[step]["contact_label"],
                }

    require(records == 28146 and len(pair_index) == 41, "Archived decision totals changed")
    require(len(nominal_groups) == 11 and contact_counts == {"exposures": 295, "scheduled": 82, "predictions": 0},
            "Archived contact evidence totals changed")
    require(len(contact_misses) == 82 and all(row["visible_px_offline"] > 0 for row in contact_misses),
            "Archived misses did not reproduce")
    require(is_same_time(t_first_touch["rgbd_age_s"], .008)
            and is_same_time(t_first_touch["last_positive_age_s"], 3.930)
            and t_first_touch["current_prediction_diagnostic"] is False,
            "First nonzero synthetic tactile context differs")
    require(summary["nominal_group_count"] == len(nominal_groups), "Aggregate group counts differ")

    receipt = {
        "baseline_release": str(root),
        "scope": "archived causal replay only; archival guard validation, no new plan",
        "baseline_sha256_manifest": digest(root / "SHA256SUMS"),
        "stream_count": len(pair_index),
        "decision_count_checked": records,
        "nominal_carton_source_group_count": len(nominal_groups),
        "nominal_contact_camera": contact_counts,
        "view_contact_01_anchors": anchors,
        "view_contact_01_first_valid_nonzero_abstract_tactile_delivery": t_first_touch,
        "diagnostic_values": {"vision_max_age_s": config["visual_time_age_candidate_s"],
                              "tactile_max_age_s": config["tactile_age_s"],
                              "minimum_prediction_depth_fraction": config["positive_visual_depth_score_candidate"]},
        "archived_guard_receipts": {"r27_plan_accepted": True, "carton_size_refused": dimensions["expected_error"],
                                    "carton_ownership_refused": ownership["expected_error"],
                                    "carton_checkpoint_and_converter": compile_guard["guard_rejections"]},
        "checksummed_source_files": references,
        "new_inference_count": 0,
        "new_mj_step_count": 0,
        "online_vision_delivery_verified": False,
        "formal_m0_m6": "HOLD",
    }
    output.joinpath("audit").mkdir(exist_ok=True, parents=True)
    with (output / "audit/archived_baseline_reverification.json").open("x", encoding="utf-8") as file:
        json.dump(receipt, file, ensure_ascii=False, indent=2)
        file.write("\n")
    with (output / "audit/archived_contact_misses_82.csv").open("x", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(contact_misses[0]))
        writer.writeheader()
        writer.writerows(contact_misses)
    print(f"PASS: {records} decisions across {len(pair_index)} streams; {len(references)} sealed files hashed")
    print(f"PASS: {len(nominal_groups)} nominal groups; {contact_counts}")
    print(f"First nonzero tactile: {t_first_touch}")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("baseline", type=Path)
    cli.add_argument("output", type=Path)
    opts = cli.parse_args()
    verify(opts.baseline, opts.output)
