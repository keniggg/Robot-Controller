"""Verify the ten fixed original exposures and their sealed COOBS evidence."""
import argparse
import csv
from collections import Counter
from datetime import datetime, timezone
import hashlib
from importlib.metadata import version
import json
from pathlib import Path

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
COOBS = VERSIONS / "SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301"
BASE = VERSIONS / "SIM-E03-B-VT-01_20261119T024013Z_06829a"
E02 = VERSIONS / "SIM-E02-B_20261118T082354Z_1ba6ab"
E01 = VERSIONS / "SIM-E01-01_20261118T043732Z_87707d"
E02_DATA = Path("datasets/SIM_E02_B")
CASES = {
    "view_contact_01": {
        95: ("historical_positive_control", "detected"),
        157: ("right_contact_onset", "not_scheduled"),
        158: ("right_contact_next_exposure", "not_scheduled"),
        159: ("historical_right_contact_miss_control", "no_detection"),
        168: ("historical_pre_bilateral_miss_control", "no_detection"),
        169: ("bilateral_contact_onset", "not_scheduled"),
        170: ("bilateral_contact_next_exposure", "not_scheduled"),
    },
    "right_02": {
        73: ("cross_source_right_contact_onset", "not_scheduled"),
        74: ("cross_source_historical_contact_miss", "no_detection"),
        75: ("cross_source_right_contact_next_exposure", "not_scheduled"),
    },
}


def check(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for data in iter(lambda: handle.read(1 << 20), b""):
            h.update(data)
    return h.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_jsonl(path):
    with path.open(encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


class SealedFiles:
    def __init__(self):
        self.manifests = {}
        self.verified = {}

    def manifest(self, root):
        if root not in self.manifests:
            source = root / "SHA256SUMS"
            self.manifests[root] = dict(line.split("  ", 1)[::-1] for line in source.read_text().splitlines())
        return self.manifests[root]

    def verify(self, root, path):
        root, path = root.resolve(), (root / path).resolve(strict=True)
        check(root in path.parents, f"File must be inside its release: {path}")
        key = str(path)
        if key not in self.verified:
            actual = sha(path)
            check(self.manifest(root)[path.relative_to(root).as_posix()] == actual,
                  f"Content differs from sealed hash: {path}")
            self.verified[key] = actual
        return path


def main(out):
    files = SealedFiles()
    verify = files.verify
    for item in files.manifest(COOBS):
        verify(COOBS, item)
    count_coobs = len(files.manifest(COOBS))
    with (COOBS / "evidence_ledger.csv").open(newline="") as handle:
        evidence = list(csv.DictReader(handle))
    for evidence_row in evidence:
        reference = verify(COOBS, evidence_row["artifact"])
        check(evidence_row["sha256"] == files.verified[str(reference)], "COOBS evidence ledger hash mismatch")
    prior = read_json(COOBS / "results/coobservation_status.json")
    checks = {"status": "BLOCKED_AT_GATE_1", "gate_2": "NOT_ENTERED", "dynamic_trial": "NOT_RUN",
              "new_dynamic_trials": 0, "new_mj_steps": 0, "new_separately_counted_offline_detector_calls": 14,
              "archived_scheduled_contact_misses_preserved": 82, "formal_m0_m6": "HOLD"}
    check(all(prior.get(key) == value for key, value in checks.items()), "Unexpected prior COOBS status")
    archived_contact_audit = read_json(COOBS / "audit/archived_baseline_reverification.json")
    check(archived_contact_audit["nominal_contact_camera"] == {"exposures": 295, "scheduled": 82, "predictions": 0},
          "The 295/82/0 historical baseline differs")
    detector = read_json(COOBS / "audit/frozen_detector_runtime.json")
    expected_parameters = {"conf": .50, "iou": .45, "imgsz": 640, "device": "cpu",
                           "target_class": "carton", "expected_task": "segment", "require_instance_mask": True}
    check(detector["parameters"] == expected_parameters and detector["class_map"] == {"0": "carton"},
          "Frozen wrapper configuration changed")
    for path_key, hash_key in (("weight_path", "weight_sha256"), ("wrapper_path", "wrapper_sha256")):
        check(sha(detector[path_key]) == detector[hash_key], f"Changed detector artifact: {path_key}")
    environment = {k: version(k) for k in ("torch", "ultralytics", "opencv-python", "numpy", "torchvision")}
    check(environment["torch"] == detector["torch_version"]
          and environment["ultralytics"] == detector["ultralytics_version"]
          and environment["opencv-python"].startswith(detector["opencv_version"] + "."),
          "Installed frozen detector dependency differs")
    pipeline = verify(E01, "scripts/run_perception.py")
    diagnostic = verify(BASE, "configs/diagnostic_protocol.json")
    diagnostic_data = read_json(diagnostic)
    check(diagnostic_data["positive_visual_depth_score_candidate"] == .5, "Depth diagnostic gate changed")
    registry_path = verify(BASE, "datasets/source_group_registry.csv")
    with registry_path.open(newline="") as handle:
        nominal = {r["source_id"]: r for r in csv.DictReader(handle) if r["condition"] == "nominal"}
    check(len(nominal) == 11 and len({entry["source_group"] for entry in nominal.values()}) == 11,
          "Nominal physical source inventory differs")
    misses_path = COOBS / "audit/archived_contact_misses_82.csv"
    with misses_path.open(newline="") as handle:
        misses = list(csv.DictReader(handle))
    keys = {(r["source_id"], int(r["frame_id"])) for r in misses}
    count_by_trial = Counter()
    check(len(misses) == len(keys) == 82, "Expected 82 unique archive misses")
    source_predictions = {}
    for r in misses:
        identity, fid = r["source_id"], int(r["frame_id"])
        entry = nominal[identity]
        check(entry["source_group"] == r["source_group"], "Unexpected miss source group")
        original_rgb = r["source_rgb_relpath"].split("datasets/raw/E02B/", 1)[1]
        check(files.manifest(E02).get(original_rgb) == files.manifest(BASE).get(r["source_rgb_relpath"])
              and original_rgb in files.manifest(E02), "RGB source/hash mismatch in preserved miss")
        if identity not in source_predictions:
            observation_path = verify(BASE, Path(entry["observation_path"]) / "visual_events.jsonl")
            check(r["source_ledger_sha256"] == sha(observation_path), "Prior miss ledger changed")
            source_predictions[identity] = {p["frame_id"]: p for p in read_jsonl(observation_path)}
        historical = source_predictions[identity][fid]
        check(r["original_detection_status"] == historical["detection_status"] == "no_detection"
              and historical["detection_scheduled"] and not historical["prediction_valid"]
              and r["contact_label_offline"] in {"left_only_contact", "right_only_contact", "bilateral_contact"},
              "Preserved archive missed detection no longer matches")
        check(historical["source_step"] == int(r["source_step"]) and historical["rgb"] == r["source_rgb_relpath"],
              "Frame or lookup differs in original archived miss")
        count_by_trial[identity] += 1
    frames = []
    seal_paths = []
    for trial, cases in CASES.items():
        identity = "E02B__" + trial
        group = nominal[identity]["source_group"]
        annotation = verify(E02, E02_DATA / "annotations" / trial / "frames.jsonl")
        predictions = verify(E02, E02_DATA / "yolo_predictions" / trial / "predictions.jsonl")
        seal_path = verify(E02, E02_DATA / "yolo_predictions" / trial / "observation_seal.json")
        seal = read_json(seal_path)
        seal_paths.append(str(seal_path))
        check(seal["prediction_before_GT_array_reads"] and seal["predictions_sha256"] == files.verified[str(predictions)]
              and seal["frame_index_sha256"] == files.verified[str(annotation)]
              and seal["detector"]["weight_sha256"] == detector["weight_sha256"]
              and seal["detector"]["wrapper_sha256"] == detector["wrapper_sha256"]
              and seal["detector"]["parameters"] == expected_parameters, "Sealed capture and detection identities differ")
        source_rows = {r["frame_id"]: r for r in read_jsonl(annotation)}
        original_prediction_rows = {r["frame_id"]: r for r in read_jsonl(predictions)}
        for fid, (role, state) in cases.items():
            source = source_rows[fid]
            pred = original_prediction_rows[fid]
            check(source["trial_id"] == trial and source["timestamp_sim"] == pred["timestamp_sim"]
                  and pred["detection_status"] == state, "Selected exposure role not supported by archive")
            in_contact = source["contact_state_gt"] != "none"
            check((fid != 95) == in_contact, "Chosen exposure contact-role mismatch")
            check(abs(source["timestamp_sim"] - 0.002 * source["physics_step"]) < 1e-10, "Archive time/step mismatch")
            check(source["camera_intrinsics"]["width"] == 653 and source["camera_intrinsics"]["height"] == 489,
                  "Unexpected original full raster")
            entry = {
                "trial": trial, "source_id": identity, "source_group_id": group, "frame_id": fid, "role": role,
                "source_step": source["physics_step"], "source_time_s": source["timestamp_sim"],
                "contact_label_offline_for_roles_only": source["contact_state_gt"],
                "archived_detector_status": state, "original_archive_detection_scheduled": pred["prediction_scheduled"],
                "camera_id": source["camera_id"], "camera_intrinsics": source["camera_intrinsics"],
                "assets": {},
            }
            for kind, key in (("rgb", "rgb_path"), ("depth", "depth_path"), ("support", "depth_support_mask")):
                path = verify(E02, source[key])
                digest = files.verified[str(path)]
                check(digest == seal["sources"][source[key]], "RGB-D asset differs from observation seal")
                entry["assets"][kind] = {"path": str(path), "sha256": digest}
            if state == "detected":
                p_mask = verify(E02, pred["predicted_mask"])
                check(pred["predicted_mask_sha256"] == files.verified[str(p_mask)], "Archived inference mask changed")
                entry["control_archive_prediction_mask"] = {"path": str(p_mask), "sha256": files.verified[str(p_mask)]}
            if state == "no_detection":
                check((identity, fid) in keys, "Expected negative control is missing from the 82 rows")
            frames.append(entry)
    status = {
        "status": "PASS",
        "completed_utc": datetime.now(timezone.utc).isoformat(),
        "scope": "independent archive/custody and frame provenance check; no image or target geometry scoring",
        "baseline_release": str(COOBS),
        "coobs_artifacts_verified": count_coobs,
        "historical_baseline": checks,
        "archives": {str(root): sha(root / "SHA256SUMS") for root in (COOBS, BASE, E02, E01)},
        "old_contact_misses_custody": {"count": len(misses), "count_by_nominal_source": dict(count_by_trial),
                                       "historical_classification_changed": False},
        "prior_coobs_14_offline_calls_unique_physical_samples": None,
        "prior_coobs_offline_calls_contact_labeled": 12,
        "prior_coobs_offline_calls_scope": "includes scheduled controls and independent render of old states; no 12 independent episodes",
        "frozen_detector": detector,
        "matched_runtime_metadata": environment,
        "frozen_pipeline": {"path": str(pipeline), "sha256": files.verified[str(pipeline)]},
        "diagnostic_config": {"path": str(diagnostic), "sha256": files.verified[str(diagnostic)]},
        "original_observation_seals": seal_paths,
        "frame_proposal": frames,
        "source_verified_artifacts": files.verified,
        "new_detector_calls": 0, "new_mj_step_calls": 0, "new_dynamic_trials": 0,
    }
    with out.open("x", encoding="utf-8") as handle:
        json.dump(status, handle, indent=2, ensure_ascii=False, allow_nan=False)
        handle.write("\n")
    print(f"Verified {count_coobs} COOBS artifacts, {len(misses)} preserved misses and {len(frames)} proposed exposures.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    main(args.output)
