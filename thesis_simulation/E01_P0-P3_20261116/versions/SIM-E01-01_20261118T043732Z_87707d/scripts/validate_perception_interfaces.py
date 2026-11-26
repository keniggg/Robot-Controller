#!/usr/bin/env python3
"""Read back SIM-E01-01 observation/truth interface and write acceptance evidence."""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np

from run_perception import bound, file_sha256, read_jsonl, write_json
import json


STATUS = {"detected", "no_detection", "inference_error", "not_scheduled"}
TRACK = {"observed", "coasting", "lost"}
PHYS = {"none", "left_only", "right_only", "bilateral"}
GT_ONLY = {"object_pose_gt", "object_velocity_gt", "gt_projected_mask", "gt_visible_mask",
           "left_contact_force_gt", "right_contact_force_gt", "contact_state_gt"}


def finite_num(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value)


def validate_trial(root, summary):
    trial = summary["trial_id"]
    seal_path = bound(root, summary["observation_seal"])
    seal = json.loads(seal_path.read_text(encoding="utf-8"))
    pred_path = bound(root, seal["predictions"])
    track_path = bound(root, seal["tracking"])
    metrics = bound(root, summary["metrics_path"])
    unified = bound(root, summary["combined_path"])
    outputs = [(pred_path, seal["predictions_sha256"]), (track_path, seal["tracking_sha256"]),
               (metrics, summary["metrics_sha256"]), (unified, summary["combined_sha256"])]
    for file, digest in outputs:
        assert file_sha256(file) == digest, file
    source = bound(root, seal["source_index"])
    assert file_sha256(source) == seal["source_index_sha256"]
    files = seal["source_files"]
    assert all(file_sha256(bound(root, p)) == digest for p, digest in files.items())
    p_rows, t_rows, m_rows, u_rows, s_rows = map(read_jsonl, [p for p, _ in outputs] + [source])
    assert len(p_rows) == len(t_rows) == len(m_rows) == len(u_rows) == len(s_rows) == summary["total_frames"]
    last_number = -1
    last_time = -1.0
    contact = Counter()
    by_phase = Counter()
    no_stale_mask = 0
    rendered_visibility = 0
    offline_comparisons = 0
    for p, t, m, u, s in zip(p_rows, t_rows, m_rows, u_rows, s_rows):
        frame = u["frame_id"]
        now = u["timestamp_sim"]
        assert all(row["frame_id"] == frame and row["timestamp_sim"] == now for row in (p,t,m,s))
        assert frame > last_number and now >= last_time and finite_num(now)
        last_number, last_time = frame, now
        assert u["trial_id"] == trial and u["timestamp_wall"] == s["timestamp_wall"]
        assert u["physics_step"] == s.get("step")
        visual = u["visual_observation"]
        truth = u["simulation_visual_truth"]
        contact_truth = u["simulation_contact_truth"]
        assert not GT_ONLY.intersection(visual), "simulation truth leaked under visual_observation"
        assert u["tactile_observation_placeholder"] == {"available": False, "source": "not_generated"}
        by_phase[u["simulation_phase"]] += 1
        status = visual["yolo_detection_status"]
        assert status in STATUS and status == p["detection_status"] == m["detection_status"]
        assert visual["tracking_status"] in TRACK and visual["tracking_status"] == t["tracking_status"]
        assert bool(p["prediction_scheduled"]) == (status != "not_scheduled")
        if status == "detected":
            local_mask = bound(root, p["predicted_mask"])
            assert visual["yolo_predicted_mask"] == p["predicted_mask"]
            assert file_sha256(local_mask) == p["predicted_mask_sha256"]
            mask = np.load(local_mask, allow_pickle=False)
            assert mask.dtype == np.bool_ and mask.ndim == 2 and mask.any()
            assert int(mask.sum()) == p["mask_area"]
            assert visual["tracking_status"] == "observed" and visual["observation_age"] == 0.0
        else:
            assert p["predicted_mask"] is None and visual["yolo_predicted_mask"] is None
            assert t["current_center_uv_px"] is None and not t["measurement_is_fresh"]
            assert u["visual_observation"]["tracking_confidence"] is None
            no_stale_mask += 1
        maskp = np.load(bound(root, truth["gt_projected_mask"]), allow_pickle=False)
        maskv = np.load(bound(root, truth["gt_visible_mask"]), allow_pickle=False)
        assert maskp.dtype == np.bool_ and maskv.dtype == np.bool_
        assert maskp.shape == maskv.shape and maskp.ndim == 2
        assert not np.any(maskv & ~maskp)
        rendered_visibility += 1
        if status in ("detected", "no_detection"):
            assert m["evaluation_state"] == "available_simulation_only"
            offline_comparisons += 1
        else:
            assert m["simulation_mask_IoU"] is None
        assert contact_truth["slip_state_gt"] == "unknown" and contact_truth["slip_label_validity"] is False
        assert contact_truth["contact_state_gt"] in PHYS
        expected_contact = {
            "none": (False, False), "left_only": (True, False),
            "right_only": (False, True), "bilateral": (True, True),
        }[contact_truth["contact_state_gt"]]
        assert (contact_truth["left_contact_gt"], contact_truth["right_contact_gt"]) == expected_contact
        assert all(finite_num(contact_truth[k]) and contact_truth[k] >= 0
                   for k in ("left_contact_force_gt","right_contact_force_gt"))
        contact[contact_truth["contact_state_gt"]] += 1
    return dict(trial_id=trial, frames_checked=len(u_rows), source_files_hashed=len(files),
                paired_visibility_masks=rendered_visibility, negative_freshness_checks=no_stale_mask,
                offline_mask_comparisons=offline_comparisons, contact_sample_counts=dict(contact),
                phase_frame_counts=dict(by_phase), status="pass")


def validate(root):
    location = root / "results" / "SIM_E01" / "detector" / "perception_manifest.json"
    manifest = json.loads(location.read_text(encoding="utf-8"))
    summaries = [validate_trial(root, s) for s in manifest["trials"]]
    output = root / "results" / "SIM_E01" / "statistics" / "perception_interface_validation.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    write_json(output, {"scope": "readback acceptance on actual saved trial arrays; research software only",
                        "trials": summaries, "passed": bool(summaries)})
    print(json.dumps(summaries, ensure_ascii=False))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, required=True)
    validate(cli.parse_args().root.resolve(strict=True))
