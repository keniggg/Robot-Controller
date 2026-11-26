"""Measure gripper stopping on the frozen r27 physical trace.

Analysis is one-way. It neither changes the observed trace nor opens an
execution interface.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

BASENAME = "configs/protocol.json"
TRIALS = ("G0", "G1", "G2", "G3", "G4")
DT_S = .002
UNITS = dict(time="s", aperture="m", finger_position="m", finger_speed="m/s", arm_position="rad")


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as handle:
        json.dump(value, handle, indent=2, ensure_ascii=False, allow_nan=False)
        handle.write("\n")


def ref(root, file):
    if not file.is_file():
        return None
    return {"path": str(file.relative_to(root)), "sha256": sha(file)}


def times(time_s):
    return round(float(time_s) / DT_S)


def trial_files(root, trial):
    physics = root / "runs" / trial / "physics"
    return {
        "trajectory": physics / "round_00/trajectory.jsonl",
        "original_result": physics / "round_00/results.json",
        "isolation": physics / "isolation_result.json",
        "model": physics / "scene/model.xml",
        "scene": physics / "scene/manifest.json",
        "receipts": physics / "research/grip_receipts.jsonl",
        "research_runtime": physics / "research/grip_summary.json",
        "online_observer": physics / "research/observer_summary.json",
        "online_decisions": physics / "research/online_decisions.jsonl",
        "protocol": root / BASENAME,
    }


def contact(record):
    return frozenset(
        body for pair in record.get("contact_pairs", [])
        for body in ("Link7", "Link8")
        if set((pair["body1"], pair["body2"])) == {"diagnostic_target", body}
        and pair["normal_force_n"] > 1e-6 and pair["distance_m"] <= 0
    )


def strict_fields(rows, model_digest):
    for index, row in enumerate(rows, 1):
        if (row["real_mj_step_calls"] != index or row["round_step"] != index
                or not math.isclose(row["simulation_time_sec"], index * DT_S, abs_tol=1e-9, rel_tol=0)
                or row["model_sha256"] != model_digest or row["hardware_connected"]):
            raise ValueError("Original physical trajectory step, timestamp, model or boundary mismatch")
    measurements = [r["measurement"] for r in rows]
    arrays = [np.asarray([m[k] for m in measurements], dtype=float) for k in ("joint_qpos", "joint_qvel", "ctrl")]
    aperture = np.asarray([m["aperture_m"] for m in measurements], dtype=float)
    if not all(v.shape == (len(rows), 8) and np.isfinite(v).all() for v in arrays) or not np.isfinite(aperture).all():
        raise ValueError("Aperture, public joint states or references invalid")
    return (*arrays, aperture)


def window_metrics(start, stop, aperture, q, v, u):
    at = slice(start, stop + 1)
    base = aperture[start]
    return {
        "start_step": int(start + 1), "end_step": int(stop + 1),
        "start_time_s": (start + 1) * DT_S, "end_time_s": (stop + 1) * DT_S,
        "start_aperture_m": float(base), "end_aperture_m": float(aperture[stop]),
        "minimum_aperture_m": float(aperture[at].min()), "maximum_aperture_m": float(aperture[at].max()),
        "max_abs_opening_drift_m": float(np.max(np.abs(aperture[at] - base))),
        "aperture_span_m": float(np.ptp(aperture[at])),
        "max_abs_side_speeds_m_s": np.max(np.abs(v[at, -2:]), axis=0).tolist(),
        "max_abs_side_tracking_errors_m": np.max(np.abs(u[at, -2:] - q[at, -2:]), axis=0).tolist(),
        "max_abs_arm_drift_rad": np.max(np.abs(q[at, :6] - q[start, :6]), axis=0).tolist(),
    }


def first(events, kinds):
    return next((row for row in events if row["event"] in kinds), None)


def datum_step(event):
    return int(event["step"])


def write_step(event):
    return int(event.get("next_integration_step", event.get("effective_step", datum_step(event))))


def clock(event):
    return float(event["time_s"])


def verified_source_data(root, trial):
    files = trial_files(root, trial)
    raw = read_rows(files["trajectory"])
    if not raw:
        return files, raw, None, None, None
    result = load(files["original_result"])
    model_digest = sha(files["model"])
    if result["raw_trajectory"]["sha256"] != sha(files["trajectory"]):
        raise ValueError("Trajectory is not bound to original round receipt")
    if result["model"]["sha256"] != model_digest or result["run_id"] != raw[0]["run_id"]:
        raise ValueError("Source model and original run identity differ")
    if any(row["run_id"] != result["run_id"] for row in raw):
        raise ValueError("Mixed runs in a trajectory")
    return files, raw, result, model_digest, strict_fields(raw, model_digest)


def observe_stop(frames, policy, request, committed, raw, q, v, u, aperture):
    request_step = datum_step(request)
    apply_step = write_step(committed)
    if (request_step < 1 or request_step >= apply_step or apply_step > len(raw)
            or not math.isclose(clock(request), request_step * DT_S, abs_tol=1e-8, rel_tol=0)):
        raise ValueError("STOP request and effective write do not bind causal physical steps")
    request_index = request_step - 1
    first_eligible = apply_step - 1
    deadline_index = min(len(raw) - 1, request_index + times(policy["stop_deadline_s"]))
    dwell_intervals = times(policy["dwell_s"])
    hold_intervals = times(policy["hold_s"])
    side_speed = np.abs(v[:, -2:])
    gap_speed = np.abs(v[:, -1] - v[:, -2])
    slow = np.logical_and((side_speed <= policy["side_speed_m_s"]).all(axis=1), gap_speed <= policy["gap_speed_m_s"])
    count = 0
    enter = confirmed = None
    for idx in range(first_eligible, deadline_index + 1):
        count = count + 1 if slow[idx] else 0
        if count >= dwell_intervals + 1:
            enter = idx - dwell_intervals
            confirmed = idx
            break
    hold_end = None if confirmed is None else confirmed + hold_intervals
    hold = None
    if hold_end is not None and hold_end < len(raw):
        hold = window_metrics(confirmed, hold_end, aperture, q, v, u)
    observed = window_metrics(request_index, deadline_index, aperture, q, v, u)
    req_force_presence = contact(frames[request_index])
    later_contacts = [contact(frames[i]) for i in range(request_index, len(frames))]
    lost = [request_step + i for i, val in enumerate(later_contacts) if not req_force_presence.issubset(val)]
    minimum = observed["minimum_aperture_m"]
    return {
        "request_step": request_step, "request_time_s": clock(request),
        "first_write_applied_to_step": apply_step,
        "first_affected_post_step_time_s": apply_step * DT_S,
        "request_aperture_m": float(aperture[request_index]),
        "first_below_stop_limits_step": None if enter is None else enter + 1,
        "first_below_stop_limits_s": None if enter is None else (enter + 1) * DT_S,
        "stop_confirmed_step": None if confirmed is None else confirmed + 1,
        "stop_confirmed_s": None if confirmed is None else (confirmed + 1) * DT_S,
        "request_to_stop_candidate_s": None if enter is None else (enter - request_index) * DT_S,
        "request_to_confirmed_stop_s": None if confirmed is None else (confirmed - request_index) * DT_S,
        "dwell_samples": dwell_intervals + 1,
        "stop_predicate_met_by_deadline": confirmed is not None,
        "full_stop_observation_window": deadline_index == request_index + times(policy["stop_deadline_s"]),
        "stop_observation": observed,
        "maximum_extra_closing_m": float(max(0., aperture[request_index] - minimum)),
        "through_terminal_extra_closing_m": float(max(0., aperture[request_index] - aperture[request_index:].min())),
        "hold_window": hold,
        "held_reference_m": u[apply_step - 1, -2:].tolist(),
        "held_reference_exactly_constant_through_terminal": bool(
            np.equal(u[apply_step - 1:, -2:], u[apply_step - 1, -2:]).all()
        ),
        "contact_sides_present_at_request_offline_only": sorted(req_force_presence),
        "contact_loss_after_request_first_step_offline_only": lost[0] if lost else None,
        "contact_sides_at_confirmation_offline_only": None if confirmed is None else sorted(later_contacts[confirmed-request_index]),
        "stop_speed_source": "same post-step public slide qvel; v_right-v_left equals signed gap rate in this A scene",
    }


def evaluate(root, trial):
    files, raw, result, model_digest, arrays = verified_source_data(root, trial)
    if not raw:
        return {"trial_id": trial, "verdict": "NOT_RUN", "physical_steps": 0,
                "source_files": {name: ref(root, path) for name, path in files.items()}}
    events = read_rows(files["receipts"])
    policy = load(files["protocol"])["evaluation"]
    for k in ("gap_speed_m_s", "side_speed_m_s", "dwell_s", "stop_deadline_s", "hold_s"):
        if not math.isfinite(policy[k]) or policy[k] <= 0:
            raise ValueError("Missing frozen evaluation policy: " + k)
    q, v, u, aperture = arrays
    measurements = [r["measurement"] for r in raw]
    seen = [i for i,m in enumerate(measurements,1) if contact(m)]
    bilateral = [i for i,m in enumerate(measurements,1) if len(contact(m)) == 2]
    steps = len(raw)
    q_gap = q[:, -1] - q[:, -2]
    u_gap = u[:, -1] - u[:, -2]
    request = first(events, {"stop_send", "stop_sent", "stop_request_sent"})
    accepted = first((event for event in events if event.get("accepted") is True), {"stop_adjudicated"})
    replaced = first(events, {"hold_reference_selected"})
    committed = first(events, {"hold_reference_written"})
    feedback = first(events, {"hold_feedback_confirmed"})
    guard = (bool(result["numeric_and_limits_completed"]) and result["termination"] == "completed"
             and result.get("qpos_written_after_reset") is False)
    isolation = load(files["isolation"]) if files["isolation"].is_file() else {}
    physical = {
        "guarded_numeric_limits_completed": guard, "original_termination": result["termination"],
        "original_error": result.get("error"),
        "original_stage_component_passed": (result.get("trajectory_component") or {}).get("passed"),
        "original_qpos_write_after_reset": result.get("qpos_written_after_reset"),
        "native_isolation_passed": bool(isolation.get("passed")) and not isolation.get("boundary_attempts"),
        "arm_target_unchanged": bool(np.equal(u[:, :6], u[0, :6]).all()),
        "arm_joint_range_during_run_rad": np.ptp(q[:, :6], axis=0).tolist(),
        "physical_opening_limits_respected": float(aperture.max()) <= .05 + 1e-9 and float(aperture.min()) >= 0,
        "command_gap_limits_respected": float(u_gap.max()) <= .05 + 1e-9 and float(u_gap.min()) >= 0,
        "first_finger_contact_step_offline_only": seen[0] if seen else None,
        "first_bilateral_step_offline_only": bilateral[0] if bilateral else None,
        "raw_finger_contact_steps_offline_only": len(seen),
        "cad_minus_joint_gap_range_m": [float((aperture-q_gap).min()), float((aperture-q_gap).max())],
        "display_rgbd_frame_count": len(read_rows(files["trajectory"].parents[1] / "rgbd/frames.jsonl")),
    }
    evidence = {"request": request, "accepted": accepted, "first_reference_change": replaced, "first_write": committed,
                "first_feedback_confirmation": feedback}
    origin_receipt = first(events, {"request_origin"})
    online_confirmation = first(events, {"physical_stop_confirmed"})
    online_hold_end = first(events, {"hold_window_ended"})
    runtime_summary = load(files["research_runtime"]) if files["research_runtime"].is_file() else {}
    lifecycle_ok = all(event is not None for event in evidence.values())
    retains = [row for row in events if row["event"] == "gripper_hold_retained"]
    fault = [row for row in events if any(token in row["event"] for token in ("fault", "stale", "latch", "recover"))]
    metrics = None
    if trial == "G0":
        verdict = "PASS" if (
            steps == 4000 and guard and physical["native_isolation_passed"]
            and physical["original_stage_component_passed"] is True and request is None
        ) else "FAIL"
    elif lifecycle_ok:
        order = (datum_step(request) <= datum_step(accepted) <= datum_step(replaced)
                 <= write_step(committed) <= datum_step(feedback))
        wall_order = [e["wall_ns"] for e in evidence.values()]
        lifecycle_ok = order and sorted(wall_order) == wall_order
        metrics = observe_stop(measurements, policy, request, committed, raw, q, v, u, aperture)
        metrics["request_to_effective_write_clock_s"] = clock(committed) - clock(request)
        metrics["request_to_effective_write_wall_s"] = (committed["wall_ns"] - request["wall_ns"]) / 1e9
        origin = (origin_receipt.get("clocks") or {}).get("decision_time_s") if origin_receipt else None
        metrics["advice_to_effective_write_s"] = None if origin is None else clock(committed) - float(origin)
        metrics["event_order_consistent"] = lifecycle_ok
        applied = write_step(committed)
        metrics["write_receipt_matches_original_trajectory"] = bool(
            np.array_equal(u[applied - 1], committed["reference"])
        )
        metrics["feedback_confirms_applied_write_step"] = (
            int(feedback["effective_write_step"]) == datum_step(committed) and datum_step(feedback) == applied
        )
        metrics["online_offline_physical_stop_agreement"] = (
            metrics["stop_confirmed_step"] == (
                datum_step(online_confirmation) if online_confirmation else None
            ) and (metrics["hold_window"] or {}).get("end_step") == (
                datum_step(online_hold_end) if online_hold_end else None
            )
        )
        metrics["original_hold_phase_covers_all_written_steps"] = all(
            row["phase"] == "research_gripper_hold" for row in raw[applied - 1:]
        )
        if trial == "G1" and seen and request is not None and seen[0] <= datum_step(request):
            lifecycle_ok = False
        verdict = "PASS" if (
            guard and physical["native_isolation_passed"] and lifecycle_ok
            and physical["arm_target_unchanged"] and physical["physical_opening_limits_respected"]
            and physical["command_gap_limits_respected"] and metrics["hold_window"] is not None
            and metrics["full_stop_observation_window"] and metrics["held_reference_exactly_constant_through_terminal"]
            and metrics["write_receipt_matches_original_trajectory"] and metrics["feedback_confirms_applied_write_step"]
            and metrics["online_offline_physical_stop_agreement"]
            and metrics["original_hold_phase_covers_all_written_steps"]
        ) else "FAIL"
    else:
        verdict = "FAIL"
    return {
        "trial_id": trial, "verdict": verdict, "run_id": result["run_id"], "model_sha256": model_digest,
        "physical_steps": steps, "time_range_s": [raw[0]["simulation_time_sec"], raw[-1]["simulation_time_sec"]],
        "qualification_scope": "r27 component object; simulation-derived; abstract tactile",
        "frozen_policy": policy, "trial_settings": load(files["protocol"])["trials"].get(trial),
        "original_guard_and_bounds": physical,
        "receipts": evidence, "receipt_lifecycle_found_and_causal": lifecycle_ok if trial != "G0" else None,
        "request_origin": origin_receipt,
        "online_physical_stop_confirmation": online_confirmation, "online_hold_end": online_hold_end,
        "runtime_summary": runtime_summary,
        "fault_latch_recovery_events": fault,
        "retention_receipts": retains,
        "metrics": metrics, "units": UNITS,
        "source_files": {name: ref(root, path) for name, path in files.items()},
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--trial", required=True, choices=TRIALS)
    p.add_argument("--output", type=Path)
    cli = p.parse_args()
    root = cli.root.resolve(strict=True)
    report = evaluate(root, cli.trial)
    write_json(cli.output or root / "evaluation" / f"{cli.trial}.json", report)
    print(f"{cli.trial}: {report['verdict']} | {report['physical_steps']} original steps")
    sys.exit(0 if report["verdict"] == "PASS" else 3)
