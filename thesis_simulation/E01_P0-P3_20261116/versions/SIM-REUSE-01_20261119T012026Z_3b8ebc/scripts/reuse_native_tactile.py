"""Offline sensor-side emission and separate feature-only shadow replay for original A."""
import argparse
from collections import Counter
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from reuse_research_replay import (
    FrozenResearch, PUBLIC, R0, line, lines, load_verified_module, project_native,
    read, require, sha, write,
)

E02A = "SIM-E02-A_20261118T074737Z_40d724"
E02B = "SIM-E02-B_20261118T082354Z_1ba6ab"
OBSERVATION_FIELDS = {
    "source_step", "source_time_s", "delivery_step", "delivery_time_s",
    "virtual_tactile_left", "virtual_tactile_right", "valid_left", "valid_right",
}


def validate_receipt(trace, model, public_count):
    round_result = read(trace.parent / "results.json")
    recorded = round_result["raw_trajectory"]
    require(round_result["termination"] == "completed"
            and round_result["hardware_connected"] is False
            and round_result["qpos_written_after_reset"] is False
            and round_result["numeric_and_limits_completed"] is True
            and Path(recorded["path"]).resolve(strict=True) == trace.resolve(strict=True)
            and recorded["sha256"] == sha(trace)
            and round_result["metrics"]["physical_steps"] == public_count,
            "Missing matching original completed guarded round receipt")
    xml = ET.parse(model)
    finger_bodies = {}
    for side in ("left", "right"):
        matches = [node.attrib["name"] for node in xml.findall(".//body")
                   if node.find(f"./joint[@name='{side}_finger']") is not None]
        require(matches == ["Link7" if side == "left" else "Link8"], "Frozen A finger mapping failed")
        finger_bodies[matches[0]] = side
    require(len(xml.findall(".//body[@name='diagnostic_target']/geom[@name='target_obb']")) == 1,
            "No uniquely bound target proxy")
    return round_result, finger_bodies


def native_forces(trajectory, finger_bodies, count, run_id, normal_force_cutoff_n):
    # Step zero was not observed in the original trajectory. The E02-A sampler
    # enumerates row indices starting at zero and treats this row as invalid.
    missing_initial = dict(run_id=run_id, trial_id=run_id, timestamp_sim=0.)
    dense = [missing_initial]
    for row in lines(trajectory):
        contacts = row["measurement"]["contact_pairs"]
        require(row["run_id"] == run_id and type(contacts) is list
                and len(contacts) == row["contact_count"], "Incomplete native contact batch")
        totals = {"left": 0., "right": 0.}
        for candidate in contacts:
            pair = {candidate["body1"], candidate["body2"]}
            matched = next((body for body in finger_bodies if pair == {"diagnostic_target", body}), None)
            require(type(candidate["target_finger"]) is bool and
                    candidate["target_finger"] == (matched is not None), "Native contact identity disagrees")
            if matched is None:
                continue
            force, distance = candidate["normal_force_n"], candidate["distance_m"]
            require(all(type(v) in (float, int) and math.isfinite(v) for v in (force, distance)),
                    "Missing native finger contact measurement")
            if distance <= 0.0 and force > normal_force_cutoff_n:
                totals[finger_bodies[matched]] += force
        dense.append(dict(run_id=run_id, trial_id=run_id, timestamp_sim=row["simulation_time_sec"],
                          left_contact_force_gt=totals["left"], right_contact_force_gt=totals["right"]))
    require(len(dense) == count + 1, "Native tactile and robot axes diverge")
    return dense


def emit(versions, out, trajectory, model):
    research = FrozenResearch(versions)
    module_path = research.file(E02A, "scripts/build_observations.py")
    config_path = research.file(E02A, "configs/abstract_tactile_v1.json")
    source_guard = research.file(E02B, "models/SIM_E02_B/carton_proxy/physics_config.json")
    source_finger_path = research.file(E02B, "scripts/physics_fov_checked.py")
    original = load_verified_module("sim_reuse_frozen_abstract_tactile", module_path)
    config = read(config_path)
    cutoff = read(source_guard)["engineering_guards"]["normal_force_positive_n"]
    require(config["physics_dt_s"] == 0.002 and config["sample_every_steps"] == 5
            and config["conditions"]["nominal"]["delay_steps"] == 0
            and config["conditions"]["nominal"]["dropping"] is None,
            "Unexpected frozen nominal emitter contract")
    require(type(cutoff) in (int, float) and math.isfinite(cutoff) and cutoff > 0,
            "Invalid frozen numerical normal force cutoff")
    first_digest = sha(trajectory)
    out.mkdir(parents=True, exist_ok=False)
    public = out / "public_joint_feedback.jsonl"
    observed, model_digest = project_native(trajectory, model, public)
    receipt, fingers = validate_receipt(trajectory, model, observed)
    dense = native_forces(trajectory, fingers, observed, receipt["run_id"], cutoff)
    attempts, delivered = original.sample(dense, config, config["conditions"]["nominal"])
    require(attempts[0]["attempt_status"] == "invalid_input" and len(delivered) == observed // 5,
            "Initial or subsequent nominal tactile delivery incomplete")
    require(sha(trajectory) == first_digest, "Native source changed between sensor and robot projections")
    tactile_path = out / "abstract_tactile_observations.jsonl"
    packets_with_positive_response = 0
    with tactile_path.open("x", encoding="utf-8") as stream:
        for item in delivered:
            obs = item["tactile_observation"]
            require(obs["source_type"] == "abstract_simulation" and obs["calibration_status"] == "unavailable"
                    and obs["physical_layout_status"] == "unresolved" and obs["valid_mask"] == [True, True],
                    "Invalid E02-A abstract sensor contract")
            left, right = obs["virtual_tactile_left"], obs["virtual_tactile_right"]
            packets_with_positive_response += int(left > 0 or right > 0)
            line(stream, dict(source_step=item["physics_step"], source_time_s=item["timestamp_sim"],
                              delivery_step=item["delivery_step"], delivery_time_s=item["delivery_timestamp_sim"],
                              virtual_tactile_left=left, virtual_tactile_right=right,
                              valid_left=True, valid_right=True))
    write(out / "sensor_emission_result.json", dict(
        status="PASS_offline_simulator_sensor_emitter", run_id=receipt["run_id"], source=str(trajectory),
        source_sha256=first_digest, round_receipt_sha256=sha(trajectory.parent / "results.json"),
        model=str(model), model_sha256=model_digest,
        e02a_sampler_sha256=sha(module_path), e02a_config_sha256=sha(config_path),
        e02b_contact_aggregation_sha256=sha(source_finger_path), e02b_guard_sha256=sha(source_guard),
        contact_aggregation={"maximum_distance_m": 0.0, "strict_positive_force_threshold_n": cutoff,
                             "finger_body_mapping": fingers},
        public_robot_frames=observed, abstract_tactile_packets=len(delivered),
        packets_with_positive_response=packets_with_positive_response,
        raw_contacts_exported=False, target_state_exported=False, label_exported=False,
        channels=["virtual_tactile_left", "virtual_tactile_right"],
        scope="two dimensionless relative responses from a simulator-side model",
        condition="nominal_zero_delay_assumption", reference_force_N=config["conditions"]["nominal"]["reference_force_N"],
        absent_initial_step_excluded=True, independent_calibration=False, true_electronic_skin=False,
        public_robot_sha256=sha(public), abstract_tactile_path=tactile_path.name,
        abstract_tactile_sha256=sha(tactile_path)))
    print("Emitted", len(delivered), "abstract tactile packets from", observed, "original A states")


def shadow(versions, out, sensor):
    research = FrozenResearch(versions)
    emission = read(sensor / "sensor_emission_result.json")
    public = sensor / "public_joint_feedback.jsonl"
    tactile = sensor / "abstract_tactile_observations.jsonl"
    require(emission["status"] == "PASS_offline_simulator_sensor_emitter"
            and sha(public) == emission["public_robot_sha256"]
            and sha(tactile) == emission["abstract_tactile_sha256"],
            "Isolated sensor partition no longer matches emission receipt")
    packets = list(lines(tactile))
    frames = []
    for row in lines(public):
        require(set(row) == PUBLIC and row["run_id"] == emission["run_id"]
                and row["model_sha256"] == emission["model_sha256"],
                "Raw or mismatched robot fields in the standalone consumer")
        if row["step"] % 5 == 0:
            frames.append(row)
    require(len(packets) == len(frames) == emission["abstract_tactile_packets"] > 0,
            "Tactile or robot stream incomplete")
    x, times, origins, delivery = [], [], [], []
    for frame, packet in zip(frames, packets):
        t = frame["stamp_s"]
        source, delivered = packet["source_time_s"], packet["delivery_time_s"]
        require(set(packet) == OBSERVATION_FIELDS and source == delivered == t
                and packet["source_step"] == packet["delivery_step"] == frame["step"]
                and packet["valid_left"] is True and packet["valid_right"] is True,
                "Invalid nominal causal observation; not eligible for shadow replay")
        responses = [packet[key] for key in ("virtual_tactile_left", "virtual_tactile_right")]
        require(all(type(r) in (int, float) and math.isfinite(r) and 0 <= r < 1 for r in responses),
                "Unapproved abstract response")
        x.append(responses + [1., 1., 0., 0., 0.])
        times.append(t)
        origins.append(source)
        delivery.append(delivered)
    x = np.asarray(x, dtype=np.float32)
    clocks = tuple(np.asarray(a) for a in (times, origins, delivery))
    out.mkdir(parents=True, exist_ok=False)
    algorithm_path = out / "r0_estimates.jsonl"
    # Frozen R0 fold parameters provide interface exercise on a different native
    # box fixture. This is not a held-out accuracy or deployment claim.
    fold = "fold_0"
    research.predict(algorithm_path, x, clocks, fold)
    cut = len(packets) // 2
    research.predict(out / "r0_prefix.jsonl", x[:cut], tuple(a[:cut] for a in clocks), fold)
    estimates = list(lines(algorithm_path))
    require(list(lines(out / "r0_prefix.jsonl")) == estimates[:cut], "Native R0 prefix differs")
    patterns, actions = Counter(), Counter()
    advice = research.shadow()
    with (out / "shadow_decisions.jsonl").open("x", encoding="utf-8") as stream:
        for i, (p, frame) in enumerate(zip(estimates, frames)):
            t = times[i]
            estimate = p["methods"][R0]
            patterns[estimate["contact_state"]] += 1
            selected = {k: estimate[k] for k in research.packet_tools.CONTACT_PACKET}
            selected.update(source_time_s=origins[i], delivery_time_s=delivery[i])
            robot = dict(valid=frame["command_limits_ok"], joint_limits_ok=frame["joint_limits_ok"],
                         opening_m=frame["opening_m"], commanded_gap_m=frame["commanded_gap_m"],
                         source_time_s=t, delivery_time_s=t)
            public_packet = dict(timestamp_sim=t, source_group_id=frame["run_id"], estimator_id=R0,
                                 controller_mode="SHADOW_EVALUATE", contact=selected, robot=robot,
                                 visual=dict(observation_valid=False, target_localization_valid=False,
                                             source_time_s=None, delivery_time_s=None),
                                 planning=None)
            decision = advice.step(public_packet)
            require(decision["motion_permitted"] is False, "Native shadow unexpectedly permits motion")
            actions[decision["proposed_action"]] += 1
            line(stream, dict(inputs=public_packet, shadow=decision))
    write(out / "result.json", dict(
        status="PASS_native_feedback_emulated_tactile_shadow", evidence_scope="offline pass on one guarded native A result",
        run_id=emission["run_id"], decisions=len(estimates), exact_prefix_matches=cut,
        estimated_contact_states={str(k): v for k, v in patterns.items()}, advisory_counts=dict(actions),
        input_feature_fields=list(research.rule.FEATURES),
        sensor_partition_sha256={"public_robot_feedback": sha(public), "abstract_tactile_packets": sha(tactile),
                                 "emission_receipt": sha(sensor / "sensor_emission_result.json")},
        research_source_sha256=research.inputs, full_native_trace_opened_by_consumer=False,
        ground_truth_labels_read=False, calibration_valid=False, visual_target_verified=False,
        controller_queries_executor=False, motion_permissions=0, actuator_writes=0,
        dynamic_stop_tested=False, stable_grasp_claim=False, training_executed=False,
        model_use="frozen R0 fold_0 for interface exercise only; original native box is a different fixture"))
    print("Feature-only raw-isolated shadow", len(estimates), "decisions,", dict(actions))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    sub = parser.add_subparsers(dest="mode", required=True)
    producer = sub.add_parser("emit")
    producer.add_argument("--trajectory", type=Path, required=True)
    producer.add_argument("--model", type=Path, required=True)
    receiver = sub.add_parser("shadow")
    receiver.add_argument("--sensor-output", type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "emit":
        emit(args.versions, args.output, args.trajectory, args.model)
    else:
        shadow(args.versions, args.output, args.sensor_output)
