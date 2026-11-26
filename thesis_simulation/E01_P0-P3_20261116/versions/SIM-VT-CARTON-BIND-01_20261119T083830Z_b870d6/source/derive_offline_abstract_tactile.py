#!/usr/bin/env python3
"""Project a verified, completed native trace to dimensionless tactile packets.

The producer reads the private trace. Its output contains no raw contact
forces, pair identities, poses or simulator state. The reconstructed release
schedule is a replay convention. The script measures no sensor transport.
"""
import argparse
import ast
from collections import deque
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace


E02A = "SIM-E02-A_20261118T074737Z_40d724"
E02B = "SIM-E02-B_20261118T082354Z_1ba6ab"
GRIP = "SIM-E04-B-GRIP-01_20261119T015908Z_784150"
FROZEN = {
    E02A + "/scripts/build_observations.py":
        "11ad46a5399b967e99a5327525d000dcdc075fd0de40bf1ce984e1d79aeaa357",
    E02A + "/configs/abstract_tactile_v1.json":
        "547f797cff095a0511cddf88dc7654a724e68b45e8d4275f06cfec07cbc8db01",
    E02B + "/models/SIM_E02_B/carton_proxy/physics_config.json":
        "0d8d3768da66ec639590944e7bb7deb0d145dab432273ab91fb1722bf01dea53",
    GRIP + "/source_snapshot/.worktrees/protocol-v3-upgrade/simulation_validation/grip01_observer.py":
        "37a676d28dd5deb8858166b29f40ff16bccbf63d1f61344ee5c564276781323c",
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_frozen(root):
    paths = [root / rel for rel in FROZEN]
    for path, expected in zip(paths, FROZEN.values()):
        require(digest(path) == expected, f"Frozen tactile source differs: {path}")
    return paths


def definitions(path, selected, namespace):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    body = []
    names = set()
    for statement in tree.body:
        name = None
        if isinstance(statement, (ast.FunctionDef, ast.ClassDef)):
            name = statement.name
        elif isinstance(statement, ast.Assign) and len(statement.targets) == 1:
            target = statement.targets[0]
            if isinstance(target, ast.Name):
                name = target.id
        if name in selected:
            body.append(statement)
            names.add(name)
    require(names == set(selected), f"Frozen definition set differs: {path}")
    exec(compile(ast.Module(body=body, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


def producer(versions, run_id):
    sample_source, config_path, force_path, grip_source = read_frozen(versions)
    config = load(config_path)
    force = load(force_path)["engineering_guards"]["normal_force_positive_n"]
    sample = definitions(sample_source,
                         ("SIDES", "finite", "need", "quality", "descriptor", "physical_forces", "sample"),
                         {"math": math})
    grip = definitions(grip_source, ("CADENCE", "FINGER_BODY", "require", "numeric", "SensorProducer"),
                       {"deque": deque, "math": math})
    require(grip["CADENCE"] == config["sample_every_steps"], "Tactile cadence mismatch")
    source = SimpleNamespace(sensor=sample, force_cutoff=force, sensor_cfg=config)
    return grip["SensorProducer"](source, run_id, {"delay_steps": 0, "drop_source_ticks": []}), config


def completed_trace(physics, expected_model):
    trace = physics / "round_00/trajectory.jsonl"
    worker = load(physics / "worker_results.json")
    round_result = load(physics / "round_00/results.json")
    finished = load(physics / "stepping_finished.json")
    isolation = load(physics / "isolation_result.json")
    run_id = worker["run_id"]
    require(run_id == finished["run_id"] == round_result["run_id"], "Run identity differs across receipts")
    require(worker["planned_rounds"] == 1 and len(worker["rounds"]) == 1
            and worker["completed_without_numeric_or_limit_failure"] and worker["stability_qualified"]
            and worker["finalization_complete"] and worker["finalization_exit_code"] == 0
            and round_result["numeric_and_limits_completed"] and round_result["stability_qualified"]
            and round_result["termination"] == finished["termination"] == "completed"
            and worker["hardware_connected"] is False and round_result["hardware_connected"] is False
            and isolation["passed"] is True and isolation["returncode"] == 0,
            "Expected a completed and sealed one-round isolated native trace")
    require(round_result["model"]["sha256"] == expected_model == digest(physics / "scene/model.xml"),
            "Trace must be bound to the requested compiled model")
    trace_sha = digest(trace)
    require(round_result["raw_trajectory"]["sha256"] == trace_sha, "Native trace differs from its seal")
    require(type(finished["real_steps"]) is int and finished["real_steps"] > 0
            and worker["total_physical_steps"] == finished["real_steps"], "Native step totals disagree")
    return trace, trace_sha, run_id, finished["real_steps"]


def project(trace, expected_steps, model, run_id, group, adapter, config):
    cadence = config["sample_every_steps"]
    dt = config["physics_dt_s"]
    rows = []
    last_step = 0
    prior_record_ns = 0
    with trace.open(encoding="utf-8") as stream:
        for step, line in enumerate(stream, start=1):
            item = json.loads(line)
            stamp = item["simulation_time_sec"]
            record_ns = item["producer_monotonic_ns"]
            require(item["run_id"] == run_id and item["model_sha256"] == model
                    and item["hardware_connected"] is False and item["cycle"] == 0
                    and item["real_mj_step_calls"] == item["round_step"] == step
                    and math.isfinite(stamp) and abs(stamp - step * dt) <= 1e-8
                    and type(record_ns) is int and record_ns >= prior_record_ns,
                    "Native trace row does not match declared run, sample clock or model")
            last_step = step
            prior_record_ns = record_ns
            if step % cadence:
                continue
            # The frozen source adapter classifies raw contacts and generates
            # the same two scalars as GRIP-01. Its live delivery method is
            # deliberately unused, since this pass happens after the run.
            sample = adapter.acquire(step, stamp, item["measurement"]["contact_pairs"], None)
            require(sample["scheduled_delivery_step"] == step, "Nominal replay schedule differs")
            adapter.pending.clear()
            rows.append({
                "run_id": run_id, "source_group_id": group,
                "source_step": step, "source_time_s": stamp, "source_tick": sample["source_tick"],
                "source_trajectory_record_monotonic_ns": record_ns,
                "source_monotonic_ns": None, "delivery_monotonic_ns": None,
                "actual_delivery_step": None, "actual_delivery_time_s": None,
                "nominal_replay_delivery_step": step, "nominal_replay_delivery_time_s": stamp,
                "left": sample["left"], "right": sample["right"],
                "valid_left": sample["valid_left"], "valid_right": sample["valid_right"],
                "observation_scope": "offline projection of actual guarded contacts",
                "source_type": "abstract_simulation", "measurement_unit": "dimensionless relative response",
            })
    require(last_step == expected_steps and len(rows) == expected_steps // cadence,
            "Sealed native trace and projected cadence totals disagree")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--physics", type=Path, required=True)
    parser.add_argument("--model-sha256", required=True)
    parser.add_argument("--source-group-id", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    require(not args.output_dir.exists(), "Expected a fresh output directory")
    trace, trace_sha, run_id, steps = completed_trace(args.physics, args.model_sha256)
    adapter, config = producer(args.versions, run_id)
    rows = project(trace, steps, args.model_sha256, run_id, args.source_group_id, adapter, config)
    args.output_dir.mkdir()
    path = args.output_dir / "abstract_tactile_offline.jsonl"
    with path.open("x", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
    receipt = {
        "run_id": run_id, "source_group_id": args.source_group_id,
        "source_model_sha256": args.model_sha256, "source_trace_sha256": trace_sha,
        "frozen_sources_sha256": FROZEN, "tactile_artifact_sha256": digest(path),
        "scope": "offline nominal replay; no observed tactile acquisition, transport or consumer latency",
        "physical_steps_read": steps, "sample_every_steps": config["sample_every_steps"],
        "sample_age_limit_s": config["max_sample_age_s"], "samples": len(rows),
        "nonzero_samples": sum(row["left"] > 0 or row["right"] > 0 for row in rows),
        "initial_step_zero": "no sample", "new_physical_steps": 0,
    }
    with (args.output_dir / "offline_tactile_receipt.json").open("x", encoding="utf-8") as stream:
        json.dump(receipt, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
