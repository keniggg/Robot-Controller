"""Independently read back the zero-step preflight and first admitted reference."""
import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def first(path):
    with path.open() as stream:
        return json.loads(next(stream))


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def require(condition, issue):
    if not condition:
        raise ValueError(issue)


def frame_proof(outputs, frame, f_phase):
    uid = frame["frame_uid"]
    identity = (uid, frame["frame_id"], frame["run_id"], f_phase)
    receipt = first(outputs / "result_delivery.jsonl")
    require(identity == tuple(receipt[k] for k in (
        "frame_uid", "frame_id", "run_id", "sequence_phase")), "FIFO frame binding")
    require(frame["formal_run_exposure"] == (f_phase == "RUN"), "formal exposure flag")
    require(frame["m3_calibration_passed"] and frame["m3_result_consumer_completed"],
            "live calibration or consumer not verified")
    require(frame["accepted_detector_anchor"], "no accepted detector anchor")
    owner = "ContactRuntime.accept_m3_result"
    require(receipt["consumer"] == owner, "unexpected consumer")
    require(frame["clock_domain"] == receipt["clock_domain"], "cross-clock timing")
    stage_fields = ("capture_start_ns", "capture_end_ns", "detector_start_ns",
                    "detector_end_ns", "tracker_start_ns", "tracker_end_ns",
                    "M3_start_ns", "M3_end_ns", "Q1_start_ns", "Q1_end_ns",
                    "Q2_start_ns", "Q2_end_ns", "publish_ns", "receive_ns",
                    "consume_ns", "consume_end_ns")
    clocks = [frame[k] for k in stage_fields]
    require(clocks == sorted(clocks), "frame stage clock inversion")
    consumer_fields = ("publish_ns", "receive_ns", "consume_ns", "consume_end_ns")
    require(all(frame[k] == receipt[k] for k in consumer_fields), "FIFO clock mismatch")
    for mode in ("V1", "V2"):
        method = receipt["methods"][mode]
        require(method["available"] and method["q1_state"] == method["q2_state"] == "VALID"
                and method["consumed_mask"]["area_px"] > 0 and not method["m3_update"],
                "detector anchor did not enter the normal downstream consumer")
    artifact_hashes = {}
    for name in ("rgb", "depth", "support", "capture_state"):
        artifact_path = outputs / frame[f"{name}_path"]
        digest = sha(artifact_path)
        require(digest == frame[f"{name}_sha256"], f"capture artifact hash [{name}]")
        artifact_hashes[name] = {"path": str(artifact_path), "sha256": digest}
    return {
        "frame_uid": uid, "source_step": frame["source_step"],
        "artifact_hashes": artifact_hashes, "consumer": owner,
        "capture_to_consume_wall_ms": (frame["consume_ns"] - frame["capture_start_ns"]) / 1e6,
        "publish_to_receive_wall_us": (frame["receive_ns"] - frame["publish_ns"]) / 1e3,
        "receive_to_consume_wall_us": (frame["consume_ns"] - frame["receive_ns"]) / 1e3,
        "frame_age_at_use_sim_s": frame["observation_age_at_use_sim_s"],
        "fifo_receipt_source": str(outputs / "result_delivery.jsonl"),
        "wall_clock_domain": frame["clock_domain"],
    }


def audit(trial):
    root=trial.parents[1]
    contract_path=root/'configs/independent_source_contract.json'
    source=read(contract_path)
    execution=read(root/'configs/contact_policy.json')
    preflight_path = trial / "same_process_preflight.json"
    preflight = read(preflight_path)
    gate = read(trial / "formal_first_anchor_gate.json")
    writer = read(trial / "first_actual_reference_write.json")
    require(preflight["status"] == "SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS", "preflight status")
    require(preflight["actual_mj_step_calls"] == preflight["actual_ctrl_write_calls"] == 0,
            "preflight integrated or wrote references")
    require(preflight["complete_source_integration_vector_unchanged"]
            and preflight["source_ctrl_unchanged"], "preflight changed physics source")
    require(preflight["tactile_preflight"]["status"] == "TACTILE_AND_STOP_INTERFACES_READY",
            "tactile interface not ready")
    require(preflight["tactile_preflight"]["receipt"]["physically_delivered_samples"] == 0,
            "tactile fixture delivered a physical sample")
    require(gate["status"] == writer["status"] == "PASS" and gate["before_any_reference_or_step"],
            "formal anchor/reference gate")
    require(gate["real_mj_step_calls"] == gate["ctrl_write_calls"] == writer["actual_mj_step_calls"] == 0
            and writer["actual_ctrl_write_calls"] == 1, "first reference precedence")
    require(preflight["pid"] == gate["pid"] == writer["pid"], "worker changed")
    require(preflight["source_step"] == gate["source_step"] == writer["source_step"] == execution['source_step'],
            "wrong model-state origin")
    require(source['source_snapshot']==preflight['source_snapshot']==execution['source_snapshot'] and
            source['parent_snapshot_id']==source['source_snapshot']['sha256']==gate['source_snapshot_sha256'],
            "fresh physical source provenance")
    keys=('parent_snapshot_id','initialization_group_id','physical_source_group_id','object_instance_id',
          'rollout_id','camera_condition_id')
    require(all(source[k]==preflight[k] for k in keys), "independent source identity")
    require(preflight["clock_s"] == gate["source_time_s"] == writer["source_time_s"],
            "origin simulation time changed")
    require(writer["exact_admitted_reference"] and writer["exact_prior_reference"]
            and writer["actual_qpos_unchanged"] and writer["actual_qvel_unchanged"],
            "first reference inconsistent with source")
    require(writer["preflight"]["sha256"] == sha(preflight_path), "first write preflight provenance")
    pre = preflight["first_delivered_frame"]
    formal = first(trial / "vision" / "frames.jsonl")
    require(gate["frame_uid"] == formal["frame_uid"] != pre["frame_uid"], "preflight reused as formal")
    require(pre["consume_end_ns"] <= preflight["monotonic_ns"]
            < formal["capture_start_ns"] <= formal["consume_end_ns"] <= writer["monotonic_ns"],
            "preflight/formal exposure/first write ordering")
    next_integration=first(trial / 'vision' / 'next_integration.jsonl')
    require(next_integration['frame_uid']==formal['frame_uid'] and next_integration['pid']==writer['pid'] and
            next_integration['consume_end_ns']==formal['consume_end_ns'] and
            writer['monotonic_ns']<=next_integration['next_integration_start_ns'] and
            next_integration['next_integration_step']==preflight['source_step']+1,
            "first original integration ordering")
    return {
        "status": "ACTUAL_SAME_WORKER_PREFLIGHT_READBACK_PASS",
        "source_contract_sha256":sha(contract_path),"independent_source_identity":{k:source[k] for k in keys},
        "first_original_next_integration":next_integration,
        "physical_source_step": preflight["source_step"], "source_sim_time_s": preflight["clock_s"],
        "pid_in_sandbox": preflight["pid"], "preflight_actual_mj_steps": 0,
        "preflight_actual_reference_writes": 0, "first_write_completed_ns": writer["monotonic_ns"],
        "preflight": frame_proof(trial / "vision_preflight", pre, "PREFLIGHT"),
        "formal_anchor": frame_proof(trial / "vision", formal, "RUN"),
        "preflight_receipt_sha256": sha(preflight_path),
        "formal_anchor_gate_sha256": sha(trial / "formal_first_anchor_gate.json"),
        "first_write_sha256": sha(trial / "first_actual_reference_write.json"),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(audit(args.trial.resolve()), indent=2, ensure_ascii=False))
