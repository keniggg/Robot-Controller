"""Read SIM-E01-01 source records and write isolated SIM-E02-A physical truth and labels."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import numpy as np


TRIALS = ("nominal_01", "nominal_02")
STATES = {
    (False, False): "no_contact",
    (True, False): "left_only_contact",
    (False, True): "right_only_contact",
    (True, True): "bilateral_contact",
}
RUN_ID = "SIM_E01_01"
TRUTH_LABEL = "mujoco_simulation_ground_truth"
CONTACT_KEYS = (
    "contact_state_gt", "left_contact_gt", "right_contact_gt", "left_contact_force_gt",
    "right_contact_force_gt", "contact_position_gt", "slip_state_gt", "slip_label_validity",
)
SOURCE_CONTACT_STATES = {
    "no_contact": "none", "left_only_contact": "left_only",
    "right_only_contact": "right_only", "bilateral_contact": "bilateral",
}
SOURCE_EVENT_ORDER = (
    "S0", "S1", "S2", "S2_confirmed", "closure_start", "left_first_contact",
    "S3", "right_first_contact", "S4", "S4_confirmed",
)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def jsonl(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def write_json(path, obj):
    with path.open("x", encoding="utf-8") as out:
        json.dump(obj, out, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
        out.write("\n")


def as_line(obj):
    return json.dumps(obj, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False) + "\n"


def write_jsonl(path, rows):
    with path.open("x", encoding="utf-8") as out:
        for row in rows:
            out.write(as_line(row))


def close(a, b):
    return math.isclose(a, b, rel_tol=0, abs_tol=1e-9)


def contact_label(left, right):
    if type(left) is not bool or type(right) is not bool:
        return "unknown"
    return STATES[left, right]


def recheck_contacts(row, tol):
    """Recompute absolute positive per-side normal components from solver-contact rows."""
    amounts = {}
    for side, body in (("left", "Link7"), ("right", "Link8")):
        accepted = []
        for sample in row["contact_position_gt"][side]:
            require({sample["body1"], sample["body2"]} == {"diagnostic_target", body},
                    f"{side} unexpected solver body pair at step {row['step']}")
            components = sample["force_torque_contact_frame"]
            normal = sample["normal_world_from_geom1_to_geom2"]
            require(len(components) == 6 and len(normal) == 3
                    and all(math.isfinite(x) for x in components + normal), "Malformed solver components")
            require(close(math.sqrt(sum(v*v for v in normal)), 1), "Non-unit contact normal")
            force = max(0, components[0])
            require(close(force, sample["normal_force_n"]), "Normal component mismatch")
            if sample["distance_m"] <= 0 and force > tol:
                accepted.append(force)
        amounts[side] = sum(accepted)
        require(close(amounts[side], row[f"{side}_contact_force_gt"]),
                f"Archived {side} normal force inconsistent at step {row['step']}")
        require(type(row[f"{side}_contact_gt"]) is bool
                and (amounts[side] > tol) == row[f"{side}_contact_gt"],
                f"Archived {side} contact flag inconsistent at step {row['step']}")
    label = contact_label(amounts["left"] > tol, amounts["right"] > tol)
    require(SOURCE_CONTACT_STATES[label] == row["contact_state_gt"], "Archived contact state mismatch")
    return label


def frozen_paths(prior, sealer, paths):
    snapshots = {}
    for relative in paths:
        actual = sha(prior/relative)
        require(sealer.get(relative) == actual, f"Missing or changed frozen source: {relative}")
        snapshots[relative] = actual
    return snapshots


def audit_sampled(prior, trial, phys, dense, summary):
    sampled = list(jsonl(phys/"sampled_steps.jsonl"))
    visual = list(jsonl(prior/"datasets/SIM_E01/annotations"/trial/"multimodal_frames.jsonl"))
    n = len(sampled)
    require(n == len(visual) == summary["sampling_frames"], "Stored sample count mismatch")
    npz_array_shapes = {}
    hist = Counter()
    joint_match = 0
    samples_steps = []
    names = ("time", "qpos", "qvel", "ctrl", "act", "mocap_pos", "mocap_quat", "qacc_warmstart")
    with np.load(phys/"sample_states.npz", allow_pickle=False) as bank:
        require(set(bank.files) == set(names), "Unexpected sample state bank schema")
        for name in bank.files:
            values = bank[name]
            require(len(values) == n and np.isfinite(values).all(), f"Bad sample bank array {name}")
            npz_array_shapes[name] = list(values.shape)
        for i, (s, m) in enumerate(zip(sampled, visual)):
            step = s["step"]
            d = dense[step]
            samples_steps.append(step)
            require(s["frame_id"] == m["frame_id"] == i and s["run_id"] == m["run_id"] == d["run_id"]
                    and s["trial_id"] == m["trial_id"] == d["trial_id"] == trial
                    and step == m["physics_step"], f"Sample key mismatch at frame {i}")
            require(all(s[k] == value for k, value in d.items()), "Sampled physical fields differ from dense")
            require(s["timestamp_sim"] == m["timestamp_sim"] == d["timestamp_sim"] == float(bank["time"][i]),
                    f"Simulation timestamp mismatch at frame {i}")
            require(s["phase"] == m["simulation_phase"] and s["regular_sample"] == m["regular_sample"],
                    "Visual merge phase or cadence changed")
            require(all(m["simulation_contact_truth"][k] == d[k] for k in CONTACT_KEYS), "Merged truth mismatch")
            robot = m["robot_state"]
            require(robot["robot_joint_state"] == d["robot_joint_state"]
                    and robot["robot_ee_pose"] == d["robot_ee_pose"]
                    and robot["gripper_opening"] == d["gripper_opening_m"]
                    and robot["gripper_command"] == d["gripper_command"], "Merged robot state mismatch")
            joint_match += 1
            for name in ("qpos", "qvel", "ctrl"):
                require(np.array_equal(bank[name][i], s[name]), f"Sampled {name} bank row mismatch")
            visual_obs = m["visual_observation"]
            hist[visual_obs["yolo_detection_status"]] += 1
            require(visual_obs["tracking_status"] == "lost" and visual_obs["yolo_predicted_mask"] is None,
                    "Unexpected historical perception state")
    require(all(a < b for a,b in zip(samples_steps,samples_steps[1:])), "Sample steps not strictly monotone")
    return dict(count=n, verified_joint_rows=joint_match, visual_detection_counts=dict(hist),
                tracking_lost_rows=n, verified_all_stored_timestamps=True, npz_array_shapes=npz_array_shapes)


def infer(prior, trial, sealed, cfg, anchors, plan):
    rel = Path("datasets/SIM_E01/physics_truth")/trial
    phys = prior/rel
    relatives = [str(rel/path) for path in ("steps.jsonl", "sampled_steps.jsonl", "sample_states.npz",
                                           "trial_config.json", "summary.json")]
    relatives.append(f"datasets/SIM_E01/annotations/{trial}/multimodal_frames.jsonl")
    sources = {**anchors, **frozen_paths(prior, sealed, relatives)}
    summary = read(phys/"summary.json")
    trial_cfg = read(phys/"trial_config.json")
    dense = list(jsonl(phys/"steps.jsonl"))
    # Events are recomputed from dense data; the frozen summary serves as a separately archived check.
    dt = cfg["dt_s"]
    tol = cfg["engineering_guards"]["normal_force_positive_n"]
    threshold_s = cfg["engineering_guards"]["persistent_bilateral_min_s"]
    steps_for_hold = round(threshold_s/dt)
    require(steps_for_hold > 0 and close(steps_for_hold*dt, threshold_s), "Non-aligned original hold criterion")
    require(trial_cfg["dt_s"] == summary["dt_s"] == dt, "Mismatched timestep in source configuration")
    require(trial_cfg["physics_config_sha256"] == sources["models/SIM_E01/carton_nominal/physics_config.json"],
            "Frozen trial config mismatch")
    require(trial_cfg["model_sha256"] == sources[trial_cfg["model_path"]] == summary["model_xml_sha256"],
            "Frozen trial model config mismatch")
    require(len(dense) == 1+summary["actual_mj_step_count"] == summary["dense_full_truth_rows"],
            "Stored dense step count mismatch")
    commands, segments, source_indices = plan
    require(len(commands) == len(segments) == len(source_indices) == len(dense)-1,
            "Frozen plan and dense physics step counts differ")
    last_dwell_step = int(np.flatnonzero(segments == "close")[0])
    require(segments[last_dwell_step-1] == "pregrasp_dwell", "Plan does not qualify pregrasp before close")
    labels, truth, events, transition_list = [], [], {}, []
    lcounts, counts = Counter(), Counter()
    previous_label = None
    active_transition = None
    hold = 0
    max_hold = 0
    last_time = -math.inf
    eligible_hold = False
    time_delta_error = 0.

    def event(name, row, **extra):
        return events.setdefault(name, {"physics_step":row["step"], "timestamp_sim":row["timestamp_sim"],
                   "event_id":f"{RUN_ID}/{trial}/{name}/{row['step']:06d}", **extra})

    for i,row in enumerate(dense):
        require(row["step"] == i and row["run_id"] == RUN_ID and row["trial_id"] == trial,
                "Physical step and identity fail sequence audit")
        t = row["timestamp_sim"]
        require(math.isfinite(t) and t > last_time and close(i*dt,t), "Invalid dense timestamp")
        if math.isfinite(last_time):
            time_delta_error = max(time_delta_error,abs(t-last_time-dt))
        last_time = t
        require(close(row["contact_threshold_n"],tol), "Archived threshold mismatch")
        require(row["slip_state_gt"] == "unknown" and row["slip_label_validity"] is False,
                "Unexpected slip labeling in E01 source")
        raw = recheck_contacts(row,tol)
        phase, segment = row["phase"], row["control_segment"]
        if i > 0:
            source_index = source_indices[i-1]
            require(segment == segments[i-1] and np.array_equal(row["ctrl"], commands[i-1])
                    and row["source_control_index"] == (int(source_index) if source_index >= 0 else None),
                    f"Archived command, source index or segment differs from the frozen plan at step {i}")
        require(close(row["gripper_opening_m"], row["qpos"][7]-row["qpos"][6])
                and row["gripper_command"] == row["ctrl"][6:8], "Inconsistent gripper opening or command")
        if phase in ("S0", "S1", "S2"):
            event(phase,row)
        # Frozen pregrasp qualification refers to the last dwell step before the predetermined close.
        if i == last_dwell_step:
            speed = max(abs(x) for x in row["qvel"][:6])
            error = max(abs(q-c) for q,c in zip(row["qpos"][:6],row["ctrl"][:6]))
            require(speed <= cfg["engineering_guards"]["pregrasp_joint_speed_max_rad_s"]
                    and error <= cfg["engineering_guards"]["pregrasp_joint_position_error_max_rad"],
                    "Original pregrasp threshold not satisfied")
            eligible_hold = True
            event("S2_confirmed",row,max_joint_speed_rad_s=speed,max_tracking_error_rad=error)
        if segment=="close":
            event("closure_start",row)
        for side in ("left","right"):
            if row[f"{side}_contact_gt"]:
                event(side+"_first_contact",row,normal_force_n=row[f"{side}_contact_force_gt"])
        if raw=="bilateral_contact":
            event("bilateral_first_contact",row)
        if eligible_hold and raw!="no_contact":
            event("S3",row,first_contact_state=row["contact_state_gt"])
        if eligible_hold and raw=="bilateral_contact" and segment=="hold":
            hold+=1
            event("S4",row)
        else:
            hold=0
        max_hold=max(max_hold,hold)
        label = raw
        if hold >= steps_for_hold:
            label = "bilateral_hold_component"
            event("S4_confirmed",row,continuous_bilateral_s=hold*dt)
        if label != previous_label:
            active_transition = f"{RUN_ID}/{trial}/{label}/{i:06d}"
            transition_list.append(dict(physics_step=i,timestamp_sim=t,state_label=label,event_id=active_transition))
            previous_label=label
        key={"run_id":RUN_ID, "trial_id":trial, "physics_step":i, "timestamp_sim":t}
        truth.append({**row, **key, "source_type":TRUTH_LABEL})
        labels.append({**key, "phase":phase, "state_label":label,"state_valid":label!="unknown",
                       "label_source":TRUTH_LABEL,"event_id":active_transition,
                       "slip_label":"unknown","slip_validity":False})
        lcounts[label]+=1
        counts[raw]+=1

    for name in SOURCE_EVENT_ORDER:
        observed, archived = events[name], summary["events"][name]
        require(observed["physics_step"] == archived["step"]
                and observed["timestamp_sim"] == archived["timestamp_sim"], f"Source event {name} differs")
    require(close(hold*dt,summary["final_bilateral_hold_s"]) and close(max_hold*dt,summary["maximum_bilateral_hold_s"]),
            "Terminal or maximum hold duration differs")
    require(lcounts["unknown"]==0 and all(x["slip_label"]=="unknown" for x in labels),"Invalid label")
    sampled = audit_sampled(prior,trial,phys,dense,summary)
    hold_initial, hold_final = dense[len(dense)-hold], dense[-1]
    raw_states=[*STATES.values(),"unknown"]
    label_states=[*raw_states,"bilateral_hold_component"]
    event_report = dict(trial_id=trial, run_id=RUN_ID, dt_s=dt, dense_rows=len(dense),
        sampled_validation=sampled, events=events, state_transitions=transition_list,
        state_counts={k:lcounts[k] for k in label_states}, raw_contact_state_counts={k:counts[k] for k in raw_states},
        max_timestamp_step_error_s=time_delta_error, final_bilateral_hold_s=hold*dt,
        maximum_bilateral_hold_s=max_hold*dt,
        terminal_hold={"start_step":hold_initial["step"],"end_step":hold_final["step"],
           "start_timestamp_sim":hold_initial["timestamp_sim"],"end_timestamp_sim":hold_final["timestamp_sim"],
           "count_of_steps":hold,"count_steps_times_dt_s":hold*dt,
           "observed_end_minus_start_s":hold_final["timestamp_sim"]-hold_initial["timestamp_sim"],
           "counting_convention":"policy counts both endpoint states, each active step contributes one dt"},
        source_sha256=sources)
    return truth, labels, event_report


def content_hash(records, ignored):
    h = hashlib.sha256()
    for item in records:
        h.update(as_line({k:v for k,v in item.items() if k not in ignored}).encode("utf-8"))
    return h.hexdigest()


def main(prior, root):
    expected_root=prior.parent
    if root is not None:
        require(root.parent==expected_root and root.name.startswith("SIM-E02-A_"),
                "Writable result root must be a new, adjacent SIM-E02-A version")
    sealed={}
    for row in (prior/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, relative = row.split("  ",1)
        require(relative not in sealed,f"Duplicate frozen path {relative}")
        sealed[relative]=digest
    cfg_path="models/SIM_E01/carton_nominal/physics_config.json"
    cfg=read(prior/cfg_path)
    anchored=("sim_e01_experiment_manifest.json", cfg_path, cfg["model"]["model_path"],
              cfg["control_path"],"scripts/physics_fov_checked.py")
    anchors=frozen_paths(prior,sealed,anchored)
    with np.load(prior/cfg["control_path"], allow_pickle=False) as bank:
        plan = tuple(bank[k] for k in ("ctrl", "segments", "source_index"))
    results = [infer(prior,t,sealed,cfg,anchors,plan) for t in TRIALS]
    reps={}
    for i,key in enumerate(("truth","labels")):
        shared={"trial_id"} if i==0 else {"trial_id","event_id"}
        unique=[content_hash(x[i],shared) for x in results]
        require(unique[0]==unique[1],f"Nominal repeat content differs in {key}")
        reps[key]={"sides_excluding_trial_identity_identical":True,"normalized_sequence_sha256":unique[0]}
    meta = dict(status="verified_readonly_source_and_offline_labels", original_input_root=str(prior),
        trials={k:r[2] for k,r in zip(TRIALS,results)}, independent_physics_runs_this_stage=0,
        evidence_scope="simulation-derived truth and research label; no hardware claim",
        contact_rule=dict(left_body="Link7",right_body="Link8",target_body="diagnostic_target",
            source_force_unit="N", solver_frame_component="max(0, mj_contactForce(...)[0])",
            side_force="sum forces for side-target pairs with distance <= 0 and per-pair force > tolerance",
            tolerance_N=cfg["engineering_guards"]["normal_force_positive_n"],
            event_threshold="per-side sum strictly greater than tolerance",
            pose_convention="world metre position and wxyz orientation quaternion as recorded",
            normal_convention="normal_world_from_geom1_to_geom2 is the first triple of MuJoCo contact frame",
            finger_opening_convention="qpos[right_finger index 7] - qpos[left_finger index 6], metre",
            source_rule_path="scripts/physics_fov_checked.py", source_rule_sha256=anchors["scripts/physics_fov_checked.py"]),
        label_policy=dict(hold_condition="continuous bilateral force-qualified contact during segments named hold, after pregrasp qualification",
            threshold_s=cfg["engineering_guards"]["persistent_bilateral_min_s"], no_retroactive_hold_labels=True,
            unknown_supported_for_invalid_contact_flags=True,right_only_supported_by_rule=True,
            original_sample_timestamps_preserved=True, slip_classes_usable=False),
        source_repeat=reps)
    if root is not None:
        base=root/"datasets/SIM_E02_A"
        out=root/"results/SIM_E02_A/interactions"
        paths=[base/"simulation_ground_truth",base/"research_labels",out]
        for p in paths:
            p.mkdir(parents=True,exist_ok=True)
        for trial,(truth,labels,events) in zip(TRIALS,results):
            write_jsonl(base/"simulation_ground_truth"/(trial+".jsonl"),truth)
            write_jsonl(base/"research_labels"/(trial+".jsonl"),labels)
            write_json(out/(trial+"_events.json"),events)
        write_json(out/"interaction_audit.json",meta)
    print(json.dumps(meta,indent=2,ensure_ascii=False))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path)
    parser.add_argument("--prior",type=Path, required=True)
    args=parser.parse_args()
    require(contact_label(False,True)=="right_only_contact" and contact_label(None,False)=="unknown",
            "Fallback classification contract failed")
    main(args.prior.resolve(strict=True),args.root.resolve(strict=True) if args.root else None)
