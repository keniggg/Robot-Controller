"""Verify guarded SIM-E02-B physics archives and deterministic pilot reproductions."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from run_physics_b import DATA, DT, MODEL, STAGES, check_root, require
from physics_fov_checked import sha


RESULT = Path("results/SIM_E02_B")
NOMINAL_REPEAT = {
    "left_01":"p2_long_left", "right_01":"p2_long_right", "near_01":"p2_n00",
    "loss_right_01":"p_release", "view_a_01":"p_view_a", "view_clip_01":"p2_view_clip",
}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_jsonl(path):
    with path.open(encoding="utf-8") as stream:
        yield from (json.loads(x) for x in stream)


def normalized(path):
    digest=hashlib.sha256()
    for row in read_jsonl(path):
        row.pop("trial_id",None)
        digest.update(json.dumps(row,sort_keys=True,separators=(",",":"),ensure_ascii=False).encode("utf-8"))
    return digest.hexdigest()


def verify_trial(path, spec):
    receipt=read_json(path/"summary.json")
    config=read_json(path/"trial_config.json")
    status=receipt["status"]
    steps=receipt["actual_mj_step_count"]
    require(config["rng_seed"]==spec["rng_seed"] and receipt["trial_id"]==spec["trial_id"],"Trial identity mismatch")
    require(config["on_run_true_state_controlled"] is False and config["initial_arm_state_write_count"]==1,
            "Unexpected online ground truth or state write contract")
    if status=="recorded_preflight_failure":
        require(steps==0 and not read_json(path/"static_preflight.json")["passed"],"Missing preflight failure record")
        return dict(status=status,steps=steps,failure=receipt["failure"])
    for filename,digest in receipt["files"].items():
        require(sha(path/filename)==digest,f"Trial asset hash failed: {path/filename}")
    rows=list(read_jsonl(path/"steps.jsonl"))
    samples=list(read_jsonl(path/"sampled_steps.jsonl"))
    with np.load(path/"commands.npz",allow_pickle=False) as raw:
        cmd=raw["ctrl"]
        seg=raw["segments"]
        original_ids=raw["source_index"]
    require(steps+1==len(rows) and receipt["sampling_frames"]==len(samples),"Archive shape mismatch")
    require(status!="complete_guarded_physics" or steps==receipt["expected_mj_step_count"]==len(cmd),"Success lacks full advancement")
    require(len(cmd)<=6000 and hashlib.sha256(cmd.tobytes()).hexdigest()==config["command_sha256"],"Command bank digest mismatch")
    for i,row in enumerate(rows):
        require(row["trial_id"]==spec["trial_id"] and row["physics_step"]==row["step"]==i and
                math.isclose(row["timestamp_sim"],i*DT,rel_tol=0,abs_tol=1e-10),"Changed physical identity or time")
        if i:
            require(row["ctrl"]==cmd[i-1].tolist() and row["control_segment"]==str(seg[i-1]),"Stored control diverges from frozen plan")
            expect_source = None if int(original_ids[i-1]) < 0 else int(original_ids[i-1])
            require(row["source_control_index"]==expect_source,"Stored source command linkage mismatch")
        if status=="complete_guarded_physics":
            require(not row["unexpected_contacts"],"Succeeded despite collision guard evidence")
        require(row["slip_state_gt"]=="unknown" and row["slip_label_validity"] is False,"Invented slip label")
        for side,body in (("left","Link7"),("right","Link8")):
            pairs=row["contact_position_gt"][side]
            require(all({p["body1"],p["body2"]}=={body,"diagnostic_target"} for p in pairs),"Side binding mismatch")
            tol=row["contact_threshold_n"]
            force=sum(p["normal_force_n"] for p in pairs if p["distance_m"]<=0 and p["normal_force_n"]>tol)
            require(row[side+"_contact_force_gt"]==force and row[side+"_contact_gt"]==(force>tol),"Invalid force-derived side flag")
            require(all(p["normal_force_n"]==max(0,p["force_torque_contact_frame"][0]) for p in pairs),"Changed normal-force definition")
    regular=[]
    with np.load(path/"sample_states.npz",allow_pickle=False) as bank:
        require(len(bank["time"])==len(samples),"Render state bank length mismatch")
        for frame,s in enumerate(samples):
            i=s["physics_step"]
            row=rows[i]
            require(s["frame_id"]==frame and s["timestamp_sim"]==bank["time"][frame]==row["timestamp_sim"],
                    "Sample uses a mismatched physical clock")
            require(all(np.array_equal(bank[k][frame],row[k]) for k in ("qpos","qvel","ctrl")),"Bank/restoration state mismatch")
            if s["regular_sample"]:
                regular.append(i)
    expected_regular = [math.ceil(k/(DT*15)-1e-9) for k in range(len(regular))]
    require(regular==expected_regular,"Nonregular event frame entered 15 Hz slots")
    for e in receipt["events"]:
        i=e["physics_step"]
        if e["event"]=="contact_loss":
            require(i>0 and rows[i-1]["contact_state_gt"]!="none" and rows[i]["contact_state_gt"]=="none",
                    "Loss event lacks physical transition")
        if e["event"]=="contact_recovery":
            require(i>0 and rows[i-1]["contact_state_gt"]=="none" and rows[i]["contact_state_gt"]!="none",
                    "Recovery event lacks physical transition")
    return dict(status=status,steps=steps,regular_frames=len(regular),event_frames=len(samples)-len(regular),
                normalized_dense_trajectory_sha256=normalized(path/"steps.jsonl"),
                physical_condition_id=config["physical_condition_id"],
                source_paths={k:str((path/k)) for k in receipt["files"]})


def verify(root):
    conditions={}
    for phase in ("final","final_vision"):
        path=root/"configs"/f"p1_{phase}.json"
        require(sha(path)==path.with_suffix(".sha256").read_text().split()[0],"Changed frozen trial table")
        for spec in read_json(path)["trials"]:
            require(spec["trial_id"] not in conditions,"Duplicate formal trial")
            conditions[spec["trial_id"]]=spec
    outputs={k:verify_trial(root/DATA/"physics_truth"/k,spec) for k,spec in conditions.items()}
    successes=[t for t in outputs.values() if t["status"]=="complete_guarded_physics"]
    groups={t["physical_condition_id"] for t in successes}
    require(len(groups)==len(successes),"Duplicate physical recipes among successful formal trials")
    repeated={}
    for fresh, pilot in NOMINAL_REPEAT.items():
        old=root/RESULT/"physics_pilot"/pilot/"steps.jsonl"
        sha_old=normalized(old)
        current=outputs[fresh]["normalized_dense_trajectory_sha256"]
        require(sha_old==current,f"Deterministic reproduction mismatch {fresh} / {pilot}")
        repeated[fresh]=dict(pilot_trial=pilot,normalized_dense_trajectory_sha256=current)
    result=dict(status="PASS",trials=outputs,formal_count=len(conditions),guarded_successes=len(successes),
                distinct_formal_physical_conditions=len(groups),deterministic_reproduction_pairs=repeated,
                covered_mj_step_calls=sum(t["steps"] for t in outputs.values()),
                scope="comparison to pilot across realized full states; pilot repeats never separate formal sources",
                model_xml_sha256=sha(root/MODEL/"model.xml"))
    path=root/RESULT/"p1_verification.json"
    with path.open("x",encoding="utf-8") as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write("\n")
    print(json.dumps({k:result[k] for k in ("status","formal_count","guarded_successes","covered_mj_step_calls","deterministic_reproduction_pairs")},ensure_ascii=False))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    root=p.parse_args().root.resolve(strict=True)
    check_root(root)
    verify(root)
