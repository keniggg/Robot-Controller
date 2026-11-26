"""Summarize actual guarded SIM-E02-B contact transitions and data coverage."""
import argparse
import collections
import json
from pathlib import Path

from run_physics_b import DATA, DT, check_root, require

RESULT=Path("results/SIM_E02_B")


def rows(path):
    return [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]


def summarize(root, phase):
    source=root/(DATA/"physics_truth" if phase.startswith("final") else RESULT/"physics_pilot")
    out={}
    for f in sorted(source.glob("*/summary.json")):
        trial=f.parent.name
        s=json.loads(f.read_text(encoding="utf-8"))
        meta=json.loads((f.parent/"trial_config.json").read_text(encoding="utf-8"))
        if phase=="refine" and not trial.startswith("p2_") or phase=="pilot" and trial.startswith("p2_"):
            continue
        if phase=="final" and meta["profile"] != "contact":
            continue
        if phase=="final_vision" and meta["profile"] not in ("contact_view","observation"):
            continue
        if not s["actual_mj_step_count"]:
            out[trial]=s
            continue
        seq=rows(f.parent/"steps.jsonl")
        camera=rows(f.parent/"sampled_steps.jsonl")
        require(s["actual_mj_step_count"]+1==len(seq) and len(camera)==s["sampling_frames"],"Summary sizes differ")
        require([r["physics_step"] for r in seq]==list(range(len(seq))),"Physical continuity")
        counts=collections.Counter(r["contact_state_gt"] for r in seq)
        require(dict(counts)==s["physical_contact_state_counts"],"Summary state counts differ from dense data")
        events={k:[e for e in s["events"] if e["event"]==k] for k in
                ("left_first_contact","right_first_contact","bilateral_first_contact","contact_loss","contact_recovery",
                 "bilateral_hold_confirmed","pregrasp_qualified")}
        for key,items in events.items():
            for e in items:
                t=seq[e["physics_step"]]
                require(t["timestamp_sim"]==e["timestamp_sim"] and t["contact_state_gt"]==e["contact_state_gt"],"Event/source mismatch")
        singles={}
        unique_pairs=[r for r in camera if r["regular_sample"]]
        tactile=seq[::5]
        for key in ("none","left_only","right_only","bilateral"):
            runs=[x for x in s["state_runs"] if x["contact_state_gt"]==key]
            singles[key]=dict(physical_samples=counts[key],physical_sample_count_seconds=counts[key]*DT,
                              max_contiguous_span_s=max((x["steps"]*DT for x in runs),default=0.),
                              regular15hz_samples=sum(x["contact_state_gt"]==key for x in unique_pairs),
                              potential100hz_samples=sum(x["contact_state_gt"]==key for x in tactile),
                              intervals=runs)
        l=s.get("first_left_contact_step")
        r=s.get("first_right_contact_step")
        gap=None if l is None or r is None else round((r-l)*DT,12)
        order=("none_or_one_side_never" if gap is None else "near_simultaneous" if abs(gap)<=.02 else
               "left_first" if gap>0 else "right_first")
        per_evt={}
        for event in ("contact_loss","contact_recovery"):
            for idx, e in enumerate(events[event]):
                record=seq[e["physics_step"]]
                per_evt[f"{event}_{idx}"]={k:record[k] for k in ("physics_step","timestamp_sim","gripper_opening_m",
                     "gripper_command","left_contact_force_gt","right_contact_force_gt","object_position_in_grasp_reference_gt_m",
                     "object_velocity_gt","robot_joint_state")}
        out[trial]=dict(status=s["status"],failure=s["failure"],actual_mj_step_count=s["actual_mj_step_count"],
                        physical_condition_id=s["physical_condition_id"],condition_id=s["condition_id"],
                        signed_right_minus_left_s=gap,contact_order=order,events=events,physical_state_coverage=singles,
                        peak_object_motion_from_initial_m=max(sum((a-b)**2 for a,b in zip(
                             t["object_pose_gt"]["position_m"],seq[0]["object_pose_gt"]["position_m"]))**.5 for t in seq),
                        peak_contact_l_N=max(r["left_contact_force_gt"] for r in seq),
                        peak_contact_r_N=max(r["right_contact_force_gt"] for r in seq),
                        max_bilateral_hold_s=s["max_bilateral_hold_s"],initial_conditions=meta,
                        loss_recovery_evidence=per_evt)
    return out


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--phase",required=True,choices=("pilot","refine","final","final_vision"))
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    check_root(root)
    output=summarize(root,a.phase)
    file=root/RESULT/f"p1_{a.phase}_coverage.json"
    with file.open("x",encoding="utf-8") as stream:
        json.dump(output,stream,ensure_ascii=False,allow_nan=False,indent=2)
        stream.write("\n")
    for trial,x in output.items():
        y=x.get("physical_state_coverage",{})
        print(trial,x["status"],x.get("contact_order"),x.get("signed_right_minus_left_s"),
              [(k,y[k]["max_contiguous_span_s"],y[k]["regular15hz_samples"]) for k in y if "only" in k],
              list(x.get("loss_recovery_evidence",{})),x.get("failure"))
