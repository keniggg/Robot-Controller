#!/usr/bin/env python3
"""Audit exact integration-state repeatability and preserve nominal contact summaries."""
import argparse
from collections import Counter
import hashlib
from itertools import zip_longest
import json
from pathlib import Path
import numpy as np

def records(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)

def get_stats(x):
    return {"min":float(np.min(x)),"median":float(np.median(x)),"max":float(np.max(x))}

def filter_row(row):
    return {k:v for k,v in row.items() if k not in {"run_id","trial_id","timestamp_wall"}}

def exact_dense(a,b):
    equal=True
    count=0
    first_mismatch=None
    for x,y in zip_longest(records(a),records(b)):
        count += 1
        row_match=x is not None and y is not None and filter_row(x)==filter_row(y)
        if not row_match and first_mismatch is None:
            first_mismatch=count-1
        equal &= row_match
    return equal,count,first_mismatch

def summary_for(folder):
    out=json.loads((folder/"summary.json").read_text())
    rows=list(records(folder/"steps.jsonl"))
    expected=out["actual_mj_step_count"]+1
    if len(rows)!=expected or any(row["step"]!=i for i,row in enumerate(rows)):
        raise ValueError("dense steps do not match executed MuJoCo integration count")
    if not np.allclose([row["timestamp_sim"] for row in rows],np.arange(expected)*.002,rtol=0.,atol=1e-10):
        raise ValueError("dense simulated clock does not match 2 ms integration")
    hold=[row for row in rows if row["control_segment"]=="hold" and row["contact_state_gt"]=="bilateral"]
    q0=np.asarray(rows[0]["object_pose_gt"]["position_m"])
    out["audit"]=dict(dense_rows=expected,contact_counts=Counter(row["contact_state_gt"] for row in rows),
        gripper_opening_m=get_stats([row["gripper_opening_m"] for row in rows]),
        max_displacement_from_initial_m=float(max(np.linalg.norm(np.asarray(row["object_pose_gt"]["position_m"])-q0) for row in rows)),
        left_holding_force_n=None if not hold else get_stats([row["left_contact_force_gt"] for row in hold]),
        right_holding_force_n=None if not hold else get_stats([row["right_contact_force_gt"] for row in hold]),
        final_contact_state=rows[-1]["contact_state_gt"],final_object_pose_gt=rows[-1]["object_pose_gt"],
        final_gripper_opening_m=rows[-1]["gripper_opening_m"],all_slip_labels_unknown=all(
            row["slip_state_gt"]=="unknown" and not row["slip_label_validity"] for row in rows),
        physics_record_sha256={name:hashlib.sha256((folder/name).read_bytes()).hexdigest() for name in ("sample_states.npz","summary.json")})
    return out

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study-root", type=Path,required=True)
    args=parser.parse_args()
    root=args.study_root.resolve(strict=True)
    base=root/"datasets/SIM_E01/physics_truth"
    a,b=[base/k for k in ("nominal_01","nominal_02")]
    aa,bb=summary_for(a),summary_for(b)
    same,records_checked,mismatch=exact_dense(a/"steps.jsonl",b/"steps.jsonl")
    with np.load(a/"sample_states.npz",allow_pickle=False) as x,np.load(b/"sample_states.npz",allow_pickle=False) as y:
        checks={key:key in y.files and np.array_equal(x[key],y[key]) for key in x.files}
    samples_correct,frame_rows,frame_diff=exact_dense(a/"sampled_steps.jsonl",b/"sampled_steps.jsonl")
    passed=(same and all(checks.values()) and samples_correct and aa["events"]==bb["events"] and
            aa["model_xml_sha256"]==bb["model_xml_sha256"] and aa["phase_pass"]==bb["phase_pass"])
    record=dict(passed=passed,repeatability_is_simulation_determinism_not_independent_statistical_samples=True,
        schema="SIM_E01 exact nominal physical repeat audit",dense_records_compared=records_checked,
        dense_record_content_equal_except_trial_wall_identifiers=same,first_dense_mismatch=mismatch,
        sampled_records_compared=frame_rows,sampled_record_content_equal_except_trial_wall_identifiers=samples_correct,
        first_sampled_mismatch=frame_diff,sample_numeric_array_equality=checks,
        phase_event_equal=aa["events"]==bb["events"],trials=[aa,bb])
    out=root/"results/SIM_E01/contact/nominal_physics_repeat_audit.json"
    out.parent.mkdir(parents=True,exist_ok=True)
    with out.open("x") as f:
        json.dump(record,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")
    print(json.dumps({"passed":passed,"dense_records":records_checked,"frame_rows":frame_rows,
        "first_trial_hold_forces":{k:aa["audit"][k] for k in ("left_holding_force_n","right_holding_force_n","final_gripper_opening_m","max_displacement_from_initial_m")}},ensure_ascii=False))
    if not passed:
        raise SystemExit(1)

if __name__=="__main__":
    main()
