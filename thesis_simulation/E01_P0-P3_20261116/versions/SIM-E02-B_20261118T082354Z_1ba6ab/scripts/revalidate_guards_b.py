"""Verify preserved model mechanics, optical fields and raw numeric guards without stepping."""
import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np

from run_physics_b import BASE, DATA, MODEL, MODEL_SOURCE, check_root, load_model, require
from physics_fov_checked import sha
from verify_physics_b import read_json, read_jsonl


def object_up(q):
    w,x,y,z=q
    return np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])


def guard_report(root, trial, model, cfg):
    path=root/DATA/"physics_truth"/trial
    data=list(read_jsonl(path/"steps.jsonl"))
    summary=read_json(path/"summary.json")
    g=cfg["engineering_guards"]
    limits=np.asarray(model.jnt_range[:8])
    states=np.asarray([s["qpos"][:8] for s in data])
    error=max(float(np.max(limits[:,0]-states)),float(np.max(states-limits[:,1])))
    opening=np.asarray([s["gripper_opening_m"] for s in data])
    require(np.max(opening)<=g["opening_max_m"] and np.min(opening)>=-g["joint_limit_numeric_tolerance"] and
            error<=g["joint_limit_numeric_tolerance"],"Joint/opening guard violation")
    pos=np.asarray([s["object_pose_gt"]["position_m"] for s in data])
    up=np.asarray([object_up(s["object_pose_gt"]["quaternion_wxyz"]) for s in data])
    motion=float(np.max(np.linalg.norm(pos-pos[0],axis=1)))
    tilt=float(np.max(np.degrees(np.arccos(np.clip(up@up[0],-1.,1.)))))
    require(motion<=g["object_translation_budget_m"] and tilt<=g["object_tilt_budget_deg"],"Object-motion guard violation")
    require(all(not s["unexpected_contacts"] for s in data),"Unexpected penetration / collision archive")
    forbid=("observe","approach","pregrasp_dwell")
    require(all(s["contact_state_gt"]=="none" for s in data if s["control_segment"] in forbid),
            "Target contact before prescribed closure")
    pregrasp=[e for e in summary["events"] if e["event"]=="pregrasp_qualified"]
    evidence=None
    if pregrasp:
        require(len(pregrasp)==1,"Duplicate pregrasp confirmation")
        row=data[pregrasp[0]["physics_step"]]
        speed=float(np.max(np.abs(row["qvel"][:6])))
        pos_error=float(np.max(np.abs(np.asarray(row["qpos"][:6])-row["ctrl"][:6])))
        require(speed<=g["pregrasp_joint_speed_max_rad_s"] and pos_error<=g["pregrasp_joint_position_error_max_rad"],
                "Pregrasp settled guard violation")
        evidence=dict(max_joint_speed_rad_s=speed,max_position_error_rad=pos_error)
    else:
        require(all(s["control_segment"] not in ("close","reclose","hold","release","released") for s in data),
                "Contact trial missing settled pregrasp")
    return dict(rows_checked=len(data),max_joint_excess_rad_or_m=max(0.,error),max_physical_opening_m=float(np.max(opening)),
                max_object_translation_m=motion,max_object_tilt_deg=tilt,pregrasp=evidence)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    root=p.parse_args().root.resolve(strict=True)
    check_root(root)
    os.environ["MUJOCO_GL"]="disable"
    sys.path.insert(0,str(BASE/"project/vendor/mujoco-3.2.3"))
    import mujoco as mj
    require(mj.__version__=="3.2.3","Expected MuJoCo 3.2.3")
    model,cfg=load_model(root,mj)
    reference=mj.MjModel.from_xml_path(str(MODEL_SOURCE/"model.xml"))
    assert sha(root/MODEL/"model.xml")==sha(MODEL_SOURCE/"model.xml")
    fields=cfg["model_preservation"]["preserved_numeric_fields"]
    # The predecessor manifest includes its derived exclude signature; compiled model exposes exclude_signature.
    for field in fields:
        require(np.array_equal(getattr(model,field),getattr(reference,field)),f"Compiled model field changed {field}")
    numerical_gates=cfg["engineering_guards"]
    before=read_json(MODEL_SOURCE/"physics_config.json")["engineering_guards"]
    require(numerical_gates==before,"Numerical guard thresholds changed")
    parent=read_json(root/"results/SIM_E02_B/p1_verification.json")
    rows={id:guard_report(root,id,model,cfg) for id,v in parent["trials"].items()
          if v["status"]=="complete_guarded_physics"}
    output=dict(status="PASS",guard_thresholds=numerical_gates,numeric_model_fields_matched=fields,
                camera_pos_quat_same_exact=True,no_new_physics_steps=True,
                ignored_render_only_albedo_scope="This receipt covers dynamics and native optical fields, not render-only support color",
                revalidated_trials=rows,
                model_xml_sha256=sha(root/MODEL/"model.xml"),
                guard_script_sha256=sha(root/"scripts/physics_fov_checked.py"))
    dest=root/"results/SIM_E02_B/p1_guard_revalidation.json"
    with dest.open("x",encoding="utf-8") as f:
        json.dump(output,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")
    print("Guard revalidation PASS",len(rows),sum(m["rows_checked"] for m in rows.values()),"dense rows")


if __name__=="__main__":
    main()
