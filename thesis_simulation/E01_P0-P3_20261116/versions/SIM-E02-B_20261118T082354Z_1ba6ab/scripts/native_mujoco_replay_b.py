"""Open a saved guarded SIM-E02-B frame in MuJoCo 3.2.3's native passive simulator UI."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import sys
import time

import numpy as np

DATA = Path("datasets/SIM_E02_B/physics_truth")
MODEL = Path("models/SIM_E02_B/carton_proxy/model.xml")
PRESETS = Path("configs/native_viewer_b_presets.json")
STATE_ARRAYS = ("qpos","qvel","ctrl","act","mocap_pos","mocap_quat","qacc_warmstart")
ENGINE = "3.2.3"


def file_sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda: src.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def check_hash(path, expected):
    if file_sha(path) != expected:
        raise ValueError("Sealed input differs from manifest: " + str(path))


def validate_args(a, r):
    if a.preset and (a.trial or a.step is not None):
        raise ValueError("Choose preset or an explicit trial and step")
    if not a.preset and (not a.trial or a.step is None):
        raise ValueError("A preset or --trial AND --step is required")
    presets = read(r/PRESETS)
    sel = presets["presets"][a.preset] if a.preset else {}
    trial, step = (sel["trial_id"], sel["physics_step"]) if a.preset else (a.trial, a.step)
    if not trial or not trial.replace("_", "").isalnum() or step < 0:
        raise ValueError("Incorrect trial or physics step")
    return presets, sel, trial, step


def vendor_path(root):
    vendor = root.parent.parent/"project/vendor"
    if sys.platform.startswith("linux") and (vendor/"mujoco-3.2.3").is_dir():
        sys.path[0:0]=[str(vendor/k) for k in ("pyopengl_3_1_7","mujoco-3.2.3")]


def load_state(root, name, step, core):
    trial = root/DATA/name
    source_index = trial/"sampled_steps.jsonl"
    bank = trial/"sample_states.npz"
    source_summary = trial/"summary.json"
    if not all(p.is_file() for p in (source_summary, bank, source_index)):
        raise ValueError("The requested exact source trial is absent")
    summary = read(source_summary)
    if summary["status"] != "complete_guarded_physics" or summary["failure"] is not None:
        raise ValueError("Only completed guarded source trials can be displayed")
    check_hash(trial/"sampled_steps.jsonl", summary["files"]["sampled_steps.jsonl"])
    check_hash(bank, summary["files"]["sample_states.npz"])
    check_hash(root/MODEL, summary["model_xml_sha256"])
    if core.get("trial_summaries", {}).get(name) is not None:
        check_hash(source_summary, core["trial_summaries"][name])
    with source_index.open(encoding="utf-8") as file:
        i, row = next((i, value) for i, value in enumerate(json.loads(l) for l in file) if value["step"]==step)
    with np.load(bank,allow_pickle=False) as archive:
        if float(archive["time"][i]) != row["timestamp_sim"] or row["frame_id"] != i:
            raise ValueError("The requested exact physical/camera position is not reproducible")
        state = {k:archive[k][i].copy() for k in STATE_ARRAYS}
    if not np.array_equal(state["qpos"], np.asarray(row["qpos"])) or not np.array_equal(state["qvel"], np.asarray(row["qvel"])):
        raise ValueError("Saved POSE and trajectory data differ")
    return row, state, {"model_sha256": summary["model_xml_sha256"], "trial_summary_sha256": file_sha(source_summary),
                        "source_frame_index_sha256": summary["files"]["sampled_steps.jsonl"],
                        "source_sample_bank_sha256": summary["files"]["sample_states.npz"]}


def restore(mj, model, data, row, state):
    for name, value in state.items():
        getattr(data,name)[:] = value
    data.time = row["timestamp_sim"]
    mj.mj_forward(model,data)
    if float(data.time) != row["timestamp_sim"] or not np.array_equal(data.qpos,state["qpos"]):
        raise ValueError("Display preparation changed the saved state")


def set_camera(viewer, mj, model, row, camera, a):
    with viewer.lock():
        display = viewer.opt
        display.geomgroup[4] = 1
        display.geomgroup[5] = 0
        display.skingroup[3] = 1
        display.flags[mj.mjtVisFlag.mjVIS_SKIN] = True
        if camera=="wrist":
            viewer.cam.type=mj.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid=model.camera("unknown_rgbd").id
        else:
            viewer.cam.type=mj.mjtCamera.mjCAMERA_FREE
            lookat = np.asarray(row["object_pose_gt"]["position_m"],dtype=float)
            lookat[2] += .032
            viewer.cam.lookat[:] = lookat
            viewer.cam.distance=a.distance
            viewer.cam.azimuth=a.azimuth
            viewer.cam.elevation=a.elevation
    viewer.sync()


def output_receipt(path, msg):
    payload=json.dumps(msg,ensure_ascii=False,indent=2)
    if path:
        with path.open("x",encoding="utf-8") as f:
            f.write(payload+"\n")
    print(payload,flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,default=Path("."))
    p.add_argument("--preset")
    p.add_argument("--trial")
    p.add_argument("--step",type=int)
    p.add_argument("--camera",choices=("free","wrist"))
    p.add_argument("--distance",type=float,default=.29)
    p.add_argument("--azimuth",type=float,default=128.)
    p.add_argument("--elevation",type=float,default=-26.)
    p.add_argument("--hold-s",type=float)
    p.add_argument("--receipt",type=Path)
    p.add_argument("--validate-only",action="store_true")
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    try:
        presets, sel, trial, step=validate_args(a,root)
        row, state, source_checks=load_state(root,trial,step,presets)
    except StopIteration:
        p.error("The given physics step is not in the recorded sample bank")
    vendor_path(root)
    import mujoco as mj
    if mj.__version__!=ENGINE:
        raise RuntimeError(f"Frozen MuJoCo {ENGINE} required, loaded {mj.__version__}")
    model=mj.MjModel.from_xml_path(str(root/MODEL))
    data=mj.MjData(model)
    appearance="original"
    condition=root/"configs/p2_formal_appearance.json"
    if condition.is_file():
        config=read(condition)
        if trial in config["formal_trial_groups"]:
            model.geom_rgba[model.geom(config["geom_name"]).id][:]=config["support_rgba"]
            appearance="assumed_matte_black_support"
    restore(mj,model,data,row,state)
    camera=a.camera or sel.get("camera","free")
    report={
        "scope":"native MuJoCo source replay only","native_os":platform.system(),"platform":platform.platform(),
        "mujoco_version":mj.__version__,"pid":os.getpid(),"preset":a.preset,"trial_id":trial,"physics_step":step,
        "frame_id":row["frame_id"],"timestamp_sim":row["timestamp_sim"],
        "left_contact_sim":row["left_contact_gt"],"right_contact_sim":row["right_contact_gt"],
        "camera":camera,"appearance":appearance,"original_model_source":str(MODEL),"source_checks":source_checks,
        "mujoco_forward_only":True,"mj_step_calls":0,"physical_device_started":False,
        "viewer_launched":not a.validate_only,
    }
    if a.validate_only:
        output_receipt(a.receipt,report)
        return
    import mujoco.viewer
    with mujoco.viewer.launch_passive(model,data,show_left_ui=True,show_right_ui=False) as view:
        set_camera(view,mj,model,row,camera,a)
        output_receipt(a.receipt,report)
        until=float("inf") if a.hold_s is None else time.monotonic()+a.hold_s
        try:
            while view.is_running() and time.monotonic()<until:
                # No physics is advanced; synchronization copies display-only settings.
                with view.lock():
                    if not np.array_equal(data.qpos,state["qpos"]) or data.time != row["timestamp_sim"]:
                        restore(mj,model,data,row,state)
                view.sync()
                time.sleep(.07)
        except KeyboardInterrupt:
            pass


if __name__=="__main__":
    main()
