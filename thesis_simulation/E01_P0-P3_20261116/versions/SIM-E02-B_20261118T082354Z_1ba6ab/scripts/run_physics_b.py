"""Bounded, guarded SIM-E02-B MuJoCo trials from the exact frozen SIM-E01 rig."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import numpy as np

import physics_fov_checked as legacy


BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
SOURCE = BASE/"versions/SIM-E01-01_20261118T043732Z_87707d"
MODEL_SOURCE = SOURCE/"models/SIM_E01/carton_nominal"
MODEL = Path("models/SIM_E02_B/carton_proxy")
DATA = Path("datasets/SIM_E02_B")
DT = .002
FPS = 15
MAX_STEPS = 6000
STAGES = legacy.STATE_ARRAYS
RUN_ID = "SIM_E02_B"


def now():
    return datetime.now(timezone.utc).isoformat()


def require(test, description):
    if not test:
        raise ValueError(description)


def sha_bytes(data):
    return hashlib.sha256(data).hexdigest()


def read_source_arm(index):
    with (SOURCE/"datasets/SIM_E01/physics_truth/nominal_01/steps.jsonl").open(encoding="utf-8") as stream:
        for i, line in enumerate(stream):
            if i == index:
                row = json.loads(line)
                require(row["step"] == index and row["contact_state_gt"] == "none", "Arm source must be a frozen pre-contact row")
                return np.asarray(row["qpos"][:8])
    raise ValueError(f"Missing source arm snapshot at step {index}")


def load_model(root, mj):
    cfg = legacy.read(root/MODEL/"physics_config.json")
    for name, digest in cfg["asset_sha256"].items():
        out = root/MODEL/Path(name).relative_to("models/SIM_E01/carton_nominal")
        require(legacy.sha(out) == digest, f"Changed frozen rig asset {out}")
    model = mj.MjModel.from_xml_path(str(root/MODEL/"model.xml"))
    require(model.opt.timestep == DT, "Changed rig timestep")
    return model, cfg


def initial_state(root, spec):
    with np.load(root/MODEL/"static_initial.npz",allow_pickle=False) as raw:
        start = {k:raw[k].copy() for k in raw.files}
    start["time"] = np.asarray(0.)
    start["qvel"][:] = 0.
    start["qacc_warmstart"][:] = 0.
    if spec["profile"] in ("observation","contact_view"):
        start["qpos"][:6] = spec["arm_initial_rad"]
        start["qpos"][6:8] = [-.025,.025]
        start["qpos"][8:11] = spec["object_initial_xyz_m"]
        start["qpos"][11:15] = spec["object_initial_quat_wxyz"]
        start["ctrl"][:] = start["qpos"][:8]
    else:
        i = spec["approach_source_start_index"]
        start["qpos"][:8] = read_source_arm(i)
        start["qpos"][8:11] += spec["object_offset_xyz_m"]
        theta = math.radians(spec["object_yaw_delta_deg"])/2
        a,b,c,d = start["qpos"][11:15]
        start["qpos"][11:15] = [a*math.cos(theta)-d*math.sin(theta), b*math.cos(theta)-c*math.sin(theta),
                                c*math.cos(theta)+b*math.sin(theta), d*math.cos(theta)+a*math.sin(theta)]
    require(np.isclose(np.linalg.norm(start["qpos"][11:15]),1,atol=1e-10), "Bad initial object orientation")
    return start


def build_controls(root, spec):
    with np.load(root/MODEL/"frozen_controls.npz",allow_pickle=False) as raw:
        source = raw["ctrl"].copy()
    rows, modes, indices = [], [], []
    def add(name, block, source_indices=None):
        rows.extend(block)
        modes.extend([name]*len(block))
        indices.extend([-1]*len(block) if source_indices is None else source_indices)
    def constant(mode, row, n):
        add(mode, np.repeat(row[None,:],n,axis=0))
    def gap_move(mode, row, from_gap, to_gap, speed):
        n = int(math.ceil(abs(to_gap-from_gap)/speed/DT))
        gaps = np.linspace(from_gap,to_gap,n+1)[1:]
        block = np.repeat(row[None,:],n,axis=0)
        block[:,6],block[:,7] = -gaps/2,gaps/2
        add(mode,block)
        return block[-1]
    def arm_move(previous, target, n):
        s = np.linspace(0.,1.,n+1)[1:]
        p = 10*s**3 - 15*s**4 + 6*s**5
        block = previous[None,:]+p[:,None]*(target-previous)[None,:]
        require(float(np.max(np.abs(np.diff(np.r_[previous[None,:],block],axis=0))))/DT <= .5,
                "Observation/approach exceeds 0.5 rad/s frozen command speed envelope")
        add("approach",block)
    if spec["profile"] in ("observation","contact_view"):
        q0 = np.asarray(spec["arm_initial_rad"])
        previous = np.r_[q0,-.025,.025]
        constant("observe",previous,spec["observe_steps"])
        for waypoint in spec["waypoints"]:
            target = np.r_[q0+np.asarray(waypoint["delta_rad"]),-.025,.025]
            arm_move(previous,target,waypoint["steps"])
            constant("observe",target,waypoint["hold_steps"])
            previous = target
        if spec["profile"]=="contact_view":
            high = np.r_[spec["approach_arm_high_rad"],-.025,.025]
            grasp = np.r_[spec["approach_arm_grasp_rad"],-.025,.025]
            arm_move(previous,high,spec["approach_high_steps"])
            arm_move(high,grasp,spec["approach_descent_steps"])
            constant("pregrasp_dwell",grasp,spec["pregrasp_dwell_steps"])
            final = gap_move("close",grasp,.05,.01956,spec["close_speed_m_s"])
            constant("hold",final,spec["hold_steps"])
    else:
        i = spec["approach_source_start_index"]
        require(7000 <= i < 8100, "Pre-contact source index outside prespecified range")
        end = 9030
        constant("observe",source[i],spec["observe_steps"])
        add("approach",source[i:end],np.arange(i,end))
        constant("pregrasp_dwell",source[end-1],spec["pregrasp_dwell_steps"])
        close = source[9230:9746]
        opening0 = float(close[0,7]-close[0,6])
        final0 = float(close[-1,7]-close[-1,6])
        require(abs(opening0-.05) < 1e-10 and abs(final0-.01956) < 1e-10, "E01 closure anchors changed")
        if spec["close_profile"] == "frozen":
            add("close",close,np.arange(9230,9746))
            end_close = close[-1]
        else:
            end_close = gap_move("close",close[0],opening0,final0,spec["close_speed_m_s"])
        constant("hold",end_close,spec["hold_steps"])
        release = spec.get("release")
        if release:
            released = gap_move("release",end_close,final0,release["open_gap_m"],release["open_speed_m_s"])
            constant("released",released,release["dwell_steps"])
            reclosed = gap_move("reclose",released,release["open_gap_m"],final0,release["close_speed_m_s"])
            constant("hold",reclosed,release["post_hold_steps"])
    require(0 < len(rows) <= MAX_STEPS,"Physical run exceeds bounded budget")
    return np.asarray(rows), np.asarray(modes), np.asarray(indices)


class Events:
    def __init__(self, need_hold_steps):
        self.events = []
        self.first = {}
        self.phase = "S0"
        self.previous_segment = None
        self.previous_state = None
        self.state_first = 0
        self.state_runs = []
        self.hold_steps = 0
        self.max_hold_steps = 0
        self.need_hold_steps = need_hold_steps
        self.qualified = False
        self.seen_bilateral = False
        self.loss_pending = False

    def add(self,e,step,t,segment,contact):
        event = dict(event=e,physics_step=step,timestamp_sim=t,control_segment=segment,contact_state_gt=contact["contact_state_gt"],
                     left_contact_force_gt=contact["left_contact_force_gt"],right_contact_force_gt=contact["right_contact_force_gt"])
        self.events.append(event)
        return e

    def close_state(self, next_step):
        if self.previous_state is not None:
            self.state_runs.append(dict(contact_state_gt=self.previous_state,start_step=self.state_first,
                                        end_step=next_step-1,steps=next_step-self.state_first))

    def update(self,step,t,segment,c):
        names = []
        def mark(e):
            names.append(self.add(e,step,t,segment,c))
        state = c["contact_state_gt"]
        if self.previous_segment != segment:
            mark("segment_"+segment)
            if self.phase=="S0" and segment=="approach":
                self.phase="S1"
            if segment=="pregrasp_dwell":
                self.phase="S2"
        if self.previous_state != state:
            self.close_state(step)
            self.state_first = step
            mark("state_"+state)
        for side in ("left","right"):
            if c[side+"_contact_gt"] and side not in self.first:
                self.first[side] = step
                mark(side+"_first_contact")
        if self.qualified and self.phase in ("S0","S1","S2") and state != "none":
            self.phase="S3"
            mark("S3")
        if state=="bilateral" and not self.seen_bilateral:
            self.seen_bilateral=True
            mark("bilateral_first_contact")
        if self.seen_bilateral and state=="none" and self.previous_state not in (None,"none") and segment in ("release","released"):
            self.loss_pending=True
            mark("contact_loss")
        if self.loss_pending and state!="none" and self.previous_state=="none" and segment in ("reclose","hold"):
            self.loss_pending=False
            mark("contact_recovery")
        if segment=="hold" and state=="bilateral" and self.qualified:
            self.hold_steps += 1
            self.max_hold_steps = max(self.hold_steps,self.max_hold_steps)
            if self.hold_steps==1:
                self.phase="S4"
                mark("bilateral_hold_started")
            if self.hold_steps==self.need_hold_steps:
                mark("bilateral_hold_confirmed")
        else:
            self.hold_steps=0
            if self.phase=="S4":
                self.phase="S3"
        self.previous_state = state
        self.previous_segment = segment
        return names


def run(root, mj, spec, pilot):
    trial = spec["trial_id"]
    require(re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,60}",trial) is not None,"Invalid bounded trial ID")
    model, cfg = load_model(root,mj)
    data = mj.MjData(model)
    start = initial_state(root,spec)
    commands,modes,source = build_controls(root,spec)
    start["ctrl"][:] = commands[0]
    stamp = sha_bytes(commands.tobytes()+start["qpos"].tobytes()+modes.tobytes())
    prefix = Path("results/SIM_E02_B/physics_pilot") if pilot else DATA/"physics_truth"
    path = root/prefix/trial
    path.mkdir(parents=True, exist_ok=False)
    legacy.save(path/"trial_config.json",dict(**spec,physical_condition_id=stamp,run_id=RUN_ID,
        model_path=str(MODEL/"model.xml"),model_sha256=legacy.sha(root/MODEL/"model.xml"),dt_s=DT,
        physics_driver_sha256=legacy.sha(Path(__file__)),
        nominal_camera_fps=FPS,pilot=pilot,seed_used_for_random_draws=False,
        initial_qpos=start["qpos"].tolist(),initial_qvel=start["qvel"].tolist(),
        expected_mj_step_count=len(commands),command_sha256=sha_bytes(commands.tobytes()),
        guarded_physics_truth_scope="MuJoCo numeric force; assumed single CARTON_REAL_001 nominal proxy",
        on_run_true_state_controlled=False,initial_arm_state_write_count=1,
        control_order="offline predetermined position commands, guard can stop but never changes future commands"))
    np.savez_compressed(path/"initial_state.npz",**start)
    np.savez_compressed(path/"commands.npz",ctrl=commands,segments=modes,source_index=source)
    try:
        preflight = legacy.static_preflight(mj,model,data,start,commands,modes)
    except ValueError as exc:
        preflight = {"passed": False, "reason": str(exc), "mj_step_calls": 0}
    legacy.save(path/"static_preflight.json",preflight)
    summary = dict(trial_id=trial,run_id=RUN_ID,condition_id=spec["condition_id"],physical_condition_id=stamp,
                   pilot=pilot,object_id="CARTON_REAL_001",rng_seed=spec["rng_seed"],dt_s=DT,camera_fps=FPS,
                   expected_mj_step_count=len(commands),model_xml_sha256=legacy.sha(root/MODEL/"model.xml"))
    if not preflight["passed"]:
        summary.update(status="recorded_preflight_failure",failure={"type":"preflight_guards_failed"},
                       actual_mj_step_count=0,events=[])
        legacy.save(path/"summary.json",summary)
        print(json.dumps(summary,ensure_ascii=False),flush=True)
        return summary
    legacy.set_initial(mj,model,data,start)
    target = data.body("diagnostic_target")
    origin = target.xpos.copy()
    up = target.xmat.reshape(3,3)[:,2].copy()
    warnings = [int(w.number) for w in data.warning]
    guards=cfg["engineering_guards"]
    contacts = legacy.Contacts(mj,model,guards["normal_force_positive_n"])
    events = Events(round(guards["persistent_bilateral_min_s"]/DT))
    prev = 0
    next_regular = 0
    sample_step = -1
    sample_arrays = {k:[] for k in ("time",*STAGES)}
    counts = Counter()
    failure = None
    tick = time.monotonic()
    with (path/"steps.jsonl").open("x",encoding="utf-8") as physic, (path/"sampled_steps.jsonl").open("x",encoding="utf-8") as frames:
        def capture(truth,msg,regular):
            nonlocal sample_step
            legacy.line(frames,dict(truth,frame_id=len(sample_arrays["time"]),timestamp_wall=now(),regular_sample=regular,events=msg))
            sample_step = truth["physics_step"]
            sample_arrays["time"].append(float(data.time))
            for name in STAGES:
                sample_arrays[name].append(getattr(data,name).copy())
        for step in range(len(commands)+1):
            if step:
                data.ctrl[:] = commands[step-1]
                mj.mj_step(model,data)
                warm = data.qacc_warmstart.copy()
                mj.mj_forward(model,data)
                data.qacc_warmstart[:] = warm
            segment = modes[max(step-1,0)].item()
            c = contacts.compute(data)
            failure = legacy.guard(data,model,cfg,origin,up,c,segment,warnings)
            msg = events.update(step,float(data.time),segment,c)
            if not failure and segment == "pregrasp_dwell" and step < len(modes) and modes[step] == "close":
                speed = float(np.max(np.abs(data.qvel[:6])))
                error = float(np.max(np.abs(data.qpos[:6]-data.ctrl[:6])))
                if speed <= guards["pregrasp_joint_speed_max_rad_s"] and error <= guards["pregrasp_joint_position_error_max_rad"]:
                    events.qualified = True
                    msg.append(events.add("pregrasp_qualified",step,float(data.time),segment,c))
                else:
                    failure=dict(type="pregrasp_not_settled",max_joint_speed_rad_s=speed,max_tracking_error_rad=error)
            if failure:
                failure.update(physics_step=step,timestamp_sim=float(data.time))
                msg.append(events.add("failure",step,float(data.time),segment,c))
            truth = legacy.physics_truth(mj,model,data,step,events.phase,segment,int(source[step-1]) if step else -1,c,RUN_ID,trial)
            truth["physics_step"] = step
            truth["bilateral_hold_component_gt"] = events.hold_steps >= events.need_hold_steps
            legacy.line(physic,truth)
            counts[c["contact_state_gt"]] += 1
            regular = step*FPS >= next_regular/DT-1e-7
            if regular:
                next_regular += 1
            if regular or msg:
                capture(truth,msg,regular)
            prev = step
            if failure:
                break
        if sample_step != prev:
            capture(truth,["final"],False)
    events.close_state(prev+1)
    np.savez_compressed(path/"sample_states.npz",**{k:np.asarray(v) for k,v in sample_arrays.items()})
    summary.update(status="complete_guarded_physics" if not failure else "recorded_guard_failure",failure=failure,
                   actual_mj_step_count=prev,dense_full_truth_rows=prev+1,regular_sampling_frames=next_regular,
                   sampling_frames=len(sample_arrays["time"]),events=events.events,
                   first_left_contact_step=events.first.get("left"),first_right_contact_step=events.first.get("right"),
                   max_bilateral_hold_s=events.max_hold_steps*DT,physical_contact_state_counts=dict(counts),
                   state_runs=events.state_runs,wall_s=time.monotonic()-tick,
                   pregrasp_qualified=events.qualified,rig_and_guards_unchanged=True,
                   files={name:legacy.sha(path/name) for name in ("commands.npz","initial_state.npz","steps.jsonl",
                      "sampled_steps.jsonl","sample_states.npz","trial_config.json","static_preflight.json")})
    legacy.save(path/"summary.json",summary)
    print(json.dumps(summary,ensure_ascii=False),flush=True)
    return summary


def check_root(root):
    require(root.parent==BASE/"versions" and root.name.startswith("SIM-E02-B_"),"Expected assigned isolated SSD version")
    mount=subprocess.check_output(["findmnt","-n","-o","UUID,FSTYPE,OPTIONS","-T",str(root)],cwd=str(root/"logs"),text=True).split()
    require(mount[:2]==["32eb02e3-31f1-42c4-9b1a-6af81f5751e3","ext4"] and "rw" in mount[2].split(","),
            "Wrong mount or read-only SSD")
    for directory in ("models","results","datasets","logs","configs"):
        p=root/directory
        require(not p.is_symlink() and p.resolve().parent==root,"Parent directory escapes assigned release")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--config",type=Path,required=True)
    parser.add_argument("--trial",required=True)
    parser.add_argument("--pilot",action="store_true")
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    check_root(root)
    config=args.config.resolve(strict=True)
    require(root/"configs" in config.parents,"Config must be enclosed by assigned isolated root")
    receipt = config.with_suffix(".sha256").read_text().split()[0]
    require(receipt==legacy.sha(config),"Frozen protocol digest mismatch")
    protocol=legacy.read(config)
    require(protocol["pilot"]==args.pilot,"Protocol phase mismatch")
    trials=[s for s in protocol["trials"] if s["trial_id"]==args.trial]
    require(len(trials)==1,"Requested trial must be declared exactly once")
    os.environ["MUJOCO_GL"]="disable"
    sys.path.insert(0,str(BASE/"project/vendor/mujoco-3.2.3"))
    import mujoco as mj
    require(mj.__version__=="3.2.3","Frozen MuJoCo 3.2.3 required")
    run(root,mj,trials[0],args.pilot)


if __name__=="__main__":
    main()
