"""Build assumed two-side tactile responses and a causal, isolated model input."""

import argparse
from bisect import bisect_right
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import re


TRIALS = ("nominal_01", "nominal_02")
CONDITIONS = ("nominal", "ref_low", "ref_high", "delay30", "drop_burst")
SIDES = ("left", "right")
JOINTS = tuple(f"Joint{i}" for i in range(1, 7)) + ("left_finger", "right_finger")
DETECTIONS = {"detected", "no_detection", "not_scheduled", "inference_error"}
TRACKS = {"observed", "coasting", "lost"}
RGBD_PATHS = {
    "rgb_path": ("raw_rgb", ".png"),
    "depth_path": ("raw_depth", ".npy"),
    "depth_support_mask": ("depth_support", ".npy"),
    "yolo_predicted_mask": ("yolo_predictions", ".npy"),
}
CAMERA_FIELDS = ("fx", "fy", "cx", "cy", "width", "height", "depth_unit")
QUALITY_FIELDS = (
    "observation_available", "new_sample", "sample_age", "missing", "missing_reason",
    "saturation", "sensor_valid", "mapping_valid", "calibration_valid",
    "physical_channel_mapping_valid",
)


def file_sha(path):
    d = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 ** 2), b""):
            d.update(chunk)
    return d.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def write(path, data, lines=False):
    with path.open("x", encoding="utf-8") as stream:
        if lines:
            for row in data:
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
        else:
            json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write("\n")


def need(test, message):
    if not test:
        raise ValueError(message)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_config(c, prior):
    need(c["schema_version"] == 1, "Expected abstract tactile schema version 1")
    dt, ticks, max_age = (c[k] for k in ("physics_dt_s", "sample_every_steps", "max_sample_age_s"))
    prior_cfg = read(prior/"models/SIM_E01/carton_nominal/physics_config.json")
    need(finite(dt) and dt > 0 and dt == prior_cfg["dt_s"], "Configuration dt does not match SIM-E01")
    need(type(ticks) is int and ticks > 0, "Sample cadence must be positive integer steps")
    need(finite(max_age) and max_age >= 0, "Maximum sample age must be finite and nonnegative")
    need(c["baseline_relative_response"] == 0, "Declared response model requires zero baseline")
    need(set(c["conditions"]) == set(CONDITIONS), "Unexpected conditions")
    for name, param in c["conditions"].items():
        need(set(param) == {"reference_force_N", "delay_steps", "dropping"}, f"Invalid fields in {name}")
        need(finite(param["reference_force_N"]) and param["reference_force_N"] > 0, f"Invalid reference for {name}")
        need(type(param["delay_steps"]) is int and param["delay_steps"] >= 0, f"Invalid delay for {name}")
        drop = param["dropping"]
        if drop is not None:
            need(set(drop) == {"period_ticks", "start_tick_mod", "end_tick_mod_inclusive"}, f"Invalid drop rule for {name}")
            a,b,n = (drop[k] for k in ("start_tick_mod", "end_tick_mod_inclusive", "period_ticks"))
            need(all(type(x) is int for x in (a,b,n)) and 0 <= a <= b < n, f"Invalid drop residues {name}")
    return dt, ticks, max_age


def quality(available, new, age, missing_reason):
    return dict(observation_available=available, new_sample=new, sample_age=age, missing=not available,
                missing_reason=missing_reason, saturation=False if available else None, sensor_valid=available,
                mapping_valid=True, calibration_valid=False, physical_channel_mapping_valid=False)


def descriptor(left=None, right=None, source=None, quality_vec=None):
    return dict(source_type="abstract_simulation", measurement_unit="dimensionless relative response",
                channel_count=2, channel_order=["virtual_tactile_left", "virtual_tactile_right"],
                channel_mapping_status="abstract_left_right_only", physical_layout_status="unresolved",
                calibration_status="unavailable", time_domain="frozen_simulation_clock",
                valid_mask=[left is not None, right is not None],
                virtual_tactile_left=left, virtual_tactile_right=right,
                source_step=source["physics_step"] if source else None,
                source_timestamp_sim=source["timestamp_sim"] if source else None,
                delivery_step=source["delivery_step"] if source else None,
                delivery_timestamp_sim=source["delivery_timestamp_sim"] if source else None,
                quality=quality_vec)


def physical_forces(row):
    values = [row.get(side+"_contact_force_gt") for side in SIDES]
    return values if all(finite(f) and f >= 0 for f in values) else None


def sample(dense, config, spec):
    cadence = config["sample_every_steps"]
    reference = spec["reference_force_N"]
    delay = spec["delay_steps"]
    clock = [row["timestamp_sim"] for row in dense]
    attempts, delivered = [], []
    for step in range(0, len(dense), cadence):
        row = dense[step]
        tick = step // cadence
        due = step + delay
        drop = spec["dropping"]
        is_drop = drop and drop["start_tick_mod"] <= tick % drop["period_ticks"] <= drop["end_tick_mod_inclusive"]
        force = physical_forces(row)
        if is_drop:
            state = "dropped_assumed"
        elif force is None:
            state = "invalid_input"
        elif due >= len(dense):
            state = "delivery_after_recording"
        else:
            state = "delivered"
        attempt = dict(run_id=row["run_id"], trial_id=row["trial_id"], tactile_tick=tick, physics_step=step,
                       timestamp_sim=clock[step], delivery_step=due if due < len(dense) else None,
                       delivery_timestamp_sim=clock[due] if due < len(dense) else None, attempt_status=state)
        attempts.append(attempt)
        if state == "delivered":
            left, right = (f/(f+reference) for f in force)
            need(0 <= left < 1 and 0 <= right < 1, "Abstract response outside [0, 1)")
            age = round(delay * config["physics_dt_s"], 12)
            delivered.append({**attempt, "tactile_observation":descriptor(left, right, attempt, quality(True,True,age,None))})
    return attempts, delivered


def safe_asset(prior, trial, key, path):
    need(isinstance(path,str), f"Invalid {key} reference")
    folder, ext = RGBD_PATHS[key]
    relative = Path(path)
    base = Path("datasets/SIM_E01")/folder/trial
    need(not relative.is_absolute() and ".." not in relative.parts, f"Unsafe {key} reference")
    need(tuple(relative.parts[:len(base.parts)])==base.parts, f"Non-observation asset path {key}: {path}")
    need(relative.suffix == ext, f"Unexpected asset type {key}")
    if key == "depth_support_mask":
        need(relative == base/"support.npy", f"Invalid depth support reference {path}")
    elif key in ("rgb_path","depth_path"):
        need(relative.parent == base and re.fullmatch(r"\d{6}",relative.stem), f"Invalid sampled asset name {path}")
    target=(prior/relative).resolve(strict=True)
    need((prior/base) in target.parents and target.is_file(), f"Asset escaped approved observation source: {path}")
    return target


def public_robot(row):
    v = row["robot_state"]
    joints = {k:v["robot_joint_state"][k] for k in JOINTS}
    ee = {k:v["robot_ee_pose"][k] for k in ("position_m","quaternion_wxyz","frame")}
    return dict(robot_joint_state=joints, robot_ee_pose=ee,
                gripper_opening=v["gripper_opening"], gripper_command=list(v["gripper_command"]))


def public_visual(row, prior):
    v = row["visual_observation"]
    det = v["yolo_detection_status"]
    track = v["tracking_status"]
    mask = v["yolo_predicted_mask"]
    detection_valid = det == "detected" and mask is not None
    need(det in DETECTIONS and track in TRACKS, "Unrecognized visual quality status")
    for key in RGBD_PATHS:
        value = v.get(key)
        if value is not None:
            safe_asset(prior,row["trial_id"],key,value)
    if not detection_valid:
        need(v["predicted_bbox"] is None and mask is None, "Invalid target values present without visual measurement")
    if track == "lost":
        need(v["track_id"] is None and v["observation_age"] is None and v["tracking_confidence"] is None,
             "Stale target state leaked into lost observation")
    return {**{k:v[k] for k in RGBD_PATHS}, "camera_intrinsics":{k:v["camera_intrinsics"][k] for k in CAMERA_FIELDS},
            "rgbd_available":True,"target_observation_available":detection_valid,
            "yolo_detection_status":det,"predicted_bbox":v["predicted_bbox"],
            "tracking_status":track,"tracking_confidence":v["tracking_confidence"],
            "visual_observation_age":v["observation_age"]}


def standard_frame(frame):
    return {key:frame[key] for key in ("run_id","trial_id","frame_id","physics_step","timestamp_sim","regular_sample")}


def align(frames, delivered, config):
    dt, max_age = config["physics_dt_s"], config["max_sample_age_s"]
    time_index = [x["delivery_step"] for x in delivered]
    output = []
    previous = None
    for frame in frames:
        step = frame["physics_step"]
        idx = bisect_right(time_index, step) - 1
        most_recent = delivered[idx] if idx>=0 else None
        age = round((step-most_recent["physics_step"])*dt, 12) if most_recent else None
        current = most_recent if most_recent is not None and age <= max_age else None
        new = current is not None and current["physics_step"] != previous
        missing_reason = None if current else ("stale" if most_recent else "no_prior_delivery")
        if current:
            need(current["physics_step"]<=current["delivery_step"]<=step, "Future tactile delivery")
            payload = current["tactile_observation"]
            tact = descriptor(payload["virtual_tactile_left"],payload["virtual_tactile_right"],current,quality(True,new,age,None))
            previous = current["physics_step"]
        else:
            # Keep expired provenance/age to explain rejection, never emit expired values.
            tact = descriptor(source=most_recent,quality_vec=quality(False,False,age,missing_reason))
            previous = None
        output.append({**standard_frame(frame), "robot_state":frame["robot_state"],
                       "sensor_observation":{"visual_observation":frame["visual_observation"],"tactile_observation":tact}})
    return output


def model_record(aligned, slot):
    sensors=aligned["sensor_observation"]
    v, t=sensors["visual_observation"],sensors["tactile_observation"]
    return dict(slot=slot, robot_state=aligned["robot_state"], sensor_observation={
        "visual_observation":v,
        "tactile_observation":dict(virtual_tactile_left=t["virtual_tactile_left"],virtual_tactile_right=t["virtual_tactile_right"],
                                  valid_mask=t["valid_mask"],quality=t["quality"]),
    })


def exact(x, keys):
    need(isinstance(x,dict) and set(x)==set(keys),f"Record contains unexpected or missing keys: {sorted(x) if isinstance(x,dict) else type(x).__name__}")


def vector(x,n):
    return isinstance(x,list) and len(x)==n and all(finite(i) for i in x)


def checked_model_row(row, prior, trial, slot, materialize_images=False):
    """Validate the full nested observation schema and resolve only approved image assets."""
    exact(row,("slot","robot_state","sensor_observation"))
    need(type(row["slot"]) is int and row["slot"]==slot,"Noncontiguous or event-driven slots")
    robot=row["robot_state"]
    exact(robot,("robot_joint_state","robot_ee_pose","gripper_opening","gripper_command"))
    exact(robot["robot_joint_state"],JOINTS)
    need(all(finite(x) for x in robot["robot_joint_state"].values()),"Invalid joint state")
    ee=robot["robot_ee_pose"]
    exact(ee,("position_m","quaternion_wxyz","frame"))
    need(vector(ee["position_m"],3) and vector(ee["quaternion_wxyz"],4) and ee["frame"]=="Link6","Invalid end-effector pose")
    need(finite(robot["gripper_opening"]) and vector(robot["gripper_command"],2),"Invalid gripper state")
    sensors=row["sensor_observation"]
    exact(sensors,("visual_observation","tactile_observation"))
    v,t=sensors["visual_observation"],sensors["tactile_observation"]
    exact(v,(*RGBD_PATHS,"camera_intrinsics","rgbd_available","target_observation_available","yolo_detection_status",
             "predicted_bbox","tracking_status","tracking_confidence","visual_observation_age"))
    exact(v["camera_intrinsics"],CAMERA_FIELDS)
    need(v["camera_intrinsics"]["depth_unit"]=="m" and all(finite(v["camera_intrinsics"][x]) for x in CAMERA_FIELDS[:-1]),
         "Invalid camera intrinsics")
    need(type(v["rgbd_available"]) is bool and type(v["target_observation_available"]) is bool and
         v["yolo_detection_status"] in DETECTIONS and v["tracking_status"] in TRACKS,"Invalid visual observations")
    need(v["predicted_bbox"] is None or vector(v["predicted_bbox"],4),"Invalid detector box")
    need(all(v[x] is None or finite(v[x]) for x in ("tracking_confidence","visual_observation_age")),"Invalid visual scalar")
    need(all(v[x] is not None for x in ("rgb_path","depth_path","depth_support_mask")),"Missing RGB-D paths")
    safe={k:safe_asset(prior,trial,k,v[k]) for k in RGBD_PATHS if v[k] is not None}
    exact(t,("virtual_tactile_left","virtual_tactile_right","valid_mask","quality"))
    exact(t["quality"],QUALITY_FIELDS)
    q=t["quality"]
    for k in ("observation_available","new_sample","missing","sensor_valid","mapping_valid","calibration_valid","physical_channel_mapping_valid"):
        need(type(q[k]) is bool,f"Invalid quality field {k}")
    need(q["saturation"] in (None,False,True) and q["missing_reason"] in (None,"stale","no_prior_delivery"),
         "Invalid missing or saturation metadata")
    need(q["sample_age"] is None or finite(q["sample_age"]) and q["sample_age"]>=0,"Invalid observation age")
    need(not q["calibration_valid"] and not q["physical_channel_mapping_valid"] and q["mapping_valid"],"Invalid scope")
    need(q["observation_available"]==q["sensor_valid"]== (not q["missing"]), "Quality availability disagreement")
    for key in ("virtual_tactile_left","virtual_tactile_right"):
        value=t[key]
        need((finite(value) and 0<=value<1) if q["observation_available"] else value is None,
             "Stale or malformed response in model input")
    need(isinstance(t["valid_mask"],list) and len(t["valid_mask"])==2 and
         all(type(x) is bool and x==q["observation_available"] for x in t["valid_mask"]), "Invalid response validity mask")
    need(q["observation_available"] or not q["new_sample"], "Missing value marked as new")
    if q["observation_available"]:
        need(q["sample_age"] is not None and q["missing_reason"] is None and q["saturation"] is False,
             "Invalid metadata of available abstract observation")
    else:
        need(q["missing_reason"] is not None and q["saturation"] is None, "Unexplained missing observation")
    visual={k:x for k,x in v.items() if k not in RGBD_PATHS}
    if materialize_images:
        import numpy as np
        from PIL import Image
        with Image.open(safe["rgb_path"]) as image:
            visual["rgb"]=np.array(image.convert("RGB"))
        for key,name in (("depth_path","depth"),("depth_support_mask","depth_support_mask"),("yolo_predicted_mask","yolo_predicted_mask")):
            visual[name]=np.load(safe[key],allow_pickle=False) if key in safe else None
    # Deliberately omit the stored source path and original trial/frame IDs from returned model features.
    return dict(slot=slot,robot_state=robot,sensor_observation=dict(visual_observation=visual,tactile_observation=t))


def iter_model_inputs(path, prior, materialize_images=False):
    """Let training code read regular observation slots through this explicit allowlist only."""
    path=Path(path).resolve(strict=True)
    prior=Path(prior).resolve(strict=True)
    need(path.name=="camera_model_input.jsonl" and path.parent.name in TRIALS and
         path.parent.parent.name in CONDITIONS and path.parent.parent.parent.name=="sensor_observation",
         "Only the regular-only observation artifact is a model input")
    trial=path.parent.name
    with path.open(encoding="utf-8") as stream:
        for slot,line in enumerate(stream):
            yield checked_model_row(json.loads(line),prior,trial,slot,materialize_images)


def clock_check(dense, frames, trial, dt):
    need(len(dense)>0 and len(frames)>0, "Empty frozen streams")
    run=dense[0]["run_id"]
    for step,row in enumerate(dense):
        t=row["timestamp_sim"]
        need(row["step"]==step and row["run_id"]==run and row["trial_id"]==trial and
             math.isclose(t,step*dt,rel_tol=0,abs_tol=1e-10), "Frozen dense clock mismatch")
        if step:
            need(t>dense[step-1]["timestamp_sim"], "Dense timestamp not strictly increasing")
    prev_step=-1
    for i,row in enumerate(frames):
        step=row["physics_step"]
        need(row["frame_id"]==i and prev_step<step<len(dense) and row["run_id"]==run and
             row["trial_id"]==trial and row["timestamp_sim"]==dense[step]["timestamp_sim"],"Frozen visual clock mismatch")
        prev_step=step


def summarize(attempts, delivered, audit, reg, files):
    vr=[r["sensor_observation"]["visual_observation"] for r in reg]
    tr=[r["sensor_observation"]["tactile_observation"] for r in reg]
    q=[t["quality"] for t in tr]
    age=[node["sample_age"] for node in q if node["observation_available"]]
    first_positive={}
    for side in SIDES:
        value_key="virtual_tactile_"+side
        packet=next((p for p in delivered if p["tactile_observation"][value_key]>0),None)
        frame=next((r for r in reg if (r["sensor_observation"]["tactile_observation"][value_key] or 0)>0),None)
        first_positive[side]=dict(source_step=packet["physics_step"] if packet else None,
                source_timestamp_sim=packet["timestamp_sim"] if packet else None,
                delivery_step=packet["delivery_step"] if packet else None,
                delivery_timestamp_sim=packet["delivery_timestamp_sim"] if packet else None,
                regular_frame_step=frame["physics_step"] if frame else None,
                regular_frame_timestamp_sim=frame["timestamp_sim"] if frame else None)
    return dict(scheduled_tactile_attempts=len(attempts),attempt_status_counts=dict(Counter(a["attempt_status"] for a in attempts)),
                tactile_delivered=len(delivered),all_visual_rows=len(audit),regular_model_rows=len(reg),
                nonregular_audit_rows=len(audit)-len(reg),regular_tactile_available=sum(x["observation_available"] for x in q),
                regular_tactile_missing=sum(x["missing"] for x in q),regular_new_sample=sum(x["new_sample"] for x in q),
                regular_missing_reasons=dict(Counter(x["missing_reason"] for x in q if x["missing"])),
                regular_age_s_min=min(age) if age else None,regular_age_s_max=max(age) if age else None,
                regular_target_available=sum(x["target_observation_available"] for x in vr),
                regular_rgbd_available=sum(x["rgbd_available"] for x in vr),
                regular_detection_status=dict(Counter(x["yolo_detection_status"] for x in vr)),
                regular_tracking_status=dict(Counter(x["tracking_status"] for x in vr)),
                first_positive=first_positive, files=files)


def build(root, prior, cfg, cfg_path):
    dt, cadence, _=validate_config(cfg, prior)
    folder=root/"datasets/SIM_E02_A/sensor_observation"
    folder.mkdir(parents=True,exist_ok=False)
    stats_dir=root/"results/SIM_E02_A"
    stats_dir.mkdir(parents=True,exist_ok=True)
    legacy=read(prior/"sim_e01_experiment_manifest.json")["files"]
    anchors, all_stats = {}, {name:{} for name in CONDITIONS}
    for trial in TRIALS:
        ds=prior/"datasets/SIM_E01"
        dense_path=ds/"physics_truth"/trial/"steps.jsonl"
        visual_path=ds/"annotations"/trial/"multimodal_frames.jsonl"
        for path in (dense_path, visual_path):
            h=file_sha(path)
            need(h==legacy[str(path.relative_to(prior))],f"Prior input hash mismatch: {path}")
            anchors[str(path)]=h
        dense, visual=rows(dense_path),rows(visual_path)
        clock_check(dense,visual,trial,dt)
        frames=[{**standard_frame(v),"robot_state":public_robot(v),"visual_observation":public_visual(v,prior)} for v in visual]
        fixed=[v for v in frames if v["regular_sample"]]
        for name in CONDITIONS:
            out=folder/name/trial
            out.mkdir(parents=True)
            attempts,delivered=sample(dense,cfg,cfg["conditions"][name])
            aligned,reg=align(frames,delivered,cfg),align(fixed,delivered,cfg)
            features=[model_record(v,slot) for slot,v in enumerate(reg)]
            outputs={
                "tactile_attempts.jsonl":attempts,"tactile_samples.jsonl":delivered,
                "camera_aligned.jsonl":aligned,"camera_model_input.jsonl":features,
                # Original frame/timestamps remain lineage metadata only.
                "regular_slot_index.jsonl":[{"slot":i,**standard_frame(v)} for i,v in enumerate(reg)],
            }
            hashes={}
            for n,data in outputs.items():
                path=out/n
                write(path,data,lines=True)
                hashes[n]={"path":str(path.relative_to(root)),"sha256":file_sha(path),"rows":len(data)}
            loaded=iter_model_inputs(out/"camera_model_input.jsonl",prior)
            need(sum(1 for _ in loaded)==len(reg), "Strict loader did not verify every regular slot")
            all_stats[name][trial]=summarize(attempts,delivered,aligned,reg,hashes)
    stats=stats_dir/"observation_statistics.json"
    write(stats,all_stats)
    manifest=dict(schema_version=1, source_type="abstract_simulation", measurement_unit="dimensionless relative response",
                  real_sensor_calibration_valid=False, physical_channel_mapping_valid=False,
                  model_input_scope="strict regular-only slots; no source IDs, paths or data from other partitions returned by loader",
                  frozen_config=dict(path=str(cfg_path.relative_to(root)),sha256=file_sha(cfg_path),values=cfg),
                  implementation_sha256=file_sha(Path(__file__).resolve()),
                  source_paths_sha256=anchors, sampling_interval_ms=1000*dt*cadence,
                  statistics=dict(path=str(stats.relative_to(root)),sha256=file_sha(stats)),
                  artifacts=all_stats)
    write(root/"sim_e02a_observation_manifest.json",manifest)
    print(json.dumps({"status":"observation_built","conditions":list(CONDITIONS),"trials":list(TRIALS),
                      "producer_sha256":manifest["implementation_sha256"]},ensure_ascii=False))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--prior",type=Path,required=True)
    p.add_argument("--config",type=Path)
    a=p.parse_args()
    root,prior=a.root.resolve(strict=True),a.prior.resolve(strict=True)
    need(root!=prior and prior not in root.parents and root not in prior.parents,"A distinct output root is required")
    cfg_path=(a.config or root/"configs/abstract_tactile_v1.json").resolve(strict=True)
    need(root in cfg_path.parents,"Frozen operational config must be held in the output study")
    build(root,prior,read(cfg_path),cfg_path)


if __name__=="__main__":
    main()
