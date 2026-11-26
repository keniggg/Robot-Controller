"""Audit the sealed model and reproduce public robot feedback with no motion."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
from xml.etree import ElementTree as ET

import numpy as np

from study_iface import BASE, E01, E02B, E03, check_root, load, need, rows, save, sealed, sha


MODEL_REL = Path("models/SIM_E02_B/carton_proxy")
DATA_REL = Path("datasets/SIM_E02_B")
COPY_REL = Path("models/carton_proxy")
RECEIPT = Path("results/model_actuator_audit.json")
FEEDBACK = Path("results/mujoco_static_public_states.jsonl")
FEEDBACK_AUDIT = Path("results/mujoco_static_feedback_audit.json")
REPORT = Path("reports/SIM-E04-B-IFACE_P0模型与执行器审计.md")


class StaticAPI:
    """The bridge can call only the runtime's static/read-only surface."""

    allowed = {
        "MjData", "mj_name2id", "mjtObj", "mjtGeom", "mj_forward",
        "get_mjcb_control", "get_mjcb_passive", "get_mjcb_contactfilter", "get_mjcb_sensor",
        "get_mjcb_act_dyn", "get_mjcb_act_gain", "get_mjcb_act_bias", "get_mjcb_time",
    }

    def __init__(self, mj):
        self._module = mj
        self.denied = []

    def __getattr__(self, name):
        if name not in self.allowed:
            self.denied.append(name)
            raise AttributeError("Static-only backend forbids " + name)
        return getattr(self._module, name)


def protected(p, root, index):
    rel = p.relative_to(root).as_posix()
    need(p.is_file() and not p.is_symlink() and sha(p) == index[rel], f"Historical seal mismatch {rel}")
    return index[rel]


def resources(model_file):
    top = ET.parse(model_file).getroot()
    need(not top.findall(".//include") and not top.findall(".//plugin"), "External model extension not supported")
    marker = top.find("compiler")
    mesh_dir = marker.get("meshdir", "") if marker is not None else ""
    texture_dir = marker.get("texturedir", "") if marker is not None else ""
    files = {"model.xml"}
    for elm in top.findall(".//*[@file]"):
        prefix = mesh_dir if elm.tag == "mesh" else texture_dir
        relative = Path(prefix) / elm.get("file")
        need(not relative.is_absolute() and ".." not in relative.parts, "Resource path escapes its model bundle")
        files.add(relative.as_posix())
    return top, sorted(files)


def canonical_bundle(files):
    return hashlib.sha256(json.dumps(files, sort_keys=True, separators=(",", ":")).encode("ascii")).hexdigest()


def copy_bundle(root):
    source = E02B / MODEL_REL
    original_index = sealed(E02B)
    xml, names = resources(source / "model.xml")
    model_hashes = {name: protected(source / name, E02B, original_index) for name in names}
    dest = root / COPY_REL
    dest.mkdir()
    for name in names:
        p = dest / name
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("xb") as target, (source / name).open("rb") as origin:
            shutil.copyfileobj(origin, target)
        need(sha(p) == model_hashes[name] and not p.samefile(source / name),"Unverified or shared model copy")
    return xml, model_hashes


def model_report(root, mj):
    from state_adapter import JOINTS, ACTUATORS

    xml, hashes = copy_bundle(root)
    physics = E02B / MODEL_REL / "physics_config.json"
    old_driver = E02B / "scripts/run_physics_b.py"
    previous_guard = E01 / "scripts/physics_fov_checked.py"
    sources = {str(p): protected(p, release, sealed(release))
               for p, release in ((physics, E02B), (old_driver, E02B), (previous_guard, E01))}
    config = load(physics)
    eng = config["engineering_guards"]
    model = mj.MjModel.from_xml_path(str(root / COPY_REL / "model.xml"))
    need(mj.__version__ == "3.2.3" and float(model.opt.timestep) == config["dt_s"] == .002,
         "Runtime or model timestep changed")
    all_joints = []
    for jid in range(model.njnt):
        j = model.joint(jid).name
        all_joints.append(dict(joint_name=j, qpos_address=int(model.jnt_qposadr[jid]),
            qvel_address=int(model.jnt_dofadr[jid]), joint_type=mj.mjtJoint(int(model.jnt_type[jid])).name,
            limited=bool(model.jnt_limited[jid]),
            position_range=model.jnt_range[jid].tolist() if model.jnt_limited[jid] else None,
            axis_local=model.jnt_axis[jid].tolist(), velocity_limit=None,
            joint_actuator_force_range=model.jnt_actfrcrange[jid].tolist() if model.jnt_actfrclimited[jid] else None,
            public=j in JOINTS))
    actuators = []
    definitions = {a.get("name"): a for a in xml.find("actuator")}
    for aid in range(model.nu):
        a = model.actuator(aid).name
        d = definitions[a]
        j = model.joint(int(model.actuator_trnid[aid, 0])).name
        need(d.tag == "position" and d.get("joint") == j and model.actuator_gear[aid, 0] == 1,
             "Unexpected transmission type")
        actuators.append(dict(name=a, joint=j, xml_type=d.tag, gear=model.actuator_gear[aid].tolist(),
            control_range=model.actuator_ctrlrange[aid].tolist(), force_range=model.actuator_forcerange[aid].tolist(),
            control_limited=bool(model.actuator_ctrllimited[aid]), force_limited=bool(model.actuator_forcelimited[aid]),
            kp=float(model.actuator_gainprm[aid, 0]), kv=-float(model.actuator_biasprm[aid, 2]),
            unique_sensor_feedback=False, command_unit="rad" if j in JOINTS[:6] else "m",
            effort_unit="N·m" if j in JOINTS[:6] else "N"))
    need(tuple(x["joint_name"] for x in all_joints if x["public"]) == JOINTS and
         tuple(x["name"] for x in actuators) == ACTUATORS and model.nq == 15 and model.nv == 14 and model.nu == 8,
         "Frozen compiled joint or actuator layout changed")
    geometries=[]
    for i in range(model.ngeom):
        body_id=int(model.geom_bodyid[i])
        geom = model.geom(i)
        geometry = dict(geom_id=i,name=geom.name or None,body=model.body(body_id).name,
                        kind=mj.mjtGeom(int(model.geom_type[i])).name,
                        contype=int(model.geom_contype[i]),conaffinity=int(model.geom_conaffinity[i]),
                        parent_body_id=int(model.body_parentid[body_id]))
        if geometry["kind"]=="mjGEOM_MESH":
            geometry["mesh"]=model.mesh(int(model.geom_dataid[i])).name
        geometries.append(geometry)
    selectors = [dict(x.attrib) for x in xml.findall("./contact/exclude")]
    contacts = [dict(x.attrib) for x in xml.findall("./contact/pair")]
    limits=dict(model_hash=canonical_bundle(hashes),
                joint_limits={j["joint_name"]:j["position_range"] for j in all_joints if j["public"]},
                actuator_joints={j["name"]:j["joint"] for j in actuators},
                gripper_limits_m=[0.0,eng["opening_max_m"]],simulation_dt_s=config["dt_s"])
    need(model.nsensor==0,"Expected no independently modeled sensor streams")
    save(root/RECEIPT,dict(
        status="PASS_model_readonly", runtime_mujoco=mj.__version__, nq=model.nq,nv=model.nv,nu=model.nu,
        timestep_s=float(model.opt.timestep),integrator=mj.mjtIntegrator(int(model.opt.integrator)).name,
        compiled_independent_sensor_count=model.nsensor,
        end_effector_frame={"body":"Link6","coordinates":"world","quaternion":"wxyz"},
        historical_control_period_s=config["dt_s"],historical_control_update_rate_hz=1/config["dt_s"],
        historic_control_definition="E02-B archived predeclared position command at each 2ms physics step; a guard could stop the scheduled run",
        history_observation_nominal_hz=15, history_policy_nominal_hz=100,
        source_xml=str(E02B/MODEL_REL/"model.xml"),copied_xml=str(COPY_REL/"model.xml"),
        xml_sha256=hashes["model.xml"],bundle_sha256=limits["model_hash"],
        bundle_hash_definition="sha256(ASCII canonical compact sorted JSON of model-relative file to SHA256)",bundle_files=hashes,
        source_files_sha256=sources,joints=all_joints,actuators=actuators,bridge_contract=limits,
        software_guard=dict(previous_pregrasp_settled_rad_s=eng["pregrasp_joint_speed_max_rad_s"],
             joint_limit_historical_tolerance=eng["joint_limit_numeric_tolerance"],
             previous_working_opening_m=[0,eng["opening_max_m"]],motion_speed_limit_verified=False),
        gripper=dict(feedback_proxy="q_right-q_left",velocity_proxy="v_right-v_left",
             command_gap="u_right-u_left",position_target_gap_range_m=[0,.05],
             nominal_algebraic_joint_range_gap_m=[0,.10],
             mimic_equality=dict(xml.find("./equality/joint").attrib),
             geometric_validation="see separate recorded-state projection bench",
             calibrated_physical_opening=False),
        collision=dict(geometries=geometries,explicit_model_exclusions=selectors,explicit_model_pairs=contacts,
             parent_filter_uses_default=not bool(model.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_FILTERPARENT)),
             nominal_target="diagnostic_target/target_obb",support="detected_support/detected_support_plane",
             prior_guard_scope="per-state sampled contacts plus positive simulated normal forces, object displacement/tilt and joint limit monitoring",
             continuous_collision_checker_verified=False,positive_clearance_margin_verified=False,
             live_motion_certificate_generation="unavailable"),
        authorized_mode="SHADOW_ONLY",no_step_calls=0,actuator_write_calls=0
    ))
    print(f"Verified isolated model copy, {len(hashes)} resources, {len(all_joints)} joints, {len(actuators)} position servos.")


def sync_feedback(root, mj):
    from state_adapter import ACTUATORS, JOINTS, StateAdapter

    expected = load(root / RECEIPT)
    model_root = root / COPY_REL
    _, names = resources(model_root/"model.xml")
    need(set(names) == set(expected["bundle_files"]), "Model derivatives differ from source")
    copied = {name: sha(model_root/name) for name in names}
    need(copied == expected["bundle_files"] and canonical_bundle(copied) == expected["bundle_sha256"],
         "Model bundle hash mismatch")
    model = mj.MjModel.from_xml_path(str(model_root/"model.xml"))
    runtime = StaticAPI(mj)
    adapter = StateAdapter(runtime, model, expected["bundle_sha256"])
    e02 = sealed(E02B)
    split=E03/"configs/split_manifest.json"
    group = load(split)["trial_to_source_group"]
    trial_counts = {}
    src = {str(split):protected(split,E03,sealed(E03))}
    maxima = {"published_pose_position_m": 0., "published_pose_quaternion_component": 0.,
              "public_joint_position_abs": 0., "transmission_position_abs": 0.,
              "transmission_velocity_abs": 0., "published_opening_m": 0.}
    q_max = np.zeros(8)
    by_gap = []
    with (root/FEEDBACK).open("x", encoding="utf-8") as f:
        for trial, group_id in sorted(group.items()):
            physical = E02B / DATA_REL / "physics_truth" / trial / "sample_states.npz"
            source = E02B / DATA_REL / "sensor_observation" / "nominal" / trial
            indexed, published = source / "regular_slot_index.jsonl", source/"camera_model_input.jsonl"
            for p in (physical, indexed, published):
                src[str(p)] = protected(p, E02B, e02)
            indexes, feeds = rows(indexed), rows(published)
            need(len(indexes)==len(feeds)>0, "Published robot state length changed")
            with np.load(physical, allow_pickle=False) as z:
                positions = z["qpos"][:,adapter.qpos_index].copy()
                velocities = z["qvel"][:,adapter.qvel_index].copy()
                ts = z["time"].copy()
            need(positions.shape == velocities.shape == (len(ts), 8), "Archived state shape differs")
            previous_frame = -1
            for slot,(idx, obs) in enumerate(zip(indexes,feeds)):
                frame = idx["frame_id"]
                clock = idx["timestamp_sim"]
                step = idx["physics_step"]
                need(idx["slot"]==obs["slot"]==slot and idx["trial_id"]==trial and idx["regular_sample"] and
                     previous_frame < frame < len(ts) and abs(float(ts[frame])-clock)<1e-10,
                     "Archived source timestamp does not match public slot")
                previous_frame = frame
                q,v=positions[frame],velocities[frame]
                out=adapter.restore(q,v,clock,step)
                latest=obs["robot_state"]
                out_q=np.asarray([out["joint_position"][name] for name in JOINTS])
                published_q=np.asarray([latest["robot_joint_state"][name] for name in JOINTS])
                maxima["public_joint_position_abs"]=max(maxima["public_joint_position_abs"],float(np.max(np.abs(out_q-published_q))))
                for label,index in (("position",q),("velocity",v)):
                    measured=np.asarray([out["actuator_feedback"][label][name] for name in ACTUATORS])
                    key="transmission_"+label+"_abs"
                    maxima[key]=max(maxima[key],float(np.max(np.abs(measured-index))))
                p=out["end_effector_pose"]
                p0=latest["robot_ee_pose"]
                need(p0["frame"]==p["frame"],"End-effector frame changed")
                e=float(np.linalg.norm(np.asarray(p0["position_m"])-p["position_m"]))
                maxima["published_pose_position_m"]=max(maxima["published_pose_position_m"],e)
                q1,q0=np.asarray(p["quaternion_wxyz"]),np.asarray(p0["quaternion_wxyz"])
                e=min(float(np.max(np.abs(q0-q1))),float(np.max(np.abs(q0+q1))))
                maxima["published_pose_quaternion_component"]=max(maxima["published_pose_quaternion_component"],e)
                opening=out["gripper_opening_feedback"]
                maxima["published_opening_m"]=max(maxima["published_opening_m"],abs(opening-latest["gripper_opening"]))
                q_max=np.maximum(q_max,np.abs(v))
                by_gap.append((opening, trial, frame, step, clock, q.copy(), v.copy(), latest["gripper_command"],
                               out["gripper_velocity_feedback"]))
                envelope=dict(trial_id=trial,slot=slot,frame_id=frame,source_group_id=group_id,state=out)
                f.write(json.dumps(envelope, ensure_ascii=False, allow_nan=False, separators=(",",":"))+"\n")
            trial_counts[trial]=len(indexes)
    count=sum(trial_counts.values())
    need(count==1054 and len(trial_counts)==11 and max(maxima.values())<1e-9, "Archived public feedback did not reproduce")
    by_gap.sort(key=lambda row: row[0])
    geometry_probes=[]
    for record in (by_gap[0], by_gap[len(by_gap)//2], by_gap[-1]):
        opening,trial,frame,step,t,q,v,command,vel=record
        g = adapter.finger_mesh_gap_for_audit(q,v,t,step)
        geometry_probes.append(dict(trial_id=trial,frame_id=frame,physics_step=step,timestamp_sim=t,
             left_q_m=float(q[6]),right_q_m=float(q[7]),q_gap_m=opening,q_gap_rate_m_s=vel,
             historical_command_gap_m=command[1]-command[0],
             static_projected_collision_mesh_gap_m=g,geometry_offset_to_q_gap_m=g-opening))
    need(adapter.static_forward_calls == adapter.ctrl_unchanged_checks == 1057 and not runtime.denied,
         "Insufficient forward or motor-state check coverage")
    save(root/FEEDBACK_AUDIT,dict(status="PASS",source="mj_forward_static_restoration",
         public_states=count,trial_counts=trial_counts,
         state_jsonl=str(FEEDBACK),state_jsonl_sha256=sha(root/FEEDBACK),model_bundle_sha256=expected["bundle_sha256"],
         physical_data_stepping_calls=0,actuator_write_calls=0,static_forward_calls=adapter.static_forward_calls,
         ctrl_unchanged_assertions=adapter.ctrl_unchanged_checks,callback_hooks_absent=True,
         hidden_target_qpos_qvel_or_support_overwritten=False,stamped_opening_feedback_range_m=[by_gap[0][0],by_gap[-1][0]],
         stamped_opening_rate_range_m_s=[min(x[8] for x in by_gap),max(x[8] for x in by_gap)],
         maximum_observed_public_velocity=dict(zip(JOINTS,q_max.tolist())),
         errors_against_sealed_public_observation=maxima,geometric_opening_probes=geometry_probes,
         geometric_opening_definition="signed gap between projected support intervals of static collision meshes Link7/Link8 along right slide axis; excludes skins and does not provide swept clearance",
         historical_input_sha256=src, software_fixture_used_for_physical_evidence=False))
    print(f"MJ_FEEDBACK_PASS: {count} public states, 3 mesh probes, 1057 static forward invariants.")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--mode",choices=("model","static"),required=True)
    args=p.parse_args()
    root=args.root.resolve(strict=True)
    check_root(root)
    need((root/"audit/protection_start.json").is_file(),"Historical protection baseline not ready")
    need(os.environ.get("MUJOCO_GL")=="disable","Static isolation requires disabled OpenGL backend")
    sys.path.insert(0,str(BASE/"project/vendor/mujoco-3.2.3"))
    sys.path.insert(0,str(root/"bridge"))
    import mujoco as mj
    if args.mode == "model":
        model_report(root,mj)
    else:
        sync_feedback(root,mj)


if __name__ == "__main__":
    main()
