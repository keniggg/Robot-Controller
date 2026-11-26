"""Recompile isolated model bytes, compare the archived audit, and test static FK."""

import argparse
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from safety.kinematics_checker import (  # noqa: E402
    ACTUATORS, JOINTS, MODEL_SHA256, FrozenRobot, KinematicsChecker, file_sha256, joint_vector,
)


MODEL_SUBDIR = Path("models/carton_proxy")
MODEL_RESULT = "results/model_constraint_audit.json"
AUDIT_REPORT = "reports/SIM-E04-B-P0_模型与执行器约束复核.md"
WORKSPACE_RESULT = "kinematics/workspace_samples.json"
SCENARIO_INPUT = "kinematics/scenario_request.json"
SCENARIO_RESULT = "kinematics/scenario_result.json"
WORKSPACE_SEED = 40600


def write(root, name, value):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        if isinstance(value, str):
            f.write(value)
        else:
            json.dump(value, f, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
            f.write("\n")


def sealed_paths(iface):
    sums = {}
    for line in (iface / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, name = line.split("  ", 1)
        sums[name] = digest
    relevant = [
        "results/model_actuator_audit.json", "results/mujoco_static_feedback_audit.json",
        "results/mujoco_static_public_states.jsonl",
    ]
    result = {}
    for name in relevant:
        path = iface / name
        actual = file_sha256(path)
        if actual != sums[name]:
            raise ValueError(f"previous_release_integrity_mismatch:{name}")
        result[str(path)] = actual
    return result


def model_summary(robot, xml):
    model, mj = robot.model, robot.mj
    joints = []
    for i in range(model.njnt):
        name = model.joint(i).name
        joints.append({
            "joint_name": name,
            "joint_type": mj.mjtJoint(int(model.jnt_type[i])).name,
            "public": name in JOINTS,
            "qpos_address": int(model.jnt_qposadr[i]),
            "qvel_address": int(model.jnt_dofadr[i]),
            "limited": bool(model.jnt_limited[i]),
            "position_range": model.jnt_range[i].tolist() if model.jnt_limited[i] else None,
            "axis_local": model.jnt_axis[i].tolist(),
            "velocity_limit": None,
            "joint_actuator_force_range": model.jnt_actfrcrange[i].tolist() if model.jnt_actfrclimited[i] else None,
        })
    actuators = []
    definitions = {elm.get("name"): elm for elm in xml.find("actuator")}
    for i in range(model.nu):
        name = model.actuator(i).name
        joint = model.joint(int(model.actuator_trnid[i, 0])).name
        elm = definitions[name]
        if elm.tag != "position" or elm.get("joint") != joint or model.actuator_gear[i, 0] != 1:
            raise ValueError("compiled_actuator_mapping_mismatch")
        actuators.append({
            "name": name, "joint": joint, "xml_type": elm.tag,
            "gear": model.actuator_gear[i].tolist(),
            "control_range": model.actuator_ctrlrange[i].tolist(),
            "force_range": model.actuator_forcerange[i].tolist(),
            "control_limited": bool(model.actuator_ctrllimited[i]),
            "force_limited": bool(model.actuator_forcelimited[i]),
            "kp": float(model.actuator_gainprm[i, 0]),
            "kv": -float(model.actuator_biasprm[i, 2]),
            "unique_sensor_feedback": False,
            "command_unit": "rad" if joint in JOINTS[:6] else "m",
            "effort_unit": "N·m" if joint in JOINTS[:6] else "N",
        })
    if tuple(row["name"] for row in actuators) != ACTUATORS:
        raise ValueError("position_actuator_names_mismatch")

    geoms = []
    for i in range(model.ngeom):
        body = int(model.geom_bodyid[i])
        kind = mj.mjtGeom(int(model.geom_type[i])).name
        row = {
            "geom_id": i, "name": model.geom(i).name or None,
            "body": model.body(body).name, "kind": kind,
            "contype": int(model.geom_contype[i]), "conaffinity": int(model.geom_conaffinity[i]),
            "parent_body_id": int(model.body_parentid[body]),
            "size_m": model.geom_size[i].tolist(),
            "geom_position_local_m": model.geom_pos[i].tolist(),
            "geom_quaternion_local_wxyz": model.geom_quat[i].tolist(),
            "geom_radius_bound_m": float(model.geom_rbound[i]),
        }
        if kind == "mjGEOM_MESH":
            mesh = int(model.geom_dataid[i])
            row.update(mesh=model.mesh(mesh).name, mesh_vertex_count=int(model.mesh_vertnum[mesh]))
        geoms.append(row)
    return {
        "runtime_mujoco": mj.__version__,
        "nq": int(model.nq), "nv": int(model.nv), "nu": int(model.nu),
        "timestep_s": float(model.opt.timestep),
        "integrator": mj.mjtIntegrator(int(model.opt.integrator)).name,
        "compiled_independent_sensor_count": int(model.nsensor),
        "historical_control_period_s": float(model.opt.timestep),
        "historical_control_update_rate_hz": 1.0 / model.opt.timestep,
        "history_observation_nominal_hz": 15,
        "history_policy_nominal_hz": 100,
        "bundle_sha256": robot.model_hash,
        "bundle_files": robot.bundle_files,
        "xml_sha256": robot.bundle_files["model.xml"],
        "joints": joints,
        "actuators": actuators,
        "collision": {
            "geometries": geoms,
            "explicit_model_exclusions": [dict(elm.attrib) for elm in xml.findall("./contact/exclude")],
            "explicit_model_pairs": [dict(elm.attrib) for elm in xml.findall("./contact/pair")],
            "parent_filter_uses_default": not bool(model.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_FILTERPARENT)),
        },
    }


def compare_with_previous(actual, old_model):
    comparable = tuple(k for k in actual if k != "collision")
    discrepancies = [field for field in comparable if actual[field] != old_model[field]]
    for field in ("explicit_model_exclusions", "explicit_model_pairs", "parent_filter_uses_default"):
        if actual["collision"][field] != old_model["collision"][field]:
            discrepancies.append("collision." + field)
    geometry_pairs = zip(actual["collision"]["geometries"], old_model["collision"]["geometries"])
    if len(actual["collision"]["geometries"]) != len(old_model["collision"]["geometries"]):
        discrepancies.append("collision.geometry_count")
    for new, old in geometry_pairs:
        if any(new.get(k) != v for k, v in old.items()):
            discrepancies.append(f"collision.geometry_{old['geom_id']}")
    return discrepancies


def archived_states(iface, robot, summary):
    with (iface / "results/mujoco_static_public_states.jsonl").open(encoding="utf-8") as f:
        rows = [json.loads(line) for line in f]
    if not rows or any(row["state"]["model_hash"] != robot.model_hash for row in rows):
        raise ValueError("sealed_public_state_model_hash_mismatch")
    velocities = np.stack([joint_vector(row["state"]["joint_velocity"]) for row in rows])
    g = np.asarray([row["state"]["gripper_opening_feedback"] for row in rows])
    archive_index = {
        (row["trial_id"], row["frame_id"]): row
        for row in rows
    }
    probes = []
    for old in summary["geometric_opening_probes"]:
        row = archive_index[old["trial_id"], old["frame_id"]]
        q = joint_vector(row["state"]["joint_position"])
        gap = robot.finger_projected_mesh_gap(q)
        if abs(gap - old["static_projected_collision_mesh_gap_m"]) > 1e-12:
            raise ValueError(f"finger_collision_geometry_recheck_mismatch:{old['trial_id']}:{old['frame_id']}")
        probes.append({
            **old, "slot": row["slot"],
            "static_projected_collision_mesh_gap_m": gap,
            "geometry_offset_to_q_gap_m": gap - float(q[7] - q[6]),
        })
    return rows, velocities, g, probes


def add_derived_data(summary, old_model, old_static, velocities, gaps, probes):
    historical_guards = old_model["software_guard"]
    for row in summary["joints"]:
        name = row["joint_name"]
        if name in JOINTS:
            col = velocities[:, JOINTS.index(name)]
            row["archived_velocity_observed_range"] = [float(col.min()), float(col.max())]
        else:
            row["archived_velocity_observed_range"] = None
        row["acceleration_limit"] = None
        row["position_unit"] = "m" if name in JOINTS[6:] else ("rad" if name in JOINTS[:6] else None)
        row["velocity_unit"] = "m/s" if name in JOINTS[6:] else ("rad/s" if name in JOINTS[:6] else None)
    left, right = summary["actuators"][-2:]
    actuator_gap = [
        right["control_range"][0] - left["control_range"][1],
        right["control_range"][1] - left["control_range"][0],
    ]
    left_joint, right_joint = summary["joints"][6:8]
    q_gap = [
        right_joint["position_range"][0] - left_joint["position_range"][1],
        right_joint["position_range"][1] - left_joint["position_range"][0],
    ]
    summary["gripper"] = {
        "command_gap": "u_right-u_left",
        "feedback_gap": "q_right-q_left",
        "feedback_velocity_gap": "v_right-v_left",
        "position_target_gap_range_m": actuator_gap,
        "nominal_algebraic_joint_range_gap_m": q_gap,
        "previous_working_opening_m": historical_guards["previous_working_opening_m"],
        "mimic_equality": old_model["gripper"]["mimic_equality"],
        "public_observed_feedback_gap_range_m": [float(gaps.min()), float(gaps.max())],
        "geometry_probes": probes,
        "geometry_gap_definition": old_static["geometric_opening_definition"],
        "physical_opening_verified": False,
    }
    summary["historical_guards"] = historical_guards


def workspace(robot):
    rng = np.random.default_rng(WORKSPACE_SEED)
    limits = np.asarray([robot.joint_bounds[name] for name in JOINTS[:6]])
    samples = []
    for arm in rng.uniform(limits[:, 0], limits[:, 1], size=(768, 6)):
        q = np.r_[arm, -0.025, 0.025]
        data = robot.new_static_data(q)
        samples.append({
            "joint_position": dict(zip(JOINTS, q.tolist())),
            "world_position_m": robot.pose_at_data(data)["position_m"],
        })
    return {
        "model_package_hash": robot.model_hash,
        "source": "model_static_fk_sampling",
        "seed": WORKSPACE_SEED,
        "sample_count": len(samples),
        "frame": "world",
        "body": "Link6",
        "sample_definition": "uniform six-arm joint limit box with fixed finger position",
        "collision_filter_applied": False,
        "joint_position_bounds": {k: list(v) for k, v in robot.joint_bounds.items()},
        "samples": samples,
    }


def static_scenario(robot, first_row):
    full = first_row["state"]
    public = {k: full[k] for k in ("state_timestamp", "state_validity", "model_hash", "joint_position", "joint_velocity")}
    start = dict(public["joint_position"])
    end = {**start, "Joint1": start["Joint1"] + 0.001}
    target = {
        **robot.reference_fk(end),
        "source": "scenario_config_target",
        "certainty": "declared",
        "target_description": "fixed offline Link6 pose from independent transform of a specified joint coordinate",
    }
    path = [
        {"time_s": 0.0, "joint_position": start},
        {"time_s": 0.2, "joint_position": end},
    ]
    request = {
        "public_state": public, "path": path, "target": target, "opening_bounds_m": [0.0, 0.05],
        "public_state_origin": {"trial_id": first_row["trial_id"], "slot": first_row["slot"], "frame_id": first_row["frame_id"]},
        "scope": "offline_scenario_without_motion_authority",
        "scenario_assumptions": {
            "joint1_increment_rad": 0.001,
            "nominal_geometric_parameter_duration_s": 0.2,
            "opening_range_usage": "nominal model command interval as test corridor for public feedback values",
        },
    }
    result = KinematicsChecker(robot).evaluate(public, path, target, request["opening_bounds_m"])
    if result["status"] != "PASS":
        raise ValueError("frozen_model_kinematics_fixture_failed:" + result["reason"])
    published = full["end_effector_pose"]
    observed_pose = result["start_pose"]
    delta = np.linalg.norm(np.asarray(published["position_m"]) - observed_pose["position_m"])
    q0, q1 = np.asarray(published["quaternion_wxyz"]), np.asarray(observed_pose["quaternion_wxyz"])
    if delta > 1e-12 or min(np.linalg.norm(q0 - q1), np.linalg.norm(q0 + q1)) > 1e-12:
        raise ValueError("public_robot_archive_fk_crosscheck_failed")
    return request, result, {
        "max_position_error_m": float(delta),
        "max_quaternion_chord": float(min(np.linalg.norm(q0 - q1), np.linalg.norm(q0 + q1))),
        "source": first_row["trial_id"],
    }


def report(summary, kin):
    if summary["status"] != "PASS_frozen_model":
        return (
            "# SIM-E04-B-P0 模型与执行器约束复核\n\n"
            "冻结模型或前序审计不一致。许可推演应保持阻断。\n\n"
            f"差异见 `{MODEL_RESULT}`。\n"
        )
    by_joint = {row["joint"]: row for row in summary["actuators"]}
    g = summary["gripper"]
    rows = [
        "| 关节 | 位置范围 | 目标范围 | 执行器力／矩范围 | kp | kv | 历史公开速度范围 |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for joint in summary["joints"]:
        name = joint["joint_name"]
        if not joint["public"]:
            continue
        a = by_joint[name]
        obs = ", ".join(f"{p:.6g}" for p in joint["archived_velocity_observed_range"])
        rows.append(
            f"| {name} | {joint['position_range']} {a['command_unit']} | "
            f"{a['control_range']} {a['command_unit']} | {a['force_range']} {a['effort_unit']} | "
            f"{a['kp']:.0f} | {a['kv']:.0f} | [{obs}] {joint['velocity_unit']} |"
        )
    offset = [probe["geometry_offset_to_q_gap_m"] * 1000 for probe in g["geometry_probes"]]
    return "\n".join([
        "# SIM-E04-B-P0 模型与执行器约束复核",
        "",
        "## 冻结模型复核",
        "",
        f"MuJoCo {summary['runtime_mujoco']} 重新编译独立副本。nq=15、nv=14、nu=8，时间步 2 ms，积分器为 implicitfast。"
        "六个旋转关节和两个相向滑动关节对应八个单位传动位置伺服。另有一个目标代理自由关节，未纳入公开机器人状态。",
        f"冻结模型包共复核 {len(summary['bundle_files'])} 份资源和 {len(summary['collision']['geometries'])} 个编译几何，"
        "几何类别、启用掩码和模型例外与封存审计一致。",
        f"资源包 SHA-256 为 `{summary['bundle_sha256']}`。明细和来源存于 `{MODEL_RESULT}`。",
        "",
        *rows,
        "",
        f"历史速度为封存的 {summary['archived_public_state_count']} 份公开状态极值。模型未给出经过验证的速度和加速度上限。"
        "历史 0.01 rad/s 判据用于预抓取静定判断。",
        "",
        "## 夹爪开口",
        "",
        "指令开口为 `u_right − u_left`，联立执行器目标区间得到 0–50 mm。反馈开口为 `q_right − q_left`，反馈开口速度为 `v_right − v_left`。"
        "两个滑动关节硬限位的代数开口区间为 0–100 mm。关节代数区间和 50.1 mm 历史软件保护均保留原含义。",
        f"重新计算三个封存状态中两个夹指碰撞网格沿右侧滑动轴的投影间距。网格间距减去关节反馈开口的偏差在 [{min(offset):.9f}, {max(offset):.9f}] mm。"
        "该投影量描述当前网格几何。电子皮肤表面间距、实体机构可达工作开口和动态扫掠间隙仍待验证。",
        "",
        "## 独立运动学",
        "",
        "新模块直接接收封存模型哈希、八个公开关节坐标及速度、候选分段线性路径和声明目标。每个线性段的关节及开口极值可由端点确定。"
        "末端采用 Link6 世界坐标位姿。使用六级刚体变换和中心差分分别交叉验证静态 FK 和雅可比。"
        "奇异位形诊断覆盖路径端点及分段中点，采用 0.2 m 角速度权重和 1e-5 m/rad 最小奇异值告警阈值作为数值分析假设。",
        f"固定场景目标标记为 `{kin['target_source']}`。目标从独立变换生成，"
        f"末端误差为 {kin['target_pose_error']['position_error_m']:.3g} m 和 {kin['target_pose_error']['rotation_error_rad']:.3g} rad。"
        f"关节限位盒内均匀采样 768 个静态姿态，源数据存于 `{WORKSPACE_RESULT}`。工作空间图展示模型姿态分布，位置误差和许可均需各自核验。",
        "",
        "静态调用限于公开机器人位置写入临时 qpos、运动学和质心坐标变换。每次核查时间、速度、控制量、目标自由关节状态及 mocap 状态保持原值。",
        "",
    ])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--iface", type=Path, required=True)
    parser.add_argument("--mujoco-vendor", type=Path)
    args = parser.parse_args()
    root, iface = args.root.resolve(), args.iface.resolve()
    if root == iface or iface in root.parents or root in iface.parents:
        raise ValueError("audit_root_must_be_distinct_from_read_only_source")
    vendor = args.mujoco_vendor or iface.parent.parent / "project/vendor/mujoco-3.2.3"
    sys.path.insert(0, str(vendor))
    os.environ["MUJOCO_GL"] = "disable"
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    input_sha256 = sealed_paths(iface)
    old_model = json.loads((iface / "results/model_actuator_audit.json").read_text(encoding="utf-8"))
    old_static = json.loads((iface / "results/mujoco_static_feedback_audit.json").read_text(encoding="utf-8"))
    try:
        robot = FrozenRobot(root / MODEL_SUBDIR, MODEL_SHA256)
        xml = ET.parse(root / MODEL_SUBDIR / "model.xml")
        summary = model_summary(robot, xml)
        discrepancies = compare_with_previous(summary, old_model)
        if discrepancies:
            raise ValueError(f"previous_audit_mismatch:{','.join(discrepancies)}")
        states, speeds, gaps, probes = archived_states(iface, robot, old_static)
        add_derived_data(summary, old_model, old_static, speeds, gaps, probes)
        first_row = next(row for row in states if row["trial_id"] == "left_01" and row["slot"] == 0)
        sample_workspace = workspace(robot)
        scenario, kin, comparison = static_scenario(robot, first_row)
        if robot.static_kinematics_calls != robot.unchanged_state_checks:
            raise ValueError("static_public_state_invariant_check_incomplete")
    except (RuntimeError, ValueError) as error:
        summary = {"status": "BLOCKED", "reason": str(error), "protected_input_sha256": input_sha256}
        write(root, MODEL_RESULT, summary)
        write(root, AUDIT_REPORT, report(summary, None))
        raise

    summary.update(
        status="PASS_frozen_model",
        discrepancies_with_iface=[],
        archived_public_state_count=len(states),
        archived_trials_with_robot_state=sorted({row["trial_id"] for row in states}),
        protected_input_sha256=input_sha256,
        public_start_state_fk_archive_comparison=comparison,
        static_kinematics_calls=robot.static_kinematics_calls,
        protected_state_invariant_checks=robot.unchanged_state_checks,
        static_source_library="MuJoCo mj_kinematics and mj_comPos with independent six-transform FK and Jacobian finite difference",
        actuator_control_write_count=0,
        actuator_target_write_count=0,
        physics_step_count=0,
        hardware_communication_count=0,
    )
    write(root, MODEL_RESULT, summary)
    write(root, WORKSPACE_RESULT, sample_workspace)
    write(root, SCENARIO_INPUT, scenario)
    write(root, SCENARIO_RESULT, kin)
    write(root, AUDIT_REPORT, report(summary, kin))
    print(f"PASS frozen model equality, {len(states)} public states, {robot.static_kinematics_calls} static kinematics calls.")


if __name__ == "__main__":
    main()
