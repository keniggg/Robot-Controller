"""Independent offline validation of the frozen robot's public joint paths."""

import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np


JOINTS = tuple(f"Joint{i}" for i in range(1, 7)) + ("left_finger", "right_finger")
ACTUATORS = tuple(joint + "_act" for joint in JOINTS)
MODEL_SHA256 = "8ca4b71d7babe06a29414deaabdc3388550678127aafec7ab1cdf30aadff4b73"
PUBLIC_MOTION_SCOPE = "offline_frozen_link6_kinematics"
FD_STEP_RAD = 1e-6
POSE_POSITION_TOL_M = 1e-6
POSE_ROTATION_TOL_RAD = 1e-6
JACOBIAN_NUMERICAL_TOL = 1e-7
JACOBIAN_LENGTH_SCALE_M = 0.20
SINGULAR_WARNING_THRESHOLD_M_PER_RAD = 1e-5


def canonical_sha256(value):
    serialized = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(serialized.encode("ascii")).hexdigest()


def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def joint_vector(value):
    if isinstance(value, dict):
        if set(value) != set(JOINTS):
            raise ValueError("public_joint_names_mismatch")
        value = [value[name] for name in JOINTS]
    if isinstance(value, (list, tuple)) and not all(finite_number(v) for v in value):
        raise ValueError("public_joint_values_not_numeric")
    if np.asarray(value).dtype.kind not in "fiu":
        raise ValueError("public_joint_values_not_numeric")
    values = np.asarray(value, dtype=float)
    if values.shape != (len(JOINTS),) or not np.isfinite(values).all():
        raise ValueError("public_joint_values_must_be_eight_finite_numbers")
    return values


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _rotation_about_axis(axis, angle):
    x, y, z = axis
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


class FrozenRobot:
    """Verify exact bundle bytes and expose only static public-coordinate calculations."""

    def __init__(self, model_directory, expected_bundle_sha256, mj=None):
        if not isinstance(expected_bundle_sha256, str) or not re.fullmatch("[0-9a-f]{64}", expected_bundle_sha256):
            raise ValueError("invalid_model_package_hash")
        if expected_bundle_sha256 != MODEL_SHA256:
            raise ValueError("model_package_hash_outside_frozen_scope")
        directory = Path(model_directory)
        if not directory.is_dir() or directory.is_symlink():
            raise ValueError("missing_or_linked_model_directory")
        entries = sorted(directory.rglob("*"))
        if any(path.is_symlink() or not (path.is_file() or path.is_dir()) for path in entries):
            raise ValueError("model_package_contains_link_or_special_file")
        resources = {
            path.relative_to(directory).as_posix(): path.read_bytes()
            for path in entries if path.is_file()
        }
        if "model.xml" not in resources:
            raise ValueError("missing_model_xml")
        self.bundle_files = {name: hashlib.sha256(contents).hexdigest() for name, contents in resources.items()}
        self.model_hash = canonical_sha256(self.bundle_files)
        if self.model_hash != expected_bundle_sha256:
            raise ValueError("model_package_hash_mismatch")
        if mj is None:
            import mujoco as mj
        if mj.__version__ != "3.2.3":
            raise ValueError("unverified_mujoco_version")
        self.mj = mj
        xml = resources.pop("model.xml").decode("utf-8")
        self.model = mj.MjModel.from_xml_string(xml, resources)
        model = self.model
        if (
            (model.nq, model.nv, model.nu) != (15, 14, 8)
            or model.opt.timestep != 0.002
            or int(model.opt.integrator) != int(mj.mjtIntegrator.mjINT_IMPLICITFAST)
        ):
            raise ValueError("compiled_model_dimension_or_integrator_mismatch")

        self.joint_ids = np.asarray([model.joint(name).id for name in JOINTS], dtype=int)
        self.qpos_indices = model.jnt_qposadr[self.joint_ids].copy()
        self.qvel_indices = model.jnt_dofadr[self.joint_ids].copy()
        self.joint_bounds = {
            name: tuple(float(v) for v in model.jnt_range[jid])
            for name, jid in zip(JOINTS, self.joint_ids)
        }
        self.ee_body_id = model.body("Link6").id
        self._chain_bodies = [model.body(f"Link{i}").id for i in range(1, 7)]
        self._hidden_qpos = np.ones(model.nq, dtype=bool)
        self._hidden_qpos[self.qpos_indices] = False
        if (
            np.count_nonzero(~self._hidden_qpos) != len(JOINTS)
            or not np.all(model.jnt_limited[self.joint_ids])
            or not np.array_equal(
                model.jnt_type[self.joint_ids],
                [mj.mjtJoint.mjJNT_HINGE] * 6 + [mj.mjtJoint.mjJNT_SLIDE] * 2,
            )
            or not np.array_equal(model.jnt_bodyid[self.joint_ids[:6]], self._chain_bodies)
            or not np.array_equal(model.body_parentid[self._chain_bodies], [0] + self._chain_bodies[:-1])
        ):
            raise ValueError("compiled_model_public_robot_joint_chain_mismatch")
        self._callback_getters = (
            mj.get_mjcb_control, mj.get_mjcb_passive, mj.get_mjcb_contactfilter, mj.get_mjcb_sensor,
            mj.get_mjcb_act_dyn, mj.get_mjcb_act_gain, mj.get_mjcb_act_bias, mj.get_mjcb_time,
        )
        self._require_no_callbacks()
        self.static_kinematics_calls = 0
        self.unchanged_state_checks = 0

    def _require_no_callbacks(self):
        if any(getter() is not None for getter in self._callback_getters):
            raise RuntimeError("static_kinematics_refuses_runtime_callbacks")

    def new_static_data(self, joint_position):
        """Create independent scratch data, set public positions, and compute static transforms."""
        positions = joint_vector(joint_position)
        self._require_no_callbacks()
        data = self.mj.MjData(self.model)
        protected = (
            data.ctrl.copy(), data.qpos[self._hidden_qpos].copy(), data.qvel.copy(),
            data.mocap_pos.copy(), data.mocap_quat.copy(), data.time,
        )
        data.qpos[self.qpos_indices] = positions
        self.mj.mj_kinematics(self.model, data)
        self.mj.mj_comPos(self.model, data)
        self.static_kinematics_calls += 1
        readback = (
            data.ctrl, data.qpos[self._hidden_qpos], data.qvel,
            data.mocap_pos, data.mocap_quat, data.time,
        )
        if not all(np.array_equal(a, b) for a, b in zip(protected, readback)):
            raise RuntimeError("static_kinematics_modified_protected_state")
        if not np.array_equal(data.qpos[self.qpos_indices], positions):
            raise RuntimeError("static_kinematics_modified_public_joint_positions")
        self._require_no_callbacks()
        self.unchanged_state_checks += 1
        return data

    def pose_at_data(self, data):
        return {
            "frame": "world",
            "body": "Link6",
            "position_m": data.xpos[self.ee_body_id].tolist(),
            "quaternion_wxyz": data.xquat[self.ee_body_id].tolist(),
        }

    def reference_fk(self, joint_position):
        """Compute Link6 homogeneous transforms via the six compiled body/joint transforms."""
        q = joint_vector(joint_position)
        model = self.model
        p = np.zeros(3)
        R = np.eye(3)
        for i, (body, joint) in enumerate(zip(self._chain_bodies, self.joint_ids[:6])):
            R_body = np.empty(9)
            self.mj.mju_quat2Mat(R_body, model.body_quat[body])
            p = p + R @ model.body_pos[body]
            R = R @ R_body.reshape(3, 3)
            R_delta = _rotation_about_axis(model.jnt_axis[joint], q[i] - model.qpos0[self.qpos_indices[i]])
            joint_origin = model.jnt_pos[joint]
            p = p + R @ (joint_origin - R_delta @ joint_origin)
            R = R @ R_delta
        quat = np.empty(4)
        self.mj.mju_mat2Quat(quat, R.ravel())
        return {"frame": "world", "body": "Link6", "position_m": p.tolist(), "quaternion_wxyz": quat.tolist()}

    def finger_projected_mesh_gap(self, joint_position):
        data = self.new_static_data(joint_position)
        model = self.model
        axis = data.xaxis[self.joint_ids[7]]
        axis = axis / np.linalg.norm(axis)
        limits = []
        for body in ("Link7", "Link8"):
            body_id = model.body(body).id
            relevant = np.flatnonzero((model.geom_bodyid == body_id) & (model.geom_contype != 0))
            if len(relevant) != 1 or model.geom_type[relevant[0]] != self.mj.mjtGeom.mjGEOM_MESH:
                raise ValueError("frozen_finger_collision_mesh_mapping_changed")
            geom = relevant[0]
            mesh = model.geom_dataid[geom]
            start = model.mesh_vertadr[mesh]
            stop = start + model.mesh_vertnum[mesh]
            rotation = data.geom_xmat[geom].reshape(3, 3)
            points = model.mesh_vert[start:stop] @ (rotation.T @ axis) + data.geom_xpos[geom] @ axis
            limits.append((float(points.min()), float(points.max())))
        return limits[1][0] - limits[0][1]


def _angular_distance_rad(first, second):
    q1 = np.asarray(first, dtype=float)
    q2 = np.asarray(second, dtype=float)
    chord = min(np.linalg.norm(q1 - q2), np.linalg.norm(q1 + q2))
    return 4 * math.asin(min(1.0, 0.5 * float(chord)))


def _pose_error(left, right):
    position = np.asarray(left["position_m"]) - np.asarray(right["position_m"])
    return {
        "position_error_m": float(np.linalg.norm(position)),
        "rotation_error_rad": _angular_distance_rad(left["quaternion_wxyz"], right["quaternion_wxyz"]),
    }


def _validate_target(target):
    if not isinstance(target, dict) or target.get("source") not in ("scenario_config_target", "software_fixture"):
        raise ValueError("target_source_unverified")
    if (target.get("frame"), target.get("body")) != ("world", "Link6"):
        raise ValueError("target_frame_mismatch")
    if target.get("certainty", "declared") != "declared":
        raise ValueError("target_position_uncertain")
    for field, length in (("position_m", 3), ("quaternion_wxyz", 4)):
        value = target.get(field)
        if not isinstance(value, (list, tuple)) or len(value) != length or not all(finite_number(v) for v in value):
            raise ValueError("target_pose_incomplete")
    if abs(np.linalg.norm(target["quaternion_wxyz"]) - 1.0) > 1e-9:
        raise ValueError("target_quaternion_not_unit")


class KinematicsChecker:
    """FK, interpolation limits and endpoint validation for explicit offline targets."""

    def __init__(self, robot):
        self.robot = robot

    def _jacobian_diagnostic(self, data, q):
        robot = self.robot
        jac_p, jac_r = np.zeros((3, robot.model.nv)), np.zeros((3, robot.model.nv))
        robot.mj.mj_jacBody(robot.model, data, jac_p, jac_r, robot.ee_body_id)
        J = np.vstack((jac_p, jac_r))[..., robot.qvel_indices[:6]]
        R = data.xmat[robot.ee_body_id].reshape(3, 3)
        fd = np.zeros((6, 6))
        for i in range(6):
            perturb = np.zeros(8)
            perturb[i] = FD_STEP_RAD
            minus = robot.new_static_data(q - perturb)
            plus = robot.new_static_data(q + perturb)
            fd[:3, i] = (plus.xpos[robot.ee_body_id] - minus.xpos[robot.ee_body_id]) / (2 * FD_STEP_RAD)
            dR = (plus.xmat[robot.ee_body_id] - minus.xmat[robot.ee_body_id]).reshape(3, 3) / (2 * FD_STEP_RAD)
            skew = dR @ R.T
            skew = 0.5 * (skew - skew.T)
            fd[3:, i] = [skew[2, 1], skew[0, 2], skew[1, 0]]
        scaled = J.copy()
        scaled[3:, :] *= JACOBIAN_LENGTH_SCALE_M
        singular_values = np.linalg.svd(scaled, compute_uv=False)
        return {
            "scaled_singular_values_m_per_rad": singular_values.tolist(),
            "scaled_condition_number": float(singular_values[0] / singular_values[-1]) if singular_values[-1] else None,
            "near_singular_warning": bool(singular_values[-1] < SINGULAR_WARNING_THRESHOLD_M_PER_RAD),
            "finite_difference_position_jacobian_max_abs_m_per_rad": float(np.max(np.abs(J[:3, :] - fd[:3, :]))),
            "finite_difference_rotation_jacobian_max_abs_rad_per_rad": float(np.max(np.abs(J[3:, :] - fd[3:, :]))),
        }

    def _inputs(self, public_state, path, target, opening_bounds_m):
        if not isinstance(public_state, dict) or public_state.get("state_validity") is not True:
            raise ValueError("public_state_invalid")
        if public_state.get("model_hash") != self.robot.model_hash:
            raise ValueError("public_state_model_hash_mismatch")
        timestamp = public_state.get("state_timestamp")
        if not finite_number(timestamp) or timestamp < 0:
            raise ValueError("public_state_timestamp_invalid")
        if not isinstance(public_state.get("joint_position"), dict) or not isinstance(public_state.get("joint_velocity"), dict):
            raise ValueError("public_state_joint_records_missing")
        q = joint_vector(public_state["joint_position"])
        joint_vector(public_state["joint_velocity"])
        if not isinstance(opening_bounds_m, (list, tuple)) or len(opening_bounds_m) != 2:
            raise ValueError("opening_bounds_missing")
        if not all(finite_number(v) for v in opening_bounds_m) or not 0 <= opening_bounds_m[0] <= opening_bounds_m[1] <= 0.1:
            raise ValueError("opening_bounds_invalid")
        _validate_target(target)
        if not isinstance(path, (list, tuple)) or len(path) < 2:
            raise ValueError("candidate_path_missing_or_too_short")
        times, positions = [], []
        for knot in path:
            if not isinstance(knot, dict) or not isinstance(knot.get("joint_position"), dict):
                raise ValueError("candidate_path_joint_record_missing")
            stamp = knot.get("time_s")
            if not finite_number(stamp):
                raise ValueError("candidate_path_time_invalid")
            times.append(stamp)
            positions.append(joint_vector(knot["joint_position"]))
        if times[0] != 0 or any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError("candidate_path_time_must_start_zero_and_strictly_increase")
        if not np.array_equal(q, positions[0]):
            raise ValueError("candidate_path_start_state_mismatch")
        position_array = np.stack(positions)
        limits = np.asarray([self.robot.joint_bounds[name] for name in JOINTS])
        violations = np.argwhere((position_array < limits[:, 0]) | (position_array > limits[:, 1]))
        if len(violations):
            knot_index, joint_index = violations[0]
            raise ValueError(f"joint_position_limit_violation:knot={knot_index}:{JOINTS[joint_index]}")
        gaps = position_array[:, 7] - position_array[:, 6]
        if np.any((gaps < opening_bounds_m[0]) | (gaps > opening_bounds_m[1])):
            raise ValueError("gripper_opening_limit_violation")
        return times, positions, gaps

    def evaluate(self, public_state, path, target, opening_bounds_m):
        """Evaluate one candidate; output provides geometric evidence for downstream checks."""
        result = {
            "status": "REJECT",
            "scope": PUBLIC_MOTION_SCOPE,
            "model_package_hash": self.robot.model_hash,
            "path_reachable_in_model": False,
            "joint_position_bounds": {name: list(bounds) for name, bounds in self.robot.joint_bounds.items()},
            "monotonic_interpolation": "piecewise_linear_in_public_joint_coordinates",
            "continuous_position_bounds_basis": "affine joint coordinates and signed opening, extrema at segment endpoints",
            "orientation_target_comparison": "quaternion-sign-invariant rotation angle",
            "diagnostic_configuration": {
                "finite_difference_step_rad": FD_STEP_RAD,
                "position_error_tolerance_m": POSE_POSITION_TOL_M,
                "rotation_error_tolerance_rad": POSE_ROTATION_TOL_RAD,
                "jacobian_numerical_tolerance": JACOBIAN_NUMERICAL_TOL,
                "jacobian_rotation_scaling_length_m": JACOBIAN_LENGTH_SCALE_M,
                "sampled_singularity_warning_threshold_m_per_rad": SINGULAR_WARNING_THRESHOLD_M_PER_RAD,
                "provenance": "offline numerical tolerances and diagnostic assumptions",
            },
        }
        try:
            times, positions, gaps = self._inputs(public_state, path, target, opening_bounds_m)
        except (TypeError, ValueError, OverflowError) as error:
            result["reason"] = str(error)
            return result

        result.update(
            target_source=target["source"],
            gripper_opening_bounds_m=list(opening_bounds_m),
            path_min_max_feedback_opening_m=[float(gaps.min()), float(gaps.max())],
            joint_position_limits_pass=True,
            gripper_opening_limits_pass=True,
        )
        diagnostic_samples = list(zip(times, positions)) + [
            (a + (b - a) * 0.5, (left + right) * 0.5)
            for a, b, left, right in zip(times, times[1:], positions, positions[1:])
        ]
        sample_results = []
        for time_s, q in sorted(diagnostic_samples, key=lambda item: item[0]):
            data = self.robot.new_static_data(q)
            pose = self.robot.pose_at_data(data)
            reference = _pose_error(pose, self.robot.reference_fk(q))
            sample_results.append({
                "time_s": time_s,
                "pose": pose,
                "reference_transform_error": reference,
                "jacobian_diagnostics": self._jacobian_diagnostic(data, q),
            })
        position_max = max(row["reference_transform_error"]["position_error_m"] for row in sample_results)
        rotation_max = max(row["reference_transform_error"]["rotation_error_rad"] for row in sample_results)
        jac_p_max = max(row["jacobian_diagnostics"]["finite_difference_position_jacobian_max_abs_m_per_rad"] for row in sample_results)
        jac_r_max = max(row["jacobian_diagnostics"]["finite_difference_rotation_jacobian_max_abs_rad_per_rad"] for row in sample_results)
        endpoint = _pose_error(sample_results[-1]["pose"], target)
        result.update(
            start_pose=sample_results[0]["pose"],
            endpoint_pose=sample_results[-1]["pose"],
            target_pose_error=endpoint,
            max_fk_reference_position_error_m=position_max,
            max_fk_reference_rotation_error_rad=rotation_max,
            max_jacobian_position_fd_error_m_per_rad=jac_p_max,
            max_jacobian_rotation_fd_error_rad_per_rad=jac_r_max,
            any_sampled_singularity_warning=any(row["jacobian_diagnostics"]["near_singular_warning"] for row in sample_results),
            samples=sample_results,
        )
        if position_max > POSE_POSITION_TOL_M or rotation_max > POSE_ROTATION_TOL_RAD or max(jac_p_max, jac_r_max) > JACOBIAN_NUMERICAL_TOL:
            result["reason"] = "numerical_crosscheck_failed"
        elif endpoint["position_error_m"] > POSE_POSITION_TOL_M or endpoint["rotation_error_rad"] > POSE_ROTATION_TOL_RAD:
            result["reason"] = "candidate_endpoint_not_at_declared_target"
        else:
            result.update(status="PASS", reason="offline_geometric_validation_passed", path_reachable_in_model=True)
        return result
