"""Restore public robot observations into fresh MuJoCo state for static feedback only."""

import math

import numpy as np


JOINTS = tuple(f"Joint{i}" for i in range(1, 7)) + ("left_finger", "right_finger")
ACTUATORS = tuple(joint + "_act" for joint in JOINTS)
SOURCE = "mj_forward_static_restoration"


class StateAdapter:
    """Project eight public robot coordinates into the frozen proxy's kinematics."""

    def __init__(self, mj, model, model_hash):
        if not isinstance(model_hash, str) or len(model_hash) != 64:
            raise ValueError("Expected a verified model bundle hash")
        self._mj = mj
        self._model = model
        self.model_hash = model_hash
        joint_ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name) for name in JOINTS]
        actuator_ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, name) for name in ACTUATORS]
        if min(joint_ids + actuator_ids) < 0:
            raise ValueError("Frozen public joint/actuator names are absent")
        self.joint_ids = np.asarray(joint_ids, dtype=np.int64)
        self.qpos_index = model.jnt_qposadr[self.joint_ids].copy()
        self.qvel_index = model.jnt_dofadr[self.joint_ids].copy()
        self.actuator_ids = np.asarray(actuator_ids, dtype=np.int64)
        self._public_joint_mask = np.zeros(model.nq, dtype=bool)
        self._public_joint_mask[self.qpos_index] = True
        self._public_dof_mask = np.zeros(model.nv, dtype=bool)
        self._public_dof_mask[self.qvel_index] = True
        if (len(set(self.qpos_index)) != 8 or len(set(self.qvel_index)) != 8
                or not np.array_equal(model.actuator_trnid[self.actuator_ids, 0], self.joint_ids)):
            raise ValueError("Frozen actuator-to-public-joint mapping changed")
        self._callback_getters = (
            mj.get_mjcb_control, mj.get_mjcb_passive, mj.get_mjcb_contactfilter, mj.get_mjcb_sensor,
            mj.get_mjcb_act_dyn, mj.get_mjcb_act_gain, mj.get_mjcb_act_bias, mj.get_mjcb_time,
        )
        self._clear_callbacks()
        self.static_forward_calls = 0
        self.ctrl_unchanged_checks = 0

    def _clear_callbacks(self):
        if any(callback_getter() is not None for callback_getter in self._callback_getters):
            raise RuntimeError("Static feedback refuses a MuJoCo process with runtime callbacks")

    def _static_data(self, position, velocity, sim_time, physics_step):
        position = np.asarray(position, dtype=float)
        velocity = np.asarray(velocity, dtype=float)
        if (position.shape != (8,) or velocity.shape != (8,)
                or not np.isfinite(position).all() or not np.isfinite(velocity).all()):
            raise ValueError("Exactly eight finite public positions and velocities are required")
        if (type(sim_time) not in (float, int) or not math.isfinite(sim_time) or sim_time < 0
                or type(physics_step) is not int or physics_step < 0
                or abs(sim_time - physics_step * self._model.opt.timestep) > 1e-8):
            raise ValueError("Captured timestamp does not match frozen physics index")
        self._clear_callbacks()
        data = self._mj.MjData(self._model)
        ctrl_before = data.ctrl.copy()
        hidden_pos_before = data.qpos[~self._public_joint_mask].copy()
        hidden_vel_before = data.qvel[~self._public_dof_mask].copy()
        mocap_before = (data.mocap_pos.copy(), data.mocap_quat.copy())
        data.qpos[self.qpos_index] = position
        data.qvel[self.qvel_index] = velocity
        data.time = sim_time
        self._mj.mj_forward(self._model, data)
        self.static_forward_calls += 1
        if (not np.array_equal(data.ctrl, ctrl_before)
                or not np.array_equal(data.qpos[~self._public_joint_mask], hidden_pos_before)
                or not np.array_equal(data.qvel[~self._public_dof_mask], hidden_vel_before)
                or not np.array_equal(data.mocap_pos, mocap_before[0])
                or not np.array_equal(data.mocap_quat, mocap_before[1])
                or not np.array_equal(data.qpos[self.qpos_index], position)
                or not np.array_equal(data.qvel[self.qvel_index], velocity)
                or data.time != sim_time):
            raise RuntimeError("Static forward mutated protected state or control")
        self._clear_callbacks()
        self.ctrl_unchanged_checks += 1
        return data

    def restore(self, position, velocity, sim_time, physics_step):
        """Return the strict public schema. Never expose model-internal contact or force."""
        data = self._static_data(position, velocity, sim_time, physics_step)
        q = data.qpos[self.qpos_index]
        v = data.qvel[self.qvel_index]
        length = data.actuator_length[self.actuator_ids]
        rate = data.actuator_velocity[self.actuator_ids]
        body = data.body("Link6")
        if not all(np.isfinite(a).all() for a in (body.xpos, body.xquat, length, rate)):
            raise ValueError("Non-finite static feedback")
        return {
            "sim_time": sim_time,
            "physics_step": physics_step,
            "joint_position": dict(zip(JOINTS, q.tolist())),
            "joint_velocity": dict(zip(JOINTS, v.tolist())),
            "end_effector_pose": {
                "position_m": body.xpos.tolist(),
                "quaternion_wxyz": body.xquat.tolist(),
                "frame": "Link6",
            },
            "gripper_opening_feedback": float(q[7] - q[6]),
            "gripper_velocity_feedback": float(v[7] - v[6]),
            "actuator_feedback": {
                "position": dict(zip(ACTUATORS, length.tolist())),
                "velocity": dict(zip(ACTUATORS, rate.tolist())),
                "command_echo": None,
                "effort": None,
                "independent_sensor_valid": False,
            },
            "state_timestamp": sim_time,
            "state_validity": True,
            "model_hash": self.model_hash,
            "source": SOURCE,
        }

    def finger_mesh_gap_for_audit(self, position, velocity, sim_time, physics_step):
        """Measure signed projected separation of the two collision mesh envelopes.

        This offline metric is never delivered to the bridge or used as clearance.
        """
        data = self._static_data(position, velocity, sim_time, physics_step)
        model = self._model
        axis = data.xaxis[self.joint_ids[7]].copy()
        axis /= np.linalg.norm(axis)
        limits = []
        for body_name in ("Link7", "Link8"):
            body_id = self._mj.mj_name2id(model, self._mj.mjtObj.mjOBJ_BODY, body_name)
            ids = [i for i in range(model.ngeom) if model.geom_bodyid[i] == body_id
                   and model.geom_contype[i] != 0]
            if len(ids) != 1 or model.geom_type[ids[0]] != self._mj.mjtGeom.mjGEOM_MESH:
                raise ValueError("Unexpected finger collision mesh topology")
            geom_id = ids[0]
            mesh_id = model.geom_dataid[geom_id]
            start = model.mesh_vertadr[mesh_id]
            stop = start + model.mesh_vertnum[mesh_id]
            rotation = data.geom_xmat[geom_id].reshape(3, 3)
            projected = model.mesh_vert[start:stop] @ (rotation.T @ axis) + data.geom_xpos[geom_id] @ axis
            limits.append((float(projected.min()), float(projected.max())))
        return limits[1][0] - limits[0][1]
