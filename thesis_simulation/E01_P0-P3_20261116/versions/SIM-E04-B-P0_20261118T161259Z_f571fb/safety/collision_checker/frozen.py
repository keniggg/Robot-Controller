"""Static frozen-model geometry and articulated pair-displacement envelopes."""

from dataclasses import dataclass
import hashlib
from itertools import combinations, product
import json
import math

import numpy as np

from safety.kinematics_checker import JOINTS, joint_vector

from .swept import PairGap, PairMotion, swept_check

FINGERS = frozenset(("Link7", "Link8"))
SCENE_SOURCE = "scenario_config_target"


def canonical_sha256(value):
    contents = json.dumps(value, sort_keys=True, ensure_ascii=False,
                          separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(contents).hexdigest()


@dataclass
class Shape:
    geom_id: int
    name: str
    body: str
    kind: str
    local_vertices: np.ndarray
    radius_m: float
    motion_weights: np.ndarray


class FrozenCollisionChecker:
    """Issue scoped geometry verdicts only, with incomplete scene coverage blocked."""

    proof_scope = "frozen_MuJoCo_convex_collision_geometries_piecewise_affine_configuration"
    _supported_model_hash = "8ca4b71d7babe06a29414deaabdc3388550678127aafec7ab1cdf30aadff4b73"

    def __init__(self, frozen_robot, scene_config):
        self.robot = frozen_robot
        self.model = frozen_robot.model
        self.mj = frozen_robot.mj
        self.scene_hash = canonical_sha256(scene_config)
        self.config = json.loads(json.dumps(scene_config))
        self.model_hash = frozen_robot.model_hash
        if self.model_hash != self._supported_model_hash:
            raise ValueError("Unsupported model for the reviewed geometry scope")
        self.joint_ids = {
            int(self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_JOINT, name)): i
            for i, name in enumerate(JOINTS)
        }
        self.joint_bounds = self.model.jnt_range[list(self.joint_ids)].copy()
        self.slide_kind = int(self.mj.mjtJoint.mjJNT_SLIDE)
        self.hinge_kind = int(self.mj.mjtJoint.mjJNT_HINGE)
        self.geometries = self._read_geometries()
        self.pairs, self.structural_pairs = self._read_pairs()
        self.shape_pairs = [(a, b) for _, a, b in self.pairs]
        self.sweeps = [
            PairMotion(label, tuple(self.geometries[a].motion_weights + self.geometries[b].motion_weights))
            for label, a, b in self.pairs
        ]
        self.configuration_error = self._check_scene_config()

    def _name(self, typ, index):
        return self.mj.mj_id2name(self.model, typ, int(index))

    def _motion_weights(self, geom, own_radius):
        """Bound point radius to each revolute pivot using downstream offset sums."""
        m = self.model
        reach = float(np.linalg.norm(m.geom_pos[geom])) + own_radius
        weights = np.zeros(len(JOINTS))
        body = int(m.geom_bodyid[geom])
        while body > 0:
            first, count = int(m.body_jntadr[body]), int(m.body_jntnum[body])
            if count > 1:
                raise ValueError("No articulated sweep bound for a multi-joint body")
            if count:
                i = self.joint_ids.get(first)
                if i is None:
                    raise ValueError("Movable robot shape depends on non-public coordinates")
                kind = int(m.jnt_type[first])
                anchor = float(np.linalg.norm(m.jnt_pos[first]))
                if kind == self.hinge_kind:
                    weights[i] = reach + anchor
                    reach += 2 * anchor
                elif kind == self.slide_kind:
                    axis_norm = float(np.linalg.norm(m.jnt_axis[first]))
                    weights[i] = axis_norm
                    q_ref = float(m.qpos0[m.jnt_qposadr[first]])
                    reach += axis_norm * float(np.max(np.abs(m.jnt_range[first] - q_ref)))
                else:
                    raise ValueError("Unsupported joint in articulated geometry bound")
            reach += float(np.linalg.norm(m.body_pos[body]))
            body = int(m.body_parentid[body])
        return weights

    def _read_geometries(self):
        m = self.model
        geometry_types = {
            int(self.mj.mjtGeom.mjGEOM_MESH): "mesh",
            int(self.mj.mjtGeom.mjGEOM_BOX): "box",
            int(self.mj.mjtGeom.mjGEOM_PLANE): "plane",
        }
        output = {}
        for i in range(m.ngeom):
            if not (m.geom_contype[i] or m.geom_conaffinity[i]):
                continue
            body = self._name(self.mj.mjtObj.mjOBJ_BODY, m.geom_bodyid[i])
            kind = geometry_types.get(int(m.geom_type[i]))
            name = self._name(self.mj.mjtObj.mjOBJ_GEOM, i)
            vertices = np.zeros((1, 3))
            if kind == "mesh":
                mesh_id = int(m.geom_dataid[i])
                mesh_name = self._name(self.mj.mjtObj.mjOBJ_MESH, mesh_id)
                name = name or mesh_name
                start = int(m.mesh_vertadr[mesh_id])
                stop = start + int(m.mesh_vertnum[mesh_id])
                vertices = m.mesh_vert[start:stop].astype(float)
            elif kind == "box":
                vertices = np.array(list(product((-1, 1), repeat=3)), dtype=float) * m.geom_size[i]
            elif kind != "plane":
                raise ValueError("Frozen collision shape lacks a compatible enclosure")
            if not name or not body or not np.isfinite(vertices).all():
                raise ValueError("Frozen collision geometry is incomplete")
            radius = float(np.linalg.norm(vertices, axis=1).max())
            weights = (
                np.zeros(len(JOINTS)) if body in {"diagnostic_target", "detected_support"}
                else self._motion_weights(i, radius)
            )
            output[i] = Shape(i, name, body, kind, vertices, radius, weights)
        return output

    def _read_pairs(self):
        geometries = self.geometries
        robot = [i for i, g in geometries.items() if g.body not in {"diagnostic_target", "detected_support"}]
        support = [i for i, g in geometries.items() if g.body == "detected_support"]
        target = [i for i, g in geometries.items() if g.body == "diagnostic_target"]
        if len(robot) != 10 or len(support) != 1 or len(target) != 1:
            raise ValueError("Frozen collision geom count/scope mismatch")
        self.support_id, self.target_id = support[0], target[0]
        pairs, structural = [], []

        def add(a, b, group):
            g1, g2 = geometries[a], geometries[b]
            named = group + ":" + g1.name + "~" + g2.name
            if g1.body == g2.body:
                structural.append({"pair": named, "reason": "same_rigid_body"})
            else:
                pairs.append((named, a, b))

        for a, b in combinations(robot, 2):
            add(a, b, "robot_self")
        for a in robot:
            finger = geometries[a].body in FINGERS
            add(a, support[0], "finger_tabletop_plane" if finger else "arm_tabletop_plane")
            add(a, target[0], "finger_target_proxy" if finger else "arm_target_proxy")
        return pairs, structural

    def _check_scene_config(self):
        config = self.config
        if config.get("model_package_hash") != self.model_hash:
            return "MODEL_HASH_MISMATCH"
        if config.get("scene_source") != "frozen_model_scenario_config":
            return "COLLISION_DATA_MISSING"
        if config.get("candidate_interpolation") != "piecewise_affine_joint_coordinates":
            return "UNSUPPORTED_INTERPOLATION"
        try:
            target = config["target_proxy"]
            support = config["tabletop_proxy"]
            if target["source"] != SCENE_SOURCE or target["pose_certain_for_scope"] is not True:
                return "TARGET_POSE_UNCERTAIN"
            m = self.model
            target_id = int(m.geom_bodyid[self.target_id])
            support_id = int(m.geom_bodyid[self.support_id])
            if (self.geometries[self.target_id].name != target["geometry"]
                    or self.geometries[self.support_id].name != support["geometry"]):
                return "COLLISION_DATA_MISSING"
            for position, quaternion, body in (
                (target["position_m"], target["quaternion_wxyz"], target_id),
                (support["position_m"], support["quaternion_wxyz"], support_id),
            ):
                if (np.asarray(position).shape != (3,) or np.asarray(quaternion).shape != (4,)
                        or not np.allclose(position, m.body_pos[body], atol=1e-12, rtol=0)
                        or not np.allclose(quaternion, m.body_quat[body], atol=1e-12, rtol=0)):
                    return "SCENE_POSE_MISMATCH"
            p = config["sweep_policy"]
            if (not math.isfinite(p["uncertainty_margin_m"]) or p["uncertainty_margin_m"] < 0.001
                    or not math.isfinite(p["numerical_allowance_m"]) or p["numerical_allowance_m"] < 1e-7
                    or type(p["max_subdivision_depth"]) is not int or not 0 <= p["max_subdivision_depth"] <= 24
                    or type(p["max_queries"]) is not int or not 1 <= p["max_queries"] <= 5000
                    or not math.isfinite(p["timeout_s"]) or not 0 < p["timeout_s"] <= 120):
                return "COLLISION_DATA_MISSING"
        except (KeyError, ValueError, TypeError):
            return "COLLISION_DATA_MISSING"
        return None

    def _world_shapes(self, data):
        positions = {}
        for i, shape in self.geometries.items():
            center, rotation = data.geom_xpos[i], data.geom_xmat[i].reshape(3, 3)
            positions[i] = center, rotation, shape.local_vertices @ rotation.T + center
        return positions

    def _gap(self, data, poses, a, b):
        first, second = self.geometries[a], self.geometries[b]
        p1, r1, v1 = poses[a]
        p2, r2, v2 = poses[b]
        if second.kind == "plane":
            d = float(np.min((v1 - p2) @ r2[:, 2]))
            return PairGap(d, max(0.0, -d), "static_all_vertices_to_plane")
        line = np.zeros(6)
        static_distance = float(self.mj.mj_geomDistance(self.model, data, a, b, 5., line))
        axes = np.vstack((r1.T, r2.T, p2 - p1, line[3:] - line[:3]))
        magnitudes = np.linalg.norm(axes, axis=1)
        keep = np.isfinite(magnitudes) & (magnitudes > 1e-10)
        if not keep.any() or not math.isfinite(static_distance):
            return None
        axes = axes[keep] / magnitudes[keep, None]
        s1, s2 = v1 @ axes.T, v2 @ axes.T
        gap = float(np.max(np.maximum(s2.min(axis=0) - s1.max(axis=0),
                                      s1.min(axis=0) - s2.max(axis=0))))
        # The native distance never forms a clearance lower bound. Only a
        # separating projection of full vertex sets is used for acceptance.
        # A native overlap veto is retained as a conservative diagnostic.
        return PairGap(gap, max(0.0, -static_distance), "static_mujoco_signed_distance")

    def pointwise(self, joint_position):
        data = self.robot.new_static_data(joint_position)
        for i, field in ((self.target_id, "target_proxy"), (self.support_id, "tabletop_proxy")):
            item = self.config[field]
            if not np.allclose(data.geom_xpos[i], item["position_m"], atol=1e-12, rtol=0):
                return None
            rotated = np.empty(9)
            self.mj.mju_quat2Mat(rotated, np.asarray(item["quaternion_wxyz"], dtype=float))
            if not np.allclose(data.geom_xmat[i], rotated, atol=1e-12, rtol=0):
                return None
        poses = self._world_shapes(data)
        return [self._gap(data, poses, a, b) for a, b in self.shape_pairs]

    def coverage_inventory(self):
        return {
            "geometry": {
                str(i): {"name": s.name, "body": s.body, "type": s.kind, "vertex_count": len(s.local_vertices),
                         "local_enclosing_radius_m": s.radius_m,
                         "body_displacement_bound_per_coordinate": dict(zip(JOINTS, s.motion_weights.tolist())),
                         "contype": int(self.model.geom_contype[i]),
                         "conaffinity": int(self.model.geom_conaffinity[i])}
                for i, s in self.geometries.items()
            },
            "pair_counts": {group: sum(name.startswith(group + ":") for name, _, _ in self.pairs)
                            for group in ("robot_self", "arm_tabletop_plane", "finger_tabletop_plane",
                                          "finger_target_proxy", "arm_target_proxy")},
            "evaluated_pairs": [name for name, _, _ in self.pairs],
            "same_rigid_body_pairs_excluded": self.structural_pairs,
            "frozen_model_body_contact_exclude_count": int(self.model.nexclude),
            "frozen_model_contact_filters_are_not_used_to_omit_diagnostic_pairs": True,
            "frozen_model_parent_filter_enabled": not bool(
                int(self.model.opt.disableflags) & int(self.mj.mjtDisableBit.mjDSBL_FILTERPARENT)
            ),
            "remaining_scene_unknowns": [
                "support_table_edges_legs_surrounds_and_mount_interface",
                "independent_finger_electronic_skin_geometry",
                "independent_target_pose_uncertainty_from_vision",
                "controller_path_tracking_and_dynamic_clearance",
            ],
        }

    def evaluate(self, public_state, path):
        try:
            input_hashes = {"start_state_hash": canonical_sha256(public_state), "path_hash": canonical_sha256(path)}
        except (TypeError, ValueError):
            input_hashes = {"start_state_hash": None, "path_hash": None}
        receipt = {
            "trial_kind": "frozen_model_offline_geometry_query",
            "proof_scope": self.proof_scope,
            "model_package_hash": self.model_hash, "scene_hash": self.scene_hash, **input_hashes,
            "minimum_collision_clearance": None, "collision_uncertainty_margin": None,
            "full_scene_coverage": False, "motion_permission_granted": False,
        }

        def fail(reason):
            return {**receipt, "status": "BLOCKED", "reason": reason}

        if self.configuration_error:
            return fail(self.configuration_error)
        if input_hashes["start_state_hash"] is None or not isinstance(public_state, dict):
            return fail("STATE_MISSING_OR_INVALID")
        if public_state.get("model_hash") != self.model_hash:
            return fail("MODEL_HASH_MISMATCH")
        if public_state.get("state_validity") is not True:
            return fail("STATE_MISSING_OR_INVALID")
        try:
            if not isinstance(path, list) or len(path) < 2:
                return fail("PATH_MISSING_OR_INVALID")
            if any(type(knot["time_s"]) not in {float, int}
                   or not isinstance(knot["joint_position"], dict) for knot in path):
                return fail("PATH_MISSING_OR_INVALID")
            knots = [(float(knot["time_s"]), joint_vector(knot["joint_position"])) for knot in path]
            if not isinstance(public_state["joint_position"], dict):
                return fail("STATE_MISSING_OR_INVALID")
            start = joint_vector(public_state["joint_position"])
        except (KeyError, ValueError, TypeError):
            return fail("PATH_OR_STATE_MISSING_OR_INVALID")
        if not np.array_equal(start, knots[0][1]):
            return fail("START_STATE_MISMATCH")
        if knots[0][0] != 0 or not all(math.isfinite(t) and np.isfinite(q).all() for t, q in knots):
            return fail("PATH_MISSING_OR_INVALID")
        if any((q < self.joint_bounds[:, 0]).any() or (q > self.joint_bounds[:, 1]).any() for _, q in knots):
            return fail("JOINT_POSITION_LIMIT")
        p = self.config["sweep_policy"]
        result = swept_check(knots, self.sweeps, self.pointwise,
                             margin_m=p["uncertainty_margin_m"], numerical_allowance_m=p["numerical_allowance_m"],
                             max_depth=p["max_subdivision_depth"], max_queries=p["max_queries"],
                             timeout_s=p["timeout_s"])
        if result["status"] == "PASS":
            result.update({"scoped_sweep_status": "PASS",
                           "scoped_minimum_clearance_m": result["minimum_collision_clearance"],
                           "status": "BLOCKED", "reason": "FULL_SCENE_GEOMETRY_UNVERIFIED",
                           "minimum_collision_clearance": None})
        return {**receipt, **result}
