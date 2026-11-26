"""Necessary wrist reach for a registered six-revolute observation chain."""
from functools import lru_cache
import math

import numpy as np
from tf.transformations import quaternion_matrix

from .observation_path_guard import SerialUrdfFk


@lru_cache(maxsize=2)
def _wrist_envelope(description, names):
    if names != tuple('Joint%d' % i for i in range(1, 7)):
        return None
    fk = SerialUrdfFk(description, names, base='base_link', tool='tool0')
    chain = fk.chain
    if ([i for _, i, _ in chain[:6]] != list(range(6))
            or any(i is not None for _, i, _ in chain[6:])):
        return None
    # The first rotation leaves the axial component of the shoulder translation
    # stationary in the base frame. Its perpendicular component sweeps a circle.
    first, _, first_axis = chain[0]
    shoulder = chain[1][0][:3, 3]
    axial_shoulder = np.dot(shoulder, first_axis) * first_axis
    centre = first[:3, 3] + first[:3, :3] @ axial_shoulder
    radius = np.linalg.norm(shoulder - axial_shoulder)
    radius += sum(np.linalg.norm(origin[:3, 3]) for origin, _, _ in chain[2:5])

    # Strip the components parallel to the last joint axis from both sides
    # of that joint. Both components have a known direction in the goal frame
    # even when the joint rotates. The remaining offsets contribute their
    # full lengths, irrespective of joint angles or elbow configuration.
    last, _, last_axis = chain[5]
    axis_in_parent = last[:3, :3] @ last_axis
    suffix = np.eye(4)
    for origin, _, _ in chain[6:]:
        suffix = suffix @ origin
    parent_length = np.dot(last[:3, 3], axis_in_parent)
    tool_length = np.dot(suffix[:3, 3], last_axis)
    radius += np.linalg.norm(last[:3, 3] - parent_length * axis_in_parent)
    radius += np.linalg.norm(suffix[:3, 3] - tool_length * last_axis)
    local_offset = (parent_length + tool_length) * (suffix[:3, :3].T @ last_axis)
    return centre, radius, local_offset, fk.model_sha256


def excluded_observation_pose(description, names, pose, position_tol, axis_tol, angle_tol):
    """Return a diagnostic for a proved exception to reach, otherwise None."""
    tolerances = (position_tol, axis_tol, angle_tol)
    if not all(math.isfinite(v) and v >= 0. for v in tolerances):
        return None
    envelope = _wrist_envelope(description, names)
    if envelope is None:
        return None
    centre, radius, local_offset, digest = envelope
    quat = np.array([getattr(pose.orientation, f) for f in ('x', 'y', 'z', 'w')], dtype=float)
    xyz = np.array([getattr(pose.position, f) for f in ('x', 'y', 'z')], dtype=float)
    norm = np.linalg.norm(quat)
    if not (np.isfinite(norm) and norm > 1.e-9 and np.isfinite(xyz).all()):
        return None
    rotation = quaternion_matrix(quat / norm)[:3, :3]
    distance = float(np.linalg.norm(xyz - rotation @ local_offset - centre))
    # The original terminal FK checks both the total SO(3) angle and each
    # intrinsic XYZ component. The triangle inequality bounds the former by
    # the sum of the latter three. A tool-fixed vector can move by this chord.
    angular_limit = min(math.pi, angle_tol, 3. * axis_tol)
    slack = position_tol + 2. * np.linalg.norm(local_offset) * math.sin(.5 * angular_limit)
    # Include an outward floating-point margin; equality is inconclusive.
    if not all(math.isfinite(value) for value in (distance, radius, slack)):
        return None
    if distance <= radius + slack + 1.e-8 * max(1., radius, distance, slack):
        return None
    return ('OBSERVATION_MODEL_REACH_EXCLUDED: model_sha256=%s '
            'wrist_distance_m=%.9f radius_m=%.9f allowed_slack_m=%.9f'
            % (digest, distance, radius, slack))
