"""Compare only the pregrasp velocity cap on the recorded observation path."""
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import rosbag
from moveit_msgs.msg import RobotTrajectory
from alicia_flexible_grasp.robot.observation_path_guard import validate_observation_trajectory_velocity
from alicia_flexible_grasp.robot.pregrasp_timing import unknown_pregrasp_velocity_limits
from alicia_flexible_grasp.robot.strict_collinear_timing import smooth_strict_collinear, validate_collinear_refinement

record, output = map(Path, sys.argv[1:])
attempt = json.loads((record / "current_pair_attempt.json").read_text())
topic = "/alicia_controller/follow_joint_trajectory/goal"
with rosbag.Bag(str(record / "keyframes.bag"), "r") as bag:
    goals = [m for _, m, _ in bag.read_messages(topics=[topic])]
assert len(goals) == 1 and goals[0].goal_id.id == "/motion_gateway-1-1795582760.502"
original = RobotTrajectory(joint_trajectory=deepcopy(goals[0].goal.trajectory))
tr = original.joint_trajectory
# Reconstruct only timing on the stored path. The original checked start
# positions are the stationary baseline for the offline polynomial proof.
stationary = SimpleNamespace(positions=list(tr.points[0].positions), velocities=[0.] * 6,
                             accelerations=[0.] * 6)
stamp_ns = tr.header.stamp.to_nsec()
before = tr.points[-1].time_from_start.to_sec()
cases = {}
for setting in (.04, .03):
    capped_axes = unknown_pregrasp_velocity_limits(attempt["selection"],
                      {"enabled": True, "joint_velocity_rad_s": setting}, .08)
    caps = {name: capped_axes.get(name, .08) for name in tr.joint_names}
    candidate = smooth_strict_collinear(original, caps, minimum_duration=3.)
    assert candidate is not None
    geometry = validate_collinear_refinement(original, candidate)
    assert [list(p.positions) for p in candidate.joint_trajectory.points] == [
        list(p.positions) for p in tr.points]
    velocity = validate_observation_trajectory_velocity(
        candidate, stationary, caps, scheduled_start_ns=stamp_ns)
    cases[str(setting)] = dict(duration_sec=candidate.joint_trajectory.points[-1].time_from_start.to_sec(),
                               velocity_bounds_rad_s=velocity["maximum_certified_speed_bound_rad_s"],
                               caps_rad_s=caps, geometry=geometry,
                               derivative_intervals=velocity["interval_checks"])
assert math.isclose(cases["0.04"]["duration_sec"], before, rel_tol=1e-7)
assert cases["0.03"]["duration_sec"] > before
payload = dict(source_bag=str(record / "keyframes.bag"), goal_id=goals[0].goal_id.id,
               actual_original_command_duration_sec=before, cases=cases,
               offline_only=True, measured_vibration=False, candidate_sent=False)
with output.open("x") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
print(json.dumps(payload, ensure_ascii=False))
