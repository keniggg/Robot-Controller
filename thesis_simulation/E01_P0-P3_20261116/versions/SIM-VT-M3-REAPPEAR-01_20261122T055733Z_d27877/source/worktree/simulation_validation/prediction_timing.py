"""Original controller retiming for detached prediction references.

Only time changes. The production spline and per-joint limits are imported;
this module has no model, world truth, transport or motion authority.
"""
import math
import numpy as np


def retime_prediction_segment(start, end, original_duration, params):
    """Apply the same source contract to a two-point stationary quintic."""
    from genpy import Duration
    from moveit_msgs.msg import RobotTrajectory
    from .trajectory_component import ARM, hold_point, retime_with_source_controller
    a, b = np.asarray(start, float), np.asarray(end, float)
    if (a.shape != (6,) or b.shape != (6,) or not np.isfinite(a).all()
            or not np.isfinite(b).all() or not math.isfinite(original_duration)
            or original_duration <= 0.):
        raise ValueError('finite prediction segment required')
    plan = RobotTrajectory(); plan.joint_trajectory.joint_names = list(ARM)
    initial, final = hold_point(a), hold_point(b)
    ns = round(original_duration*1e9)
    final.time_from_start = Duration(ns//10**9, ns%10**9)
    plan.joint_trajectory.points = [initial, final]
    timed, audit, limits = retime_with_source_controller(plan, initial, params)
    if [p.positions for p in timed.joint_trajectory.points] != [a.tolist(), b.tolist()]:
        raise ValueError('source retiming changed segment endpoints')
    return timed.joint_trajectory.points[-1].time_from_start.to_sec(), audit, limits


def retime_prediction_reference(alphas, positions, timestep, params):
    from genpy import Duration
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from .trajectory_component import ARM, SourceSpline, hold_point, retime_with_source_controller
    a, q = np.asarray(alphas, float), np.asarray(positions, float)
    if (a.ndim != 1 or len(a) < 2 or q.shape != (len(a), 6)
            or not np.isfinite(q).all() or not np.isfinite(a).all()
            or a[0] != 0. or a[-1] != 1. or np.any(np.diff(a) <= 0.)
            or not math.isfinite(timestep) or timestep <= 0.):
        raise ValueError('finite monotonic prediction reference required')
    plan = RobotTrajectory()
    plan.joint_trajectory.joint_names = list(ARM)
    for i, values in enumerate(q):
        ns = round(i*timestep*1e9)
        plan.joint_trajectory.points.append(JointTrajectoryPoint(positions=values.tolist(),
            time_from_start=Duration(ns//10**9, ns%10**9)))
    timed, audit, limits = retime_with_source_controller(plan, hold_point(q[0]), params)
    points = timed.joint_trajectory.points
    # No geometric edits, insertion or deletion are permitted by this adapter.
    if len(points) != len(q) or not np.array_equal(np.asarray([p.positions for p in points]), q):
        raise ValueError('source retiming changed prediction path')
    spline = SourceSpline(timed, hold_point(q[0]), limits)
    times = np.arange(math.ceil(spline.duration/timestep)+1)*timestep
    samples = np.asarray([spline.sample(float(t))[0] for t in times])
    knots = np.asarray([p.time_from_start.to_sec() for p in points])
    mapped_alpha = np.interp(times, knots, a)
    peak = np.max(np.abs(np.diff(samples, axis=0)), axis=0)/timestep
    ordered_limits = [limits[name] for name in ARM]
    if np.any(peak > np.asarray(ordered_limits)+1e-9):
        raise ValueError('resampled source prediction reference exceeds per-joint limits')
    return mapped_alpha, samples, dict(source_controller_audit=audit,
        source_spline_velocity_audit=spline.velocity_audit, velocity_limits_rad_s=ordered_limits,
        original_duration_sec=(len(q)-1)*timestep, retimed_duration_sec=spline.duration,
        sampled_duration_sec=float(times[-1]), maximum_per_joint_sampled_speed_rad_s=peak.tolist(),
        original_waypoints_preserved=True, timestep_unchanged=True,
        full_task_or_sdk_execution_qualified=False)
