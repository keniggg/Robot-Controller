"""Diagnose a timed offline path without authorizing commands or simulating dynamics."""
import math

JOINTS = tuple("Joint" + str(i) for i in range(1, 7)) + ("left_finger", "right_finger")


def path_diagnostics(path, initial_joint_velocity):
    times = [float(knot["time_s"]) for knot in path]
    if len(times) < 2 or times[0] != 0.0 or not all(map(math.isfinite, times)):
        raise ValueError("path requires at least two finite relative times starting at zero")
    increments = [b - a for a, b in zip(times, times[1:])]
    if min(increments) <= 0.0:
        raise ValueError("path time must advance strictly")
    positions = [
        {name: float(knot["joint_position"][name]) for name in JOINTS} for knot in path
    ]
    if not all(math.isfinite(value) for point in positions for value in point.values()):
        raise ValueError("nonfinite joint position")
    velocities = [
        {name: (right[name] - left[name]) / elapsed for name in JOINTS}
        for left, right, elapsed in zip(positions, positions[1:], increments)
    ]
    start_velocity = {name: float(initial_joint_velocity[name]) for name in JOINTS}
    if not all(map(math.isfinite, start_velocity.values())):
        raise ValueError("nonfinite public joint velocity")
    jumps = {
        name: max(abs(right[name] - left[name])
                  for left, right in zip([start_velocity] + velocities, velocities))
        for name in JOINTS
    }
    values = [velocity["right_finger"] - velocity["left_finger"] for velocity in velocities]
    return {
        "definition": "reference path secants only; measured servo response unavailable",
        "duration_s": times[-1], "segments": len(velocities),
        "peak_absolute_reference_path_velocity": {
            name: max(abs(segment[name]) for segment in velocities) for name in JOINTS
        },
        "max_reference_velocity_discontinuity_from_public_start_and_interior_knots": jumps,
        "piecewise_linear_path_classical_acceleration_bound_at_knots": None,
        "opening_reference_rate_range_m_s": [min(values), max(values)],
    }


def evaluate_dynamics(robot, public_state, path):
    """Return an independent refusal even when geometric checks pass."""
    diagnostics = None
    input_error = None
    try:
        diagnostics = path_diagnostics(path, public_state["joint_velocity"])
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        input_error = str(error)
    return {
        "status": "BLOCKED",
        "reason_codes": [
            "NO_TRUSTED_JOINT_RATE_OR_ACCELERATION_BOUNDS",
            "NO_TRUSTED_GRIPPER_RATE_BOUND",
            "NO_VALIDATED_TRACKING_ERROR_OR_DYNAMIC_STOP_ENVELOPE",
            "NO_EXECUTION_FEEDBACK_TIMING_EVIDENCE",
        ],
        "source": "independent_offline_servo_analysis",
        "joint_velocity_bounds": None, "joint_acceleration_bounds": None,
        "gripper_velocity_bounds": None, "dynamic_stop_time_s": None,
        "dynamic_stop_distance": None, "position_tracking_error_bounds": None,
        "reference_path_diagnostics": diagnostics, "path_input_error": input_error,
        "physical_acceptance": False,
    }
