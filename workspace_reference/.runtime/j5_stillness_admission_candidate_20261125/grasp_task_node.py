#!/usr/bin/env python3
from copy import deepcopy
from alicia_flexible_grasp.robot.direct_contact_authority import (
    StartedDirectContactTaskBudget, authority_bindings)
from alicia_flexible_grasp.grasp.gripper_close_contract import fixed_close_contract, bind_simulated_fixed_close
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
import itertools
import io
import json
import math
import os
import re
import tempfile
import threading
import time
import numpy as np
import rospy
from geometry_msgs.msg import PoseArray, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp_supervisor.msg import (
    Grasp6DPlan,
    GraspState,
    NearFieldPlanningPhase,
    ObjectGeometry,
    ObjectPose,
    TactileState,
)
from alicia_flexible_grasp_supervisor.srv import (
    CheckPoseSequence,
    CompensatePregrasp,
    SetFloat,
    SetTargetPose,
    SetTargetPoseResponse,
    StartGrasp,
    StartGraspResponse,
    StopGrasp,
    StopGraspResponse,
    TriggerZero,
    TriggerZeroResponse,
)
from alicia_flexible_grasp.grasp.grasp_state_machine import GraspStages, STATE_NAMES
from alicia_flexible_grasp.grasp.contact_execution import (
    plan_contact_evaluator, plan_aperture_evaluator, plan_current_stage_cad_evaluator,
    contact_stage_next_path_contract,
)
from alicia_flexible_grasp.grasp.contact_evidence import decode_contact_evidence
from alicia_flexible_grasp.grasp.contact_height_margin import (
    plan_contact_height_margin, contact_height_evidence_limit)
from alicia_flexible_grasp.grasp.grasp_pose_generator import make_pregrasp_pose, make_lift_pose
from alicia_flexible_grasp.grasp.observation_range_correction import (
    select_observation_camera_correction_distance,
)
from alicia_flexible_grasp.grasp.observation_working_volume import (
    ObservationWorkingVolumeError, observation_obb_corners,
    validate_observation_working_volume,
)
from alicia_flexible_grasp.robot.observation_view_limits import (
    DEFAULT_OBSERVATION_VIEW_PARAMETERS, effective_observation_view_limits,
    read_observation_view_parameters,
)
from alicia_flexible_grasp.grasp.gripper_geometry import (
    ANALYTICAL_FINGER_BOX_PADDING_XYZ_M,
    ANALYTICAL_FINGER_SIZE_XYZ_M,
    ANALYTICAL_GRIPPER_MODEL_NAME,
    ANALYTICAL_JAW_CLEARANCE_EACH_SIDE_M,
    ANALYTICAL_MAX_INNER_GAP_M,
    ANALYTICAL_PALM_SIZE_XYZ_M,
    ANALYTICAL_SUPPORT_CLEARANCE_M,
    GripperGeometry,
    evaluate_open_gripper_observation_envelope,
    gripper_box_centers,
)
from alicia_flexible_grasp.grasp.rich_plan_integrity import (
    compute_plan_id,
    float32_wire_value,
    plan_id_matches_content,
    pose_values,
    required_open_width_is_valid,
    is_silhouette_observation_plan,
    is_independent_observation_plan,
    validate_independent_observation_plan,
    stamp_nanoseconds as _stamp_nanoseconds,
    stamp_seconds as _stamp_seconds,
    strict_plan_id_equal,
    validate_candidate_model_width,
    validate_finite_pose,
    validate_plan_header_binding,
    validate_rich_geometry,
    validate_refinement_evidence,
    refinement_registration_policy,
)
from alicia_flexible_grasp.robot.planning_feedback import (
    is_orientation_fallback_message,
    is_position_only_fallback_message,
    orientation_fallback_rejection_message,
    position_only_rejection_message,
)
from alicia_flexible_grasp.vision.multiview_surface import support_offset_diagnostic
from alicia_flexible_grasp.robot.stationary_following import (
    ARM_NAMES, SerialUrdfFk, stationary_following_error, accepted_stationary_window,
)
from alicia_flexible_grasp.vision.target_observation import validate_track_id
from alicia_flexible_grasp.vision.mujoco_digital_twin_client import (
    MujocoDigitalTwinClient,
    build_mujoco_payload,
    validate_mujoco_gate_response,
    mujoco_lift_gate_enabled,
)
try:
    import tf2_ros
except Exception:
    tf2_ros = None


@dataclass(frozen=True)
class PlanValidationResult:
    ok: bool
    code: str = ''
    reason: str = ''
    age_sec: float = float('inf')
    # Only a result from the current request can terminate a one-shot wait.
    # An old cached Preview must remain non-authoritative while new data arrives.
    terminal_for_request: bool = False


class _MeasuredApertureRejected(ValueError):
    """A failed fresh aperture check must never enter a physical callback."""
    def __init__(self, report):
        self.report = report
        super().__init__(report.get('reason', 'measured aperture rejected'))


# ``CheckPoseSequence`` predates the richer MoveIt metrics and only exposes a
# failure code as a string.  Keep final-refinement diagnostics within the
# task's public vocabulary; an arbitrary service string must never become a
# safety/state-machine code.
_FINAL_REFINE_MOVEIT_FAILURE_CODES = frozenset(
    (
        'MOVEIT_CHECK_ERROR',
        'MOVEIT_TIMEOUT',
        'MOVEIT_UNREACHABLE',
    )
)


def _plan_target_track_id(plan):
    """Read a non-semantic identity bound to both copies in the rich plan."""
    track = validate_track_id(getattr(plan, 'target_track_id', None))
    geometry_track = validate_track_id(
        getattr(getattr(plan, 'object_geometry', None), 'target_track_id', None)
    )
    if track != geometry_track:
        raise ValueError('plan and embedded geometry target tracks disagree')
    return track


def _final_refinement_registration_policy(gcfg):
    """Read task refinement thresholds while forbidding safety-bound widening."""
    config = gcfg if isinstance(gcfg, dict) else {}
    nested = config.get('final_visual_refine_registration', {})
    if nested is None:
        raise ValueError('final_visual_refine_registration must be a mapping')
    policy = dict(refinement_registration_policy(nested))
    # These legacy scalar names remain accepted only as tightening aliases;
    # they cannot widen the shared RegistrationConfig defaults.
    aliases = {
        'final_visual_refine_max_translation_m': 'maximum_translation_m',
        'final_visual_refine_max_yaw_deg': 'maximum_yaw_deg',
    }
    legacy = {
        aliases[name]: config[name]
        for name in aliases
        if name in config
    }
    if legacy:
        policy = dict(refinement_registration_policy(dict(policy, **legacy)))
    return policy


def _support_plane_delta(first_plan, second_plan):
    """Return normal angle and plane separation at the shared target center."""
    first_geometry = getattr(first_plan, 'object_geometry', None)
    second_geometry = getattr(second_plan, 'object_geometry', None)
    first_pose, _first_size, first_support = validate_rich_geometry(first_geometry)
    second_pose, _second_size, second_support = validate_rich_geometry(second_geometry)
    # ObjectGeometry declares a unit support normal.  Do not silently
    # renormalize arbitrary vectors: that would let malformed geometry alter
    # the support-plane authority while still passing continuity checks.
    for normal, label in (
        (first_support[:3], 'first support normal'),
        (second_support[:3], 'second support normal'),
    ):
        norm = _vector3_norm(normal)
        if not math.isfinite(norm) or abs(norm - 1.0) > 1e-5:
            raise ValueError('%s must be a finite unit vector' % label)
    first_normal = _normalize_vector3(first_support[:3], 'first support normal')
    second_normal = _normalize_vector3(second_support[:3], 'second support normal')
    dot = max(-1.0, min(1.0, _dot3(first_normal, second_normal)))
    angle_deg = math.degrees(math.acos(dot))
    # A plane's d coefficient is tied to the base origin. Normal fit jitter
    # can change d by several millimetres for a distant object while the two
    # planes still agree at that object. As in measured-surface registration,
    # compare signed plane distances at one shared target-local anchor. The
    # rich message supplies OBB centers rather than the full measured cloud.
    anchor = tuple(0.5 * (first_pose[i] + second_pose[i]) for i in range(3))
    normal_delta = tuple(first_normal[i] - second_normal[i] for i in range(3))
    offset_delta_m = abs(
        _dot3(normal_delta, anchor)
        + float(first_support[3]) - float(second_support[3]))
    if not math.isfinite(angle_deg) or not math.isfinite(offset_delta_m):
        raise ValueError('support plane residual is non-finite')
    return angle_deg, offset_delta_m


def validate_final_refinement_execution(bound_plan, preview_plan, gcfg=None):
    """Validate plan-bound 3D evidence and support-plane continuity.

    The return code deliberately has only one terminal invalid code for
    malformed, stale/invalid, and track-mismatched final-refinement previews.
    ``CLEAR_VIEW_REQUIRED`` is reserved for a clipped preview whose measured
    registration evidence is merely insufficient.
    """
    try:
        policy = _final_refinement_registration_policy(gcfg)
        if _plan_target_track_id(bound_plan) != _plan_target_track_id(preview_plan):
            raise ValueError('bound and preview target tracks disagree')
        status, _counts, _metrics, _clipped = validate_refinement_evidence(
            preview_plan, policy
        )
        if status == 'CLEAR_VIEW_REQUIRED':
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REQUIRED',
                '3D registration needs an unclipped view',
            )
        if status != 'VALID_3D':
            raise ValueError('preview lacks valid 3D registration evidence')
        angle_deg, offset_delta_m = _support_plane_delta(bound_plan, preview_plan)
        # ObjectGeometry carries float32 normals/offsets.  Compare against the
        # same wire-quantized safety limits so an exact configured boundary is
        # accepted after ROS serialization, while still rejecting any excess.
        if angle_deg > float32_wire_value(
            policy['maximum_support_normal_angle_deg']
        ) + 1e-6:
            raise ValueError(
                'support normal changed %.4fdeg (limit %.4fdeg)'
                % (angle_deg, policy['maximum_support_normal_angle_deg'])
            )
        # Compare quantized values, matching ROS float32 serialization.  This
        # accepts an exact configured boundary after round-trip while still
        # rejecting the next representable value above that boundary.
        if float32_wire_value(offset_delta_m) > float32_wire_value(
            policy['maximum_support_offset_delta_m']
        ):
            raise ValueError(
                'support offset changed %.6fm (limit %.6fm)'
                % (offset_delta_m, policy['maximum_support_offset_delta_m'])
            )
        diagnostic = support_offset_diagnostic(
            offset_delta_m, policy['maximum_support_offset_delta_m']
        )
    except (TypeError, ValueError, AttributeError) as exc:
        return PlanValidationResult(False, 'FINAL_REFINE_3D_INVALID', str(exc))
    reason = ('SUPPORT_OFFSET_DIAGNOSTIC_REQUIRED: %s'
              % json.dumps(diagnostic, sort_keys=True)
              if diagnostic['warning_flag'] else '')
    return PlanValidationResult(True, 'FINAL_REFINE_3D_VALID', reason)


def _log_support_offset_warning(validation):
    """Record an accepted continuity warning without changing task state."""
    if validation.ok and validation.reason.startswith('SUPPORT_OFFSET_DIAGNOSTIC_REQUIRED:'):
        rospy.logwarn_throttle(1.0, '%s', validation.reason)


_MUJOCO_AUDIT_SCHEMA_VERSION = 1
_MUJOCO_AUDIT_DEFAULT_PATH = '~/.ros/grasp6d_mujoco_audit_latest.json'
_FAR_FIELD_OBSERVATION_PLAN = 'FAR_FIELD_OBSERVATION_PLAN'
_CONTACT_EXECUTION_PLAN = 'CONTACT_EXECUTION_PLAN'
_DIRECT_NEAR_FIELD_TERMINAL_CODES = frozenset(
    (
        'NEAR_FIELD_DIRECT_TIMEOUT',
        'NEAR_FIELD_ACCEPT_FAILED',
        'NEAR_FIELD_NO_HARD_SAFE_CANDIDATE',
        'NEAR_FIELD_SURFACE_VIEW_REQUIRED',
        'NEAR_FIELD_NO_REACHABLE_CANDIDATE',
        'NEAR_FIELD_MOVEIT_CHECK_INCOMPLETE',
        'NEAR_FIELD_STABLE_RECHECK_REJECTED',
        'NEAR_FIELD_STABLE_RECHECK_INCOMPLETE',
        'NEAR_FIELD_NO_PATH_CANDIDATE',
        # Independent observation and multiview producers publish these
        # invalid terminal previews. Preserve their cause after the existing
        # request-window/source checks, before contact-phase validation.
        'UNKNOWN_OBSERVATION_NO_SAFE_VIEW',
        'SILHOUETTE_OBSERVATION_NO_SAFE_VIEW',
        'OBSERVATION_REFERENCE_UNAVAILABLE',
        'OBSERVE_RETURN_TARGET_CHANGED',
        'OBSERVE_RETURN_REGISTRATION_FAILED',
        'OBSERVE_RETURN_INFORMATION_GAIN_FAILED',
        'WSL_PREDICT_FAILED',
        'WSL_UNAVAILABLE',
    )
)
_DIRECT_NEAR_FIELD_TERMINAL_SOURCE = 'near_field_terminal'
_CLEAR_VIEW_WAITING_CODES = frozenset(
    (
        'NEAR_FIELD_PLAN_MISSING',
        'NEAR_FIELD_PLAN_UNCHANGED',
        'CLEAR_VIEW_OBSERVATION_WAITING',
        'CLEAR_VIEW_PREVIEW_WAITING',
    )
)


def normalize_final_refine_moveit_failure_code(code):
    """Keep the final-refinement state machine on its bounded error contract."""
    normalized = str(code or '').strip()
    if normalized in _FINAL_REFINE_MOVEIT_FAILURE_CODES:
        return normalized
    return 'MOVEIT_UNREACHABLE'
_MUJOCO_SAFETY_KEYS = (
    'simulation_ok',
    'ik_success',
    'collision_free',
    'contact_success',
    'lift_success',
)
_MUJOCO_AUDIT_TEXT_LIMIT = 2048
_MUJOCO_STATUS_TEXT_LIMIT = 320


class AuditPathConflictError(ValueError):
    pass


def _bounded_text(value, limit=_MUJOCO_AUDIT_TEXT_LIMIT):
    if not isinstance(value, str):
        return None
    maximum = max(0, int(limit))
    return value[:maximum]


def _plan_phase(plan):
    return str(getattr(plan, 'diagnostic', '') or '').strip()


def _strict_json_number(value):
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def validate_calibration_centering_margin(plan, grasp_config, gripper_config):
    """Require jaw clearance to cover measured hand-eye translation error.

    This is deliberately orientation-independent: the uncertainty belongs to
    the camera/tool transform and follows the wrist.  It must not be replaced
    by a fixed base-frame target shift for one observed carton orientation.
    """
    gcfg = grasp_config if isinstance(grasp_config, dict) else {}
    gripper_cfg = gripper_config if isinstance(gripper_config, dict) else {}
    enabled = gcfg.get('calibration_centering_margin_gate_enabled', True)
    override = gcfg.get('calibration_centering_margin_override', False)
    if type(enabled) is not bool or type(override) is not bool:
        return PlanValidationResult(
            False,
            'CALIBRATION_CENTERING_CONFIG_INVALID',
            'centering margin gate and override must be booleans',
        )
    if not enabled or _plan_phase(plan) != _CONTACT_EXECUTION_PLAN:
        return PlanValidationResult(True, 'NOT_APPLICABLE', '')

    maximum_error_m = _strict_json_number(
        gcfg.get('handeye_translation_max_error_m', 0.0)
    )
    physical_open_width_m = _strict_json_number(
        gripper_cfg.get('open_position_m', 0.05)
    )
    required_open_width_m = _strict_json_number(
        getattr(plan, 'required_open_width_m', None)
    )
    if (
        maximum_error_m is None
        or maximum_error_m < 0.0
        or physical_open_width_m is None
        or physical_open_width_m <= 0.0
        or required_open_width_m is None
        or required_open_width_m <= 0.0
        or required_open_width_m > physical_open_width_m + 1e-12
    ):
        return PlanValidationResult(
            False,
            'CALIBRATION_CENTERING_CONFIG_INVALID',
            'hand-eye error, physical opening, or required opening is invalid',
        )

    one_sided_margin_m = max(
        0.0,
        0.5 * (physical_open_width_m - required_open_width_m),
    )
    reason = (
        'one-sided jaw margin %.4fm, measured hand-eye translation maximum '
        '%.4fm (physical opening %.4fm, required opening %.4fm)'
        % (
            one_sided_margin_m,
            maximum_error_m,
            physical_open_width_m,
            required_open_width_m,
        )
    )
    if override:
        return PlanValidationResult(
            True,
            'CALIBRATION_CENTERING_MARGIN_OVERRIDE',
            reason,
        )
    if one_sided_margin_m + 1e-12 < maximum_error_m:
        return PlanValidationResult(
            False,
            'CALIBRATION_CENTERING_MARGIN',
            reason,
        )
    return PlanValidationResult(True, 'VALID', reason)


def validate_contact_height_registration_margin(
    plan, grasp_config, gripper_geometry_config, opening_width_m=.05,
    actual_T_base_tool0=None,
):
    """A necessary height stress check, independent of the jaw-margin override.

    The historical hand-eye maximum is empirical evidence, not a certified
    error bound. Passing this one-dimensional check proves neither absolute
    calibration nor physical contact; failing it must not authorize a blind
    downward offset. Existing sessions opt in through the explicit policy.
    """
    gcfg = grasp_config if isinstance(grasp_config, dict) else {}
    enabled = gcfg.get('contact_height_registration_margin_enabled', False)
    if type(enabled) is not bool:
        return PlanValidationResult(False, 'CONTACT_HEIGHT_MARGIN_CONFIG_INVALID',
                                    'contact height margin policy must be boolean'), {}
    if (not enabled or getattr(plan, 'model_choice', '') != 'unknown_tabletop'
            or _plan_phase(plan) != _CONTACT_EXECUTION_PLAN):
        return PlanValidationResult(True, 'NOT_APPLICABLE', ''), {}
    try:
        limit = contact_height_evidence_limit(gcfg)
    except ValueError as exc:
        return PlanValidationResult(False, 'CONTACT_HEIGHT_MARGIN_CONFIG_INVALID',
                                    str(exc)), {}
    try:
        report = plan_contact_height_margin(
            plan, gripper_geometry_config, opening_width_m, limit,
            actual_T_base_tool0=actual_T_base_tool0)
        if report.get('ok') is not True:
            return PlanValidationResult(
                False, 'CONTACT_HEIGHT_REGISTRATION_MARGIN',
                str(report.get('reason', 'contact height margin is insufficient'))), report
    except Exception as exc:
        return PlanValidationResult(False, 'CONTACT_HEIGHT_MARGIN_EVIDENCE_INVALID',
                                    str(exc)), {}
    return PlanValidationResult(True, 'CONTACT_HEIGHT_MARGIN_OK',
                                str(report.get('reason', ''))), report


def validate_near_field_planar_center_anchor(
    far_field_plan,
    near_field_plan,
    grasp_config,
    reference_center_base=None,
):
    """Validate registered contact geometry or the legacy planar anchor."""

    config = grasp_config if isinstance(grasp_config, dict) else {}
    enabled = config.get(
        'near_field_planar_center_anchor_validation_enabled',
        False,
    )
    required = config.get(
        'near_field_planar_center_anchor_validation_required',
        True,
    )
    if type(enabled) is not bool or type(required) is not bool:
        return PlanValidationResult(
            False,
            'NEAR_FIELD_CENTER_ANCHOR_CONFIG_INVALID',
            'near-field center anchor validation flags must be booleans',
        )
    if not enabled:
        return PlanValidationResult(True, 'NOT_APPLICABLE', '')
    if far_field_plan is None or near_field_plan is None:
        return PlanValidationResult(
            not required,
            'NEAR_FIELD_CENTER_ANCHOR_UNAVAILABLE',
            'far-field and near-field rich plans are both required',
        )
    if _plan_phase(near_field_plan) == _CONTACT_EXECUTION_PLAN:
        # Registered contact plans replaced the old bbox-derived center
        # translation. Their measured cloud is bound to the reached RGB-D
        # reference by track/stamp, with registration evidence in the plan.
        # Comparing that OBB to a detector surface pixel minus half-height
        # mixes two different geometric quantities and can reject a stable
        # object even though the real clouds align to submillimetre accuracy.
        registered = validate_final_refinement_execution(
            far_field_plan, near_field_plan, config)
        return PlanValidationResult(
            registered.ok,
            ('NEAR_FIELD_REGISTERED_SURFACE_OK' if registered.ok
             else 'NEAR_FIELD_REGISTERED_SURFACE_INVALID'),
            (registered.reason or 'same-target measured registration and support continuity verified'),
        )
    try:
        far_geometry = far_field_plan.object_geometry
        near_geometry = near_field_plan.object_geometry
        if _plan_target_track_id(far_field_plan) != _plan_target_track_id(near_field_plan):
            raise ValueError('far-field and near-field target tracks disagree')
        if reference_center_base is None:
            far_center = [
                float(far_geometry.pose_base.position.x),
                float(far_geometry.pose_base.position.y),
                float(far_geometry.pose_base.position.z),
            ]
        else:
            far_center = [
                float(value) for value in reference_center_base
            ]
            if len(far_center) != 3:
                raise ValueError('reached-view reference center is not xyz')
        near_center = [
            float(near_geometry.pose_base.position.x),
            float(near_geometry.pose_base.position.y),
            float(near_geometry.pose_base.position.z),
        ]
        normal = [
            float(near_geometry.support_normal_base.x),
            float(near_geometry.support_normal_base.y),
            float(near_geometry.support_normal_base.z),
        ]
        if not all(
            math.isfinite(value)
            for value in far_center + near_center + normal
        ):
            raise ValueError('geometry center or support normal is non-finite')
        normal_norm = math.sqrt(sum(value * value for value in normal))
        if normal_norm <= 1e-12:
            raise ValueError('near-field support normal is degenerate')
        normal = [value / normal_norm for value in normal]
        delta = [
            far_center[index] - near_center[index]
            for index in range(3)
        ]
        normal_delta = sum(
            delta[index] * normal[index] for index in range(3)
        )
        planar_delta = [
            delta[index] - normal_delta * normal[index]
            for index in range(3)
        ]
        planar_residual = math.sqrt(
            sum(value * value for value in planar_delta)
        )
        maximum = _strict_json_number(
            config.get(
                'near_field_planar_center_anchor_max_residual_m',
                0.003,
            )
        )
        if maximum is None or maximum < 0.0:
            raise ValueError('maximum planar anchor residual is invalid')
    except Exception as exc:
        return PlanValidationResult(
            False,
            'NEAR_FIELD_CENTER_ANCHOR_INVALID',
            str(exc),
        )

    reason = (
        'far/near planar center residual %.4fm; limit %.4fm; '
        'normal-only center delta %.4fm'
        % (planar_residual, maximum, normal_delta)
    )
    if planar_residual > maximum + 1e-12:
        return PlanValidationResult(
            False,
            'NEAR_FIELD_CENTER_ANCHOR_MISSING',
            reason,
        )
    return PlanValidationResult(
        True,
        'NEAR_FIELD_CENTER_ANCHOR_OK',
        reason,
    )


def evaluate_post_lift_tabletop_observation(
    plan,
    observed_center_base,
    minimum_lift_fraction,
    height_tolerance_m,
    maximum_planar_drift_m,
):
    """Reject success when the target is still visibly on its support plane."""

    try:
        geometry = plan.object_geometry
        normal = [
            float(geometry.support_normal_base.x),
            float(geometry.support_normal_base.y),
            float(geometry.support_normal_base.z),
        ]
        normal_norm = math.sqrt(sum(value * value for value in normal))
        if not math.isfinite(normal_norm) or normal_norm <= 1e-12:
            raise ValueError('support normal is degenerate')
        normal = [value / normal_norm for value in normal]
        support_offset = float(geometry.support_offset_m)
        geometry_center = [
            float(geometry.pose_base.position.x),
            float(geometry.pose_base.position.y),
            float(geometry.pose_base.position.z),
        ]
        observed = [float(value) for value in observed_center_base]
        if len(observed) != 3 or not all(
            math.isfinite(value)
            for value in normal + geometry_center + observed + [support_offset]
        ):
            raise ValueError('support geometry or observed center is invalid')
        poses = list(getattr(plan, 'poses', ()) or ())
        if len(poses) != 4:
            raise ValueError('contact plan must contain four poses')
        grasp_position = poses[2].position
        lift_position = poses[3].position
        lift_delta = [
            float(getattr(lift_position, axis))
            - float(getattr(grasp_position, axis))
            for axis in ('x', 'y', 'z')
        ]
        normal_lift = sum(
            lift_delta[index] * normal[index] for index in range(3)
        )
        fraction = float(minimum_lift_fraction)
        tolerance = float(height_tolerance_m)
        planar_limit = float(maximum_planar_drift_m)
        if (
            not math.isfinite(normal_lift)
            or normal_lift <= 0.0
            or not math.isfinite(fraction)
            or fraction <= 0.0
            or fraction > 1.0
            or not math.isfinite(tolerance)
            or tolerance < 0.0
            or not math.isfinite(planar_limit)
            or planar_limit < 0.0
        ):
            raise ValueError('post-lift visual verification config is invalid')
    except Exception as exc:
        return PlanValidationResult(
            False,
            'POST_LIFT_VISUAL_CONFIG_INVALID',
            str(exc),
        )

    delta = [observed[index] - geometry_center[index] for index in range(3)]
    normal_delta = sum(delta[index] * normal[index] for index in range(3))
    planar_delta = [
        delta[index] - normal_delta * normal[index]
        for index in range(3)
    ]
    planar_drift = math.sqrt(sum(value * value for value in planar_delta))
    planned_height = (
        sum(geometry_center[index] * normal[index] for index in range(3))
        + support_offset
    )
    observed_height = (
        sum(observed[index] * normal[index] for index in range(3))
        + support_offset
    )
    minimum_held_height = (
        planned_height + fraction * normal_lift - tolerance
    )
    reason = (
        'fresh target support height %.4fm, required held height %.4fm; '
        'planar drift %.4fm (limit %.4fm), planned lift %.4fm'
        % (
            observed_height,
            minimum_held_height,
            planar_drift,
            planar_limit,
            normal_lift,
        )
    )
    if (
        planar_drift <= planar_limit + 1e-12
        and observed_height + 1e-12 < minimum_held_height
    ):
        return PlanValidationResult(False, 'OBJECT_NOT_LIFTED', reason)
    return PlanValidationResult(True, 'POST_LIFT_VISUAL_NO_CONTRADICTION', reason)


def _wall_time_sec():
    value = _strict_json_number(time.time())
    return 0.0 if value is None else value


def _exception_audit_record(exception):
    if exception is None:
        return None
    return {
        'type': _bounded_text(type(exception).__name__, 128),
        'message': _bounded_text(str(exception)),
    }


def _new_mujoco_execution_audit(plan):
    request_plan_id = getattr(plan, 'plan_id', None)
    return {
        'schema_version': _MUJOCO_AUDIT_SCHEMA_VERSION,
        'audit_kind': 'mujoco_rich_plan_execution_gate',
        'request_plan_id': _bounded_text(request_plan_id, 256),
        'attempt': {
            'started_unix_sec': _wall_time_sec(),
            'completed_unix_sec': None,
            'duration_sec': None,
        },
        'payload': {
            'built': False,
            'plan_id': None,
            'sha256': None,
            'summary': None,
            'build_error': None,
        },
        'response': {
            'received': False,
            'json_object': False,
            'strict_json_serializable': False,
            'sha256': None,
            'raw_echo_plan_id': None,
            'raw_echo_plan_id_type': None,
            'candidate_source': None,
            'candidate_source_lineage': None,
            'score': None,
            'failure_code': None,
            'failure_reason': None,
            'failure_reason_length': None,
            'diagnosis': None,
            'diagnosis_count': None,
            'lift_evidence': None,
            'used_joint_state_source': None,
            'network_error': None,
            **{key: None for key in _MUJOCO_SAFETY_KEYS},
        },
        'authority_after_network': {
            'checked': False,
            'ok': None,
            'code': None,
            'reason': None,
        },
        'gate_validation': {
            'checked': False,
            'ok': None,
            'code': None,
            'reason': None,
            'score': None,
        },
        'final_validation': {
            'ok': False,
            'code': None,
            'reason': None,
            'score': None,
            'completed_unix_sec': None,
        },
    }


def _record_mujoco_payload(audit, payload):
    encoded = json.dumps(
        payload,
        allow_nan=False,
        ensure_ascii=True,
        separators=(',', ':'),
        sort_keys=True,
    ).encode('utf-8')
    trajectory = payload.get('trajectory') if isinstance(payload, dict) else None
    joint_names = payload.get('joint_names') if isinstance(payload, dict) else None
    audit['payload'] = {
        'built': True,
        'plan_id': _bounded_text(payload.get('plan_id'), 256),
        'sha256': hashlib.sha256(encoded).hexdigest(),
        'summary': {
            'schema_version': payload.get('schema_version'),
            'snapshot_stamp_sec': _strict_json_number(
                payload.get('snapshot_stamp_sec')
            ),
            'model_choice': _bounded_text(payload.get('model_choice'), 256),
            'candidate_source': _bounded_text(
                payload.get('candidate_source'), 64
            ),
            'candidate_source_lineage': (
                list(payload.get('candidate_source_lineage'))
                if isinstance(payload.get('candidate_source_lineage'), list)
                else None
            ),
            'joint_count': len(joint_names) if isinstance(joint_names, list) else None,
            'trajectory_count': len(trajectory) if isinstance(trajectory, list) else None,
            'candidate_width_m': _strict_json_number(
                payload.get('candidate_width_m')
            ),
            'required_open_width_m': _strict_json_number(
                payload.get('required_open_width_m')
            ),
            'gripper_model_name': _bounded_text(
                (payload.get('gripper') or {}).get('model_name')
                if isinstance(payload.get('gripper'), dict)
                else None,
                256,
            ),
        },
        'build_error': None,
    }


def _record_mujoco_response(audit, response):
    record = audit['response']
    record['received'] = True
    record['json_object'] = isinstance(response, dict)
    try:
        encoded = json.dumps(
            response,
            allow_nan=False,
            ensure_ascii=True,
            separators=(',', ':'),
            sort_keys=True,
        ).encode('utf-8')
    except (TypeError, ValueError, OverflowError):
        encoded = None
    if encoded is not None:
        record['strict_json_serializable'] = True
        record['sha256'] = hashlib.sha256(encoded).hexdigest()
    if not isinstance(response, dict):
        record['raw_echo_plan_id_type'] = type(response).__name__
        return

    echoed_id = response.get('plan_id')
    record['raw_echo_plan_id'] = echoed_id if isinstance(echoed_id, str) else None
    record['raw_echo_plan_id_type'] = type(echoed_id).__name__
    raw_source = response.get('candidate_source')
    record['candidate_source'] = (
        raw_source if isinstance(raw_source, str) else None
    )
    raw_lineage = response.get('candidate_source_lineage')
    record['candidate_source_lineage'] = (
        list(raw_lineage)
        if isinstance(raw_lineage, list)
        and all(isinstance(item, str) for item in raw_lineage)
        else None
    )
    record['score'] = _strict_json_number(response.get('score'))
    raw_code = response.get('failure_code')
    record['failure_code'] = raw_code if isinstance(raw_code, str) else None
    raw_reason = response.get('failure_reason')
    record['failure_reason'] = raw_reason if isinstance(raw_reason, str) else None
    record['failure_reason_length'] = (
        len(raw_reason) if isinstance(raw_reason, str) else None
    )
    raw_diagnosis = response.get('diagnosis')
    if (
        isinstance(raw_diagnosis, list)
        and all(isinstance(item, str) for item in raw_diagnosis)
    ):
        record['diagnosis'] = [
            _bounded_text(item, 512) for item in raw_diagnosis[:20]
        ]
        record['diagnosis_count'] = len(raw_diagnosis)
    raw_joint_source = response.get('used_joint_state_source')
    record['used_joint_state_source'] = (
        _bounded_text(raw_joint_source, 128)
        if isinstance(raw_joint_source, str)
        else None
    )
    raw_lift_evidence = response.get('lift_evidence')
    if isinstance(raw_lift_evidence, dict):
        try:
            json.dumps(raw_lift_evidence, allow_nan=False)
        except (TypeError, ValueError, OverflowError):
            raw_lift_evidence = None
        if raw_lift_evidence is not None:
            record['lift_evidence'] = deepcopy(raw_lift_evidence)
    for key in _MUJOCO_SAFETY_KEYS:
        value = response.get(key)
        record[key] = value if type(value) is bool else None


def _validation_audit_record(result, checked=True):
    return {
        'checked': bool(checked),
        'ok': bool(getattr(result, 'ok', False)) if checked else None,
        'code': _bounded_text(str(getattr(result, 'code', '') or ''), 256)
        if checked else None,
        'reason': _bounded_text(str(getattr(result, 'reason', '') or ''))
        if checked else None,
        'score': _strict_json_number(getattr(result, 'score', None))
        if checked else None,
    }


def normalize_audit_output_path(output_path, label='audit_output_path'):
    if not isinstance(output_path, str) or not output_path.strip():
        raise ValueError('%s must be a non-empty string' % str(label))
    return os.path.normcase(
        os.path.realpath(
            os.path.abspath(os.path.expanduser(output_path.strip()))
        )
    )


def validate_distinct_audit_output_paths(
    mujoco_output_path,
    planning_output_path,
):
    """Return canonical audit paths and reject cross-gate file aliasing."""
    mujoco_path = normalize_audit_output_path(
        mujoco_output_path,
        'MuJoCo audit_output_path',
    )
    if planning_output_path is None or (
        isinstance(planning_output_path, str)
        and not planning_output_path.strip()
    ):
        return mujoco_path, None
    planning_path = normalize_audit_output_path(
        planning_output_path,
        'planning gate_audit_output_path',
    )
    same_path = planning_path == mujoco_path
    if not same_path and os.path.exists(planning_path) and os.path.exists(mujoco_path):
        try:
            same_path = os.path.samefile(planning_path, mujoco_path)
        except OSError:
            same_path = False
    if same_path:
        raise AuditPathConflictError(
            'MuJoCo and planning gate audits must use distinct canonical paths'
        )
    return mujoco_path, planning_path


def _audit_storage_check(output_path):
    """Freeze managed output media while keeping unbound offline paths usable."""
    from alicia_flexible_grasp.robot.experiment_storage_binding import (
        select_storage, storage_module,
    )
    requested = os.path.abspath(os.path.expanduser(output_path.strip()))
    resolved = os.path.realpath(requested)
    helper = storage_module()
    config = helper.read_config()[0]
    requested_backend = helper.backend_for_path(requested, config)
    resolved_backend = helper.backend_for_path(resolved, config)
    inherited = os.environ.get('ALICIA_STORAGE_IDENTITY')
    if inherited is None and requested_backend is None and resolved_backend is None:
        return lambda: None
    expected = json.loads(inherited) if inherited is not None else None
    if inherited is not None and not isinstance(expected, dict):
        raise ValueError('invalid inherited audit storage identity')
    selected = select_storage(path=requested if requested_backend else resolved)
    binding = selected.validate(requested, expected=expected)
    return lambda: selected.validate(requested, expected=binding)


def write_mujoco_execution_audit(output_path, report):
    """Atomically persist one strict-JSON MuJoCo execution-gate attempt."""
    path = normalize_audit_output_path(
        output_path,
        'MuJoCo audit_output_path',
    )
    directory = os.path.dirname(path) or os.curdir
    payload = json.dumps(
        report,
        allow_nan=False,
        ensure_ascii=True,
        indent=2,
        sort_keys=True,
    ).encode('utf-8')
    storage_check = _audit_storage_check(output_path)
    os.makedirs(directory, exist_ok=True)
    storage_check()
    descriptor, temporary_path = tempfile.mkstemp(
        prefix='.%s.tmp-' % os.path.basename(path),
        dir=directory,
    )
    replaced = False
    try:
        with os.fdopen(descriptor, 'wb') as handle:
            descriptor = -1
            storage_check()
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        storage_check()
        os.replace(temporary_path, path)
        replaced = True
        directory_descriptor = os.open(
            directory,
            os.O_RDONLY | getattr(os, 'O_DIRECTORY', 0),
        )
        try:
            os.fsync(directory_descriptor)
        finally:
            os.close(directory_descriptor)
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        if not replaced:
            try:
                storage_check()
            except Exception:
                # A detached/replaced disk is not authority to unlink this path.
                pass
            else:
                try:
                    os.unlink(temporary_path)
                except FileNotFoundError:
                    pass
    return {
        'path': path,
        'sha256': hashlib.sha256(payload).hexdigest(),
        'bytes': len(payload),
    }


def _finalize_mujoco_execution_audit(
    audit,
    output_path,
    ok,
    code,
    reason,
    score=None,
):
    completed = _wall_time_sec()
    started = _strict_json_number(audit['attempt'].get('started_unix_sec'))
    audit['attempt']['completed_unix_sec'] = completed
    audit['attempt']['duration_sec'] = (
        max(0.0, completed - started) if started is not None else None
    )
    audit['final_validation'] = {
        'ok': bool(ok),
        'code': _bounded_text(str(code or ''), 256),
        'reason': _bounded_text(str(reason or '')),
        'score': _strict_json_number(score),
        'completed_unix_sec': completed,
    }
    return write_mujoco_execution_audit(output_path, audit)


def _mujoco_audit_reference_text(reference):
    # A durable audit locator must retain its full canonical path.
    return 'audit_path=%s audit_sha256=%s' % (
        str(reference.get('path', '') or ''),
        str(reference.get('sha256', '') or ''),
    )


def _bounded_status_reason(reason):
    return _bounded_text(str(reason or ''), _MUJOCO_STATUS_TEXT_LIMIT) or ''


def _bounded_status_code(code):
    return _bounded_text(str(code or 'MUJOCO_GATE_FAILED'), 128) or 'MUJOCO_GATE_FAILED'


def _finite_pose(pose):
    try:
        validate_finite_pose(pose)
    except (TypeError, ValueError, AttributeError):
        return False
    return True


def _finite_geometry(geometry):
    try:
        validate_rich_geometry(geometry)
    except (TypeError, ValueError, AttributeError):
        return False
    return True


def validate_execution_plan(plan, now_sec, validity_sec, enforce_freshness=True):
    if plan is None:
        return PlanValidationResult(False, 'PLAN_MISSING', 'no rich 6D plan')
    diagnostic = str(getattr(plan, 'diagnostic', '') or '')
    if not bool(getattr(plan, 'valid', False)):
        code = diagnostic.split(':', 1)[0].strip() if diagnostic else 'PLAN_INVALID'
        return PlanValidationResult(False, code, diagnostic or 'rich plan is invalid')
    plan_id = str(getattr(plan, 'plan_id', '') or '').strip()
    if not plan_id:
        return PlanValidationResult(False, 'PLAN_ID_MISSING', 'plan_id is empty')
    try:
        _plan_target_track_id(plan)
    except (TypeError, ValueError, AttributeError) as exc:
        return PlanValidationResult(False, 'TARGET_GEOMETRY_TRACK_INVALID', str(exc))
    poses = list(getattr(plan, 'poses', ()) or ())
    expected_poses = 1 if is_independent_observation_plan(plan) else 4
    if len(poses) != expected_poses or not all(_finite_pose(pose) for pose in poses):
        return PlanValidationResult(
            False,
            'PLAN_MALFORMED',
            'rich plan has an invalid pose count or non-finite pose for its source',
        )
    try:
        score = float(plan.score)
        required_width = float(plan.required_open_width_m)
    except Exception:
        return PlanValidationResult(False, 'PLAN_MALFORMED', 'plan scalar fields are invalid')
    if not math.isfinite(score):
        return PlanValidationResult(False, 'PLAN_MALFORMED', 'plan score is non-finite')
    try:
        validate_candidate_model_width(plan)
    except (TypeError, ValueError, AttributeError) as exc:
        return PlanValidationResult(
            False,
            'CANDIDATE_SOURCE_INVALID',
            str(exc),
        )
    if not is_independent_observation_plan(plan) and not required_open_width_is_valid(required_width):
        return PlanValidationResult(False, 'GRIPPER_TOO_NARROW', 'required opening is outside (0, 0.050] m')
    if not _finite_geometry(getattr(plan, 'object_geometry', None)):
        return PlanValidationResult(False, 'OBB_INVALID', 'embedded object geometry is invalid')
    try:
        validate_plan_header_binding(plan)
    except (TypeError, ValueError, AttributeError) as exc:
        return PlanValidationResult(
            False,
            'PLAN_SNAPSHOT_MISMATCH',
            str(exc),
        )
    if not plan_id_matches_content(plan):
        return PlanValidationResult(
            False,
            'PLAN_ID_MISMATCH',
            'plan_id does not match canonical rich-plan content',
        )
    try:
        decode_contact_evidence(plan)
    except ValueError as exc:
        return PlanValidationResult(False, 'CONTACT_EVIDENCE_INVALID', str(exc))
    stamp_sec = _stamp_seconds(getattr(getattr(plan, 'header', None), 'stamp', None))
    if not math.isfinite(stamp_sec) or stamp_sec <= 0.0:
        return PlanValidationResult(False, 'PLAN_STALE', 'plan source timestamp is zero')
    age = float(now_sec) - stamp_sec
    if not enforce_freshness:
        return PlanValidationResult(True, age_sec=age)
    if age < 0.0:
        return PlanValidationResult(False, 'PLAN_FUTURE', 'plan source timestamp is in the future', age)
    if age > max(0.0, float(validity_sec)):
        return PlanValidationResult(False, 'PLAN_STALE', 'plan source timestamp is stale', age)
    return PlanValidationResult(True, age_sec=age)


def observation_plan_pose(plan):
    if is_independent_observation_plan(plan):
        validate_independent_observation_plan(plan)
        return PoseStamped(header=deepcopy(plan.header), pose=deepcopy(plan.poses[0]))
    return split_rich_plan_poses(plan)[0]


def split_rich_plan_poses(plan):
    if len(getattr(plan, 'poses', ()) or ()) != 4:
        raise ValueError('rich 6D plan must contain exactly four poses')
    result = []
    for source in plan.poses:
        stamped = PoseStamped()
        stamped.header = deepcopy(plan.header)
        stamped.pose = deepcopy(source)
        result.append(stamped)
    return tuple(result)


def _vector3_norm(vector):
    return math.sqrt(sum(float(value) * float(value) for value in vector))


def _normalize_vector3(vector, label):
    values = tuple(float(value) for value in vector)
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError('%s must contain three finite values' % label)
    norm = _vector3_norm(values)
    if norm <= 1e-12:
        raise ValueError('%s has zero length' % label)
    return tuple(value / norm for value in values)


def _quaternion_xyzw(pose):
    orientation = pose.orientation
    values = (
        float(orientation.x),
        float(orientation.y),
        float(orientation.z),
        float(orientation.w),
    )
    norm = math.sqrt(sum(value * value for value in values))
    if not all(math.isfinite(value) for value in values) or norm <= 1e-12:
        raise ValueError('pose quaternion is invalid')
    return tuple(value / norm for value in values)


def _quaternion_multiply(first, second):
    x1, y1, z1, w1 = first
    x2, y2, z2, w2 = second
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quaternion_inverse(quaternion):
    values = tuple(float(value) for value in quaternion)
    norm_squared = sum(value * value for value in values)
    if (
        len(values) != 4
        or not all(math.isfinite(value) for value in values)
        or norm_squared <= 1e-24
    ):
        raise ValueError('quaternion is not invertible')
    return (
        -values[0] / norm_squared,
        -values[1] / norm_squared,
        -values[2] / norm_squared,
        values[3] / norm_squared,
    )


def _axis_angle_quaternion(axis, angle_rad):
    unit = _normalize_vector3(axis, 'rotation axis')
    half = 0.5 * float(angle_rad)
    scale = math.sin(half)
    return (
        unit[0] * scale,
        unit[1] * scale,
        unit[2] * scale,
        math.cos(half),
    )


def _rotate_vector(quaternion, vector):
    q = tuple(float(value) for value in quaternion)
    v = (float(vector[0]), float(vector[1]), float(vector[2]), 0.0)
    conjugate = (-q[0], -q[1], -q[2], q[3])
    rotated = _quaternion_multiply(_quaternion_multiply(q, v), conjugate)
    return rotated[:3]


def _dot3(first, second):
    return sum(float(a) * float(b) for a, b in zip(first, second))


def _cross3(first, second):
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def _project_unit_to_plane(vector, normal, label):
    projected = tuple(
        float(vector[index]) - _dot3(vector, normal) * float(normal[index])
        for index in range(3)
    )
    return _normalize_vector3(projected, label)


def _quaternion_from_basis(x_axis, y_axis, z_axis):
    """Return an xyzw quaternion for a right-handed basis.

    The clear-view pose generator uses this small local conversion instead of
    depending on a TF/Eigen helper.  Keeping the conversion here also makes the
    geometric contract testable when ROS is not running.
    """
    x_axis = _normalize_vector3(x_axis, 'basis x axis')
    y_axis = _normalize_vector3(y_axis, 'basis y axis')
    z_axis = _normalize_vector3(z_axis, 'basis z axis')
    # The caller constructs an orthonormal basis, but reject a malformed one
    # rather than silently manufacturing an orientation from skew axes.
    for first, second, label in (
        (x_axis, y_axis, 'basis x/y axes'),
        (x_axis, z_axis, 'basis x/z axes'),
        (y_axis, z_axis, 'basis y/z axes'),
    ):
        if abs(_dot3(first, second)) > 1e-5:
            raise ValueError('%s are not orthogonal' % label)
    m00, m01, m02 = x_axis[0], y_axis[0], z_axis[0]
    m10, m11, m12 = x_axis[1], y_axis[1], z_axis[1]
    m20, m21, m22 = x_axis[2], y_axis[2], z_axis[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = math.sqrt(max(1e-24, trace + 1.0)) * 2.0
        quaternion = (
            (m21 - m12) / scale,
            (m02 - m20) / scale,
            (m10 - m01) / scale,
            0.25 * scale,
        )
    elif m00 > m11 and m00 > m22:
        scale = math.sqrt(max(1e-24, 1.0 + m00 - m11 - m22)) * 2.0
        quaternion = (
            0.25 * scale,
            (m01 + m10) / scale,
            (m02 + m20) / scale,
            (m21 - m12) / scale,
        )
    elif m11 > m22:
        scale = math.sqrt(max(1e-24, 1.0 + m11 - m00 - m22)) * 2.0
        quaternion = (
            (m01 + m10) / scale,
            0.25 * scale,
            (m12 + m21) / scale,
            (m02 - m20) / scale,
        )
    else:
        scale = math.sqrt(max(1e-24, 1.0 + m22 - m00 - m11)) * 2.0
        quaternion = (
            (m02 + m20) / scale,
            (m12 + m21) / scale,
            0.25 * scale,
            (m10 - m01) / scale,
        )
    norm = _vector3_norm(quaternion)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError('basis quaternion is invalid')
    return tuple(value / norm for value in quaternion)


def make_clear_view_reacquisition_poses(
    current_pose,
    target_center_base,
    support_normal_base,
    lateral_offset_m=0.060,
    radial_retreat_m=0.040,
    minimum_contact_clearance_m=0.080,
    current_camera_pose=None,
    envelope_radius_m=0.025,
    opening_width_m=None,
    gripper_geometry=None,
    camera_distance_band_m=None,
    bilateral_jaw_axis_base=None,
    camera_roll_offsets_deg=(0.0,),
    bilateral_azimuth_offsets_deg=None,
):
    """Build symmetric no-contact views with a bounded optical-roll search.

    ``current_pose`` is the measured base-to-tool pose.  When the measured
    ``current_camera_pose`` is supplied, the current tool-to-camera transform
    is preserved and the ROS ``camera_link`` +X optical axis is aimed at the
    target.  The optional argument is omitted only by pure legacy tests where
    tool and camera are collocated and tool +Z is the optical axis.  Runtime
    reacquisition requires both measured poses.

    The target centre is taken from the frozen rich plan, so detector
    centroids and object labels cannot retarget this move.  Candidates are
    returned in configured roll/azimuth order (two tangent sides by default);
    callers rank qualified timed paths before executing one.

    With ``bilateral_jaw_axis_base``, the alternatives view the opposite jaw
    hemisphere at the same elevation and inside the existing distance band.
    This only proposes new measured evidence; it does not assert reachability
    or authorize contact in the absence of a subsequently measured surface.

    The tool/camera segment is wrapped in a conservative, non-zero camera-body
    sphere and the measured Alicia palm/finger CAD boxes are wrapped by their
    half-diagonal spheres.  A centerline outside the contact radius is not
    sufficient when any physical box envelope overlaps it.
    """
    tool_pose = getattr(current_pose, 'pose', current_pose)
    if (
        tool_pose is None
        or not hasattr(tool_pose, 'position')
        or not hasattr(tool_pose, 'orientation')
    ):
        raise ValueError('current tool pose is required')
    camera_stamped = current_camera_pose
    camera_pose = getattr(camera_stamped, 'pose', camera_stamped)
    use_measured_camera = camera_pose is not None
    try:
        raw_rolls = tuple(camera_roll_offsets_deg)
        if not 1 <= len(raw_rolls) <= 13:
            raise ValueError('requires 1..13 roll offsets')
        rolls = tuple(float(value) for value in raw_rolls)
        if (any(isinstance(value, (bool, np.bool_)) for value in raw_rolls)
                or any(not math.isfinite(value) or abs(value) > 180. for value in rolls)
                or len(set(rolls)) != len(rolls) or rolls[0] != 0.
                or (not use_measured_camera and rolls != (0.,))):
            raise ValueError('invalid optical roll offsets or missing measured camera')
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('clear-view roll search: %s' % exc)
    if not use_measured_camera:
        camera_pose = tool_pose
    try:
        current_tool_xyz = tuple(
            float(getattr(tool_pose.position, axis))
            for axis in ('x', 'y', 'z')
        )
        current_camera_xyz = tuple(
            float(getattr(camera_pose.position, axis))
            for axis in ('x', 'y', 'z')
        )
        target_xyz = tuple(float(value) for value in target_center_base)
        if len(target_xyz) != 3:
            raise ValueError('target centre must contain three values')
        support = _normalize_vector3(
            tuple(float(value) for value in support_normal_base),
            'support normal',
        )
        lateral = float(lateral_offset_m)
        radial_retreat = float(radial_retreat_m)
        clearance = float(minimum_contact_clearance_m)
        envelope_radius = float(envelope_radius_m)
        if gripper_geometry is None:
            gripper_geometry = GripperGeometry(
                max_inner_gap_m=ANALYTICAL_MAX_INNER_GAP_M,
                jaw_clearance_each_side_m=0.002,
                finger_size_xyz_m=ANALYTICAL_FINGER_SIZE_XYZ_M,
                palm_size_xyz_m=ANALYTICAL_PALM_SIZE_XYZ_M,
                support_clearance_m=0.003,
            )
        if not isinstance(gripper_geometry, GripperGeometry):
            raise ValueError('gripper_geometry must be a GripperGeometry')
        opening = (
            float(gripper_geometry.max_inner_gap_m)
            if opening_width_m is None
            else float(opening_width_m)
        )
        if (
            not math.isfinite(opening)
            or opening <= 0.0
            or opening > float(gripper_geometry.max_inner_gap_m)
        ):
            raise ValueError('opening_width_m must be finite and in gripper range')
        current_tool_q = _quaternion_xyzw(tool_pose)
        current_camera_q = _quaternion_xyzw(camera_pose)
    except (TypeError, ValueError, AttributeError, OverflowError) as exc:
        raise ValueError('clear-view reacquisition geometry is invalid: %s' % exc)
    if not all(
        math.isfinite(value)
        for value in current_tool_xyz + current_camera_xyz + target_xyz
    ):
        raise ValueError('clear-view positions must be finite')
    if use_measured_camera:
        tool_frame = str(
            getattr(getattr(current_pose, 'header', None), 'frame_id', '') or ''
        )
        camera_frame = str(
            getattr(getattr(current_camera_pose, 'header', None), 'frame_id', '')
            or ''
        )
        if tool_frame and camera_frame and tool_frame != camera_frame:
            raise ValueError('tool and camera poses use different base frames')
    if (
        not math.isfinite(lateral)
        or lateral <= 0.0
        or not math.isfinite(radial_retreat)
        or radial_retreat < 0.0
        or not math.isfinite(clearance)
        or clearance <= 0.0
        or not math.isfinite(envelope_radius)
        or envelope_radius <= 0.0
    ):
        raise ValueError(
            'clear-view offsets, clearance, and non-zero envelope are invalid'
        )

    effective_clearance = clearance + envelope_radius

    target_to_current = tuple(
        current_camera_xyz[index] - target_xyz[index] for index in range(3)
    )
    radial_norm = _vector3_norm(target_to_current)
    if not math.isfinite(radial_norm):
        raise ValueError('clear-view radial direction is non-finite')
    if radial_norm < effective_clearance - 1e-12:
        raise ValueError(
            'current tool envelope is inside minimum contact clearance '
            '(%.6fm < %.6fm)' % (radial_norm, effective_clearance)
        )
    if radial_norm <= 1e-9:
        # A degenerate measured position has no target-to-tool ray.  Infer a
        # stable outward ray from the measured optical axis, then fall back to
        # the support normal only if that axis is also degenerate.
        optical_axis = _rotate_vector(
            current_camera_q,
            (1.0, 0.0, 0.0) if use_measured_camera else (0.0, 0.0, 1.0),
        )
        target_to_current = tuple(-float(value) for value in optical_axis)
        radial_norm = _vector3_norm(target_to_current)
        if radial_norm <= 1e-9:
            target_to_current = support
            radial_norm = 1.0
    radial = tuple(value / radial_norm for value in target_to_current)

    tangent_raw = _cross3(support, radial)
    if _vector3_norm(tangent_raw) <= 1e-9:
        # A top-down view can make the radial ray parallel to the support
        # normal.  Preserve the measured roll when possible and project its
        # local X axis into the support plane.
        measured_x = _rotate_vector(
            current_camera_q,
            (0.0, 1.0, 0.0) if use_measured_camera else (1.0, 0.0, 0.0),
        )
        tangent_raw = tuple(
            measured_x[index] - _dot3(measured_x, support) * support[index]
            for index in range(3)
        )
    if _vector3_norm(tangent_raw) <= 1e-9:
        fallback_axis = (1.0, 0.0, 0.0)
        if abs(_dot3(fallback_axis, support)) > 0.9:
            fallback_axis = (0.0, 1.0, 0.0)
        tangent_raw = _cross3(support, fallback_axis)
    tangent = _normalize_vector3(tangent_raw, 'support-plane tangent')

    radial_distance = radial_norm + radial_retreat
    if camera_distance_band_m is not None:
        # Near-field observation already sits in the 18-22 cm band. A pure
        # lateral translation would leave that band at its outer edge. Orbit
        # the frozen target instead, preserving the measured camera mount and
        # applying the same physical envelope checks below.
        lower, upper = tuple(float(value) for value in camera_distance_band_m)
        if (not use_measured_camera or not math.isfinite(lower)
                or not math.isfinite(upper) or lower <= effective_clearance
                or upper < lower or radial_retreat != 0.0):
            raise ValueError('invalid camera distance band for observation orbit')
        # Use the outer edge of the already reserved observation band. Merely
        # preserving the current radius can leave the palm envelope inside
        # the clearance even when a few millimetres of allowed retreat fit.
        distance = upper
        if lateral >= distance:
            raise ValueError('observation lateral offset exceeds camera distance')
        radial_distance = math.sqrt(distance ** 2 - lateral ** 2)
    midpoint = tuple(
        target_xyz[index] + radial[index] * radial_distance
        for index in range(3)
    )
    if use_measured_camera:
        tool_from_camera_q = _quaternion_multiply(
            _quaternion_inverse(current_tool_q),
            current_camera_q,
        )
        tool_from_camera_translation = _rotate_vector(
            _quaternion_inverse(current_tool_q),
            tuple(
                current_camera_xyz[index] - current_tool_xyz[index]
                for index in range(3)
            ),
        )
    else:
        tool_from_camera_q = (0.0, 0.0, 0.0, 1.0)
        tool_from_camera_translation = (0.0, 0.0, 0.0)
    camera_positions = [tuple(
        midpoint[index] + side * tangent[index] * lateral for index in range(3)
    ) for side in (-1., 1.)]
    if bilateral_jaw_axis_base is not None:
        if not use_measured_camera or camera_distance_band_m is None:
            raise ValueError('bilateral recovery requires measured camera and observation band')
        jaw = _normalize_vector3(tuple(float(v) for v in bilateral_jaw_axis_base),
                                 'bilateral recovery jaw axis')
        if abs(_dot3(jaw, support)) > 1e-6:
            raise ValueError('bilateral recovery jaw axis must lie in the support plane')
        height_fraction = _dot3(radial, support)
        if not 0. < height_fraction < 1.:
            raise ValueError('bilateral recovery requires an oblique view above the support')
        horizontal = distance * math.sqrt(max(0., 1.-height_fraction**2))
        # A small tangent translation keeps looking at the same jaw face.
        # Aim both alternatives across the narrow, physically graspable axis;
        # vary azimuth within that opposite hemisphere for IK reachability.
        # Keep elevation and distance. Optional optical roll preserves the
        # target ray; the task still executes at most one qualified view.
        opposite = -1. if _dot3(radial, jaw) >= 0. else 1.
        across = _normalize_vector3(_cross3(support, jaw), 'bilateral view tangent')
        spread = min(lateral, 0.5 * horizontal)
        facing = math.sqrt(max(0., horizontal**2-spread**2))
        camera_positions = [tuple(target_xyz[i] + distance*height_fraction*support[i]
            + opposite*facing*jaw[i] + side*spread*across[i] for i in range(3))
            for side in (-1., 1.)]
        if bilateral_azimuth_offsets_deg is not None:
            raw_angles = tuple(bilateral_azimuth_offsets_deg)
            angles = tuple(float(v) for v in raw_angles)
            if (not 1 <= len(angles) <= 13 or len(set(angles)) != len(angles)
                    or any(isinstance(v, (bool, np.bool_)) for v in raw_angles)
                    or any(not math.isfinite(v) or abs(v) >= 90. for v in angles)):
                raise ValueError('invalid bilateral azimuth offsets')
            camera_positions = [tuple(target_xyz[i] + distance*height_fraction*support[i]
                + horizontal*(opposite*math.cos(math.radians(angle))*jaw[i]
                              + math.sin(math.radians(angle))*across[i]) for i in range(3))
                for angle in angles]
    elif bilateral_azimuth_offsets_deg is not None:
        raise ValueError('bilateral azimuth search requires a measured jaw axis')
    candidates = []
    rejected_for_clearance = 0
    for camera_roll_deg, candidate_xyz in itertools.product(rolls, camera_positions):
        target_to_candidate = tuple(
            target_xyz[index] - candidate_xyz[index] for index in range(3)
        )
        candidate_distance = _vector3_norm(target_to_candidate)
        if (
            not math.isfinite(candidate_distance)
            or candidate_distance < effective_clearance - 1e-12
        ):
            rejected_for_clearance += 1
            continue
        target_axis = tuple(
            value / candidate_distance for value in target_to_candidate
        )
        if use_measured_camera:
            measured_camera_y = _rotate_vector(
                current_camera_q,
                (0.0, 1.0, 0.0),
            )
            camera_y_raw = tuple(
                measured_camera_y[index]
                - _dot3(measured_camera_y, target_axis) * target_axis[index]
                for index in range(3)
            )
            if _vector3_norm(camera_y_raw) <= 1e-9:
                camera_y_raw = tangent
            camera_y = _normalize_vector3(
                camera_y_raw,
                'clear-view camera y axis',
            )
            camera_z = _normalize_vector3(
                _cross3(target_axis, camera_y),
                'clear-view camera z axis',
            )
            camera_y = _normalize_vector3(
                _cross3(camera_z, target_axis),
                'clear-view camera y axis',
            )
            desired_camera_q = _quaternion_from_basis(
                target_axis,
                camera_y,
                camera_z,
            )
            # Optical roll leaves the camera position, target ray, distance
            # and complementary face unchanged. Recompute the tool position
            # through the original mount, then repeat all CAD checks below.
            desired_camera_q = _quaternion_multiply(desired_camera_q,
                _axis_angle_quaternion((1., 0., 0.), math.radians(camera_roll_deg)))
            quaternion = _quaternion_multiply(
                desired_camera_q,
                _quaternion_inverse(tool_from_camera_q),
            )
            quaternion_norm = math.sqrt(
                sum(value * value for value in quaternion)
            )
            quaternion = tuple(
                value / quaternion_norm for value in quaternion
            )
            rotated_camera_offset = _rotate_vector(
                quaternion,
                tool_from_camera_translation,
            )
            candidate_tool_xyz = tuple(
                candidate_xyz[index] - rotated_camera_offset[index]
                for index in range(3)
            )
        else:
            measured_x = _rotate_vector(current_tool_q, (1.0, 0.0, 0.0))
            x_projected = tuple(
                measured_x[index]
                - _dot3(measured_x, target_axis) * target_axis[index]
                for index in range(3)
            )
            if _vector3_norm(x_projected) <= 1e-9:
                x_projected = tangent
            optical_x = _normalize_vector3(
                x_projected,
                'clear-view optical x axis',
            )
            optical_y = _normalize_vector3(
                _cross3(target_axis, optical_x),
                'clear-view optical y axis',
            )
            quaternion = _quaternion_from_basis(
                optical_x,
                optical_y,
                target_axis,
            )
            candidate_tool_xyz = candidate_xyz

        segment = tuple(
            candidate_xyz[index] - candidate_tool_xyz[index]
            for index in range(3)
        )
        segment_norm_squared = _dot3(segment, segment)
        relative_tool = tuple(
            candidate_tool_xyz[index] - target_xyz[index]
            for index in range(3)
        )
        if segment_norm_squared <= 1e-18:
            envelope_distance = _vector3_norm(relative_tool)
        else:
            fraction = max(
                0.0,
                min(
                    1.0,
                    -_dot3(relative_tool, segment) / segment_norm_squared,
                ),
            )
            envelope_distance = _vector3_norm(
                tuple(
                    relative_tool[index] + fraction * segment[index]
                    for index in range(3)
                )
            )
        if (
            not math.isfinite(envelope_distance)
            or envelope_distance < effective_clearance - 1e-12
        ):
            rejected_for_clearance += 1
            continue
        rotation = np.asarray(
            [
                _rotate_vector(quaternion, (1.0, 0.0, 0.0)),
                _rotate_vector(quaternion, (0.0, 1.0, 0.0)),
                _rotate_vector(quaternion, (0.0, 0.0, 1.0)),
            ],
            dtype=float,
        ).T
        centers = gripper_box_centers(
            candidate_tool_xyz,
            rotation,
            opening,
            gripper_geometry,
            tool_jaw_axis='y',
            tool_finger_length_axis='z',
        )
        cad_boxes = (
            ('left_finger', centers['left_finger'],
             gripper_geometry.finger_size_xyz_m
             + ANALYTICAL_FINGER_BOX_PADDING_XYZ_M),
            ('right_finger', centers['right_finger'],
             gripper_geometry.finger_size_xyz_m
             + ANALYTICAL_FINGER_BOX_PADDING_XYZ_M),
            ('palm', centers['palm'], gripper_geometry.palm_size_xyz_m),
        )
        cad_intrusion = False
        for name, center, size in cad_boxes:
            del name
            radius = 0.5 * _vector3_norm(size)
            cad_distance = _vector3_norm(
                tuple(float(center[index]) - target_xyz[index] for index in range(3))
            ) - radius
            if (
                not math.isfinite(cad_distance)
                or cad_distance < clearance - 1e-12
            ):
                cad_intrusion = True
                break
        if cad_intrusion:
            rejected_for_clearance += 1
            continue
        candidate = deepcopy(current_pose)
        candidate_pose = getattr(candidate, 'pose', candidate)
        candidate_pose.position.x = candidate_tool_xyz[0]
        candidate_pose.position.y = candidate_tool_xyz[1]
        candidate_pose.position.z = candidate_tool_xyz[2]
        candidate_pose.orientation.x = quaternion[0]
        candidate_pose.orientation.y = quaternion[1]
        candidate_pose.orientation.z = quaternion[2]
        candidate_pose.orientation.w = quaternion[3]
        candidates.append(candidate)
    if not candidates:
        raise ValueError(
            'all clear-view candidates enter minimum contact clearance '
            '(rejected=%d minimum %.6fm envelope=%.6fm)' % (
                rejected_for_clearance,
                clearance,
                envelope_radius,
            )
        )
    return tuple(candidates)


def build_bounded_final_visual_refinement(
    current_plan,
    observed_plan,
    max_translation_m,
    max_yaw_rad,
    max_roll_pitch_change_rad,
):
    """Keep measured unknown contact families intact within the original limits.

    Legacy plans without measured contact geometry retain bounded xyz/yaw
    fusion. Neither path authorizes motion; the caller rechecks the complete
    sequence, target binding and simulation before committing.
    """

    def reject(code, reason):
        return PlanValidationResult(False, code, reason), None, {}

    if current_plan is None or observed_plan is None:
        return reject(
            'FINAL_REFINE_PLAN_MISSING',
            'current and observed rich plans are required',
        )
    if str(current_plan.candidate_source) != str(
        observed_plan.candidate_source
    ) or tuple(current_plan.candidate_source_lineage) != tuple(
        observed_plan.candidate_source_lineage
    ):
        return reject(
            'FINAL_REFINE_CANDIDATE_SWITCH',
            'candidate source lineage changed during final refinement',
        )
    try:
        same_track = _plan_target_track_id(current_plan) == _plan_target_track_id(observed_plan)
    except (TypeError, ValueError, AttributeError):
        same_track = False
    if not same_track:
        return reject(
            'FINAL_REFINE_TARGET_CHANGED',
            'target track changed during final refinement',
        )

    current_poses = list(getattr(current_plan, 'poses', ()) or ())
    observed_poses = list(getattr(observed_plan, 'poses', ()) or ())
    if len(current_poses) != 4 or len(observed_poses) != 4:
        return reject(
            'FINAL_REFINE_PLAN_MALFORMED',
            'both rich plans must contain four poses',
        )
    unknown_contact = any(str(getattr(item, 'model_choice', '')) == 'unknown_tabletop'
                          for item in (current_plan, observed_plan))
    try:
        decode_contact_evidence(current_plan)
        decode_contact_evidence(observed_plan, required=unknown_contact)
    except ValueError as exc:
        return reject('CONTACT_EVIDENCE_INVALID', str(exc))
    try:
        for index, pose in enumerate(current_poses):
            validate_finite_pose(pose, 'current pose %d' % index)
        for index, pose in enumerate(observed_poses):
            validate_finite_pose(pose, 'observed pose %d' % index)
        normal_msg = current_plan.object_geometry.support_normal_base
        support_normal = _normalize_vector3(
            (normal_msg.x, normal_msg.y, normal_msg.z),
            'support normal',
        )
        current_grasp = current_poses[2]
        observed_grasp = observed_poses[2]
        translation = (
            float(observed_grasp.position.x)
            - float(current_grasp.position.x),
            float(observed_grasp.position.y)
            - float(current_grasp.position.y),
            float(observed_grasp.position.z)
            - float(current_grasp.position.z),
        )
        translation_norm = _vector3_norm(translation)
        translation_limit = max(0.0, float(max_translation_m))
        if translation_norm > translation_limit + 1e-12:
            return reject(
                'FINAL_REFINE_TRANSLATION_LIMIT',
                'observed grasp center correction %.4fm exceeds %.4fm'
                % (translation_norm, translation_limit),
            )

        current_q = _quaternion_xyzw(current_grasp)
        observed_q = _quaternion_xyzw(observed_grasp)
        current_jaw = _project_unit_to_plane(
            _rotate_vector(current_q, (0.0, 1.0, 0.0)),
            support_normal,
            'current jaw projection',
        )
        observed_jaw = _project_unit_to_plane(
            _rotate_vector(observed_q, (0.0, 1.0, 0.0)),
            support_normal,
            'observed jaw projection',
        )
        yaw_rad = math.atan2(
            _dot3(support_normal, _cross3(current_jaw, observed_jaw)),
            max(-1.0, min(1.0, _dot3(current_jaw, observed_jaw))),
        )
        yaw_limit = max(0.0, float(max_yaw_rad))
        if abs(yaw_rad) > yaw_limit + 1e-12:
            return reject(
                'FINAL_REFINE_YAW_LIMIT',
                'observed yaw correction %.2fdeg exceeds %.2fdeg'
                % (math.degrees(abs(yaw_rad)), math.degrees(yaw_limit)),
            )

        inverse_yaw = _axis_angle_quaternion(support_normal, -yaw_rad)
        current_approach = _normalize_vector3(
            _rotate_vector(current_q, (0.0, 0.0, 1.0)),
            'current approach axis',
        )
        observed_approach_without_yaw = _normalize_vector3(
            _rotate_vector(
                inverse_yaw,
                _rotate_vector(observed_q, (0.0, 0.0, 1.0)),
            ),
            'observed approach axis without yaw',
        )
        roll_pitch_change_rad = math.acos(
            max(
                -1.0,
                min(
                    1.0,
                    _dot3(
                        current_approach,
                        observed_approach_without_yaw,
                    ),
                ),
            )
        )
        roll_pitch_limit = max(
            0.0,
            float(max_roll_pitch_change_rad),
        )
        if roll_pitch_change_rad > roll_pitch_limit + 1e-12:
            return reject(
                'FINAL_REFINE_ROLL_PITCH_LIMIT',
                'observed roll/pitch change %.2fdeg exceeds %.2fdeg'
                % (
                    math.degrees(roll_pitch_change_rad),
                    math.degrees(roll_pitch_limit),
                ),
            )

        if unknown_contact:
            # The measured contact band is tied to all six DOFs of this pose.
            # Mixing its evidence with an old tilt creates an unmeasured
            # family. Keep the fresh family exactly, after the same bounded
            # xyz/yaw/tilt tests above; the caller rechecks the whole path.
            if (str(current_plan.model_choice) != str(observed_plan.model_choice)
                    or _plan_phase(observed_plan) != _CONTACT_EXECUTION_PLAN
                    or not bool(observed_plan.valid)
                    or not plan_id_matches_content(observed_plan)):
                return reject('FINAL_REFINE_PLAN_MALFORMED',
                              'measured refinement requires an intact contact plan')
            return PlanValidationResult(True), deepcopy(observed_plan), {
                'translation_m': translation_norm,
                'yaw_rad': yaw_rad,
                'observed_roll_pitch_change_rad': roll_pitch_change_rad,
            }

        yaw_quaternion = _axis_angle_quaternion(support_normal, yaw_rad)
        old_grasp_xyz = (
            float(current_grasp.position.x),
            float(current_grasp.position.y),
            float(current_grasp.position.z),
        )
        new_grasp_xyz = (
            float(observed_grasp.position.x),
            float(observed_grasp.position.y),
            float(observed_grasp.position.z),
        )
        corrected_poses = []
        for pose in current_poses:
            corrected = deepcopy(pose)
            relative = (
                float(pose.position.x) - old_grasp_xyz[0],
                float(pose.position.y) - old_grasp_xyz[1],
                float(pose.position.z) - old_grasp_xyz[2],
            )
            rotated_relative = _rotate_vector(yaw_quaternion, relative)
            corrected.position.x = new_grasp_xyz[0] + rotated_relative[0]
            corrected.position.y = new_grasp_xyz[1] + rotated_relative[1]
            corrected.position.z = new_grasp_xyz[2] + rotated_relative[2]
            corrected_q = _quaternion_multiply(
                yaw_quaternion,
                _quaternion_xyzw(pose),
            )
            corrected_q_norm = math.sqrt(
                sum(value * value for value in corrected_q)
            )
            corrected.orientation.x = corrected_q[0] / corrected_q_norm
            corrected.orientation.y = corrected_q[1] / corrected_q_norm
            corrected.orientation.z = corrected_q[2] / corrected_q_norm
            corrected.orientation.w = corrected_q[3] / corrected_q_norm
            corrected_poses.append(corrected)

        refined = deepcopy(current_plan)
        refined.header = deepcopy(observed_plan.header)
        refined.object_geometry = deepcopy(observed_plan.object_geometry)
        # Carry the registration evidence that justified this correction into
        # the new plan.  Leaving the old ``NOT_EVALUATED`` status here would
        # make the post-move 3D confirmation reject an otherwise valid rebound.
        for field in (
            'candidate_source',
            'candidate_source_lineage',
            'contact_geometry_evidence',
            'has_candidate_model_width',
            'target_track_id',
            'refinement_status',
            'refinement_inlier_count',
            'refinement_overlap_fraction',
            'refinement_rmse_m',
            'refinement_translation_m',
            'refinement_rotation_deg',
            'refinement_source_clipped',
            'fused_view_count',
        ):
            if hasattr(observed_plan, field):
                setattr(refined, field, deepcopy(getattr(observed_plan, field)))
        refined.poses = corrected_poses
        refined.score = float(observed_plan.score)
        refined.required_open_width_m = max(
            float(current_plan.required_open_width_m),
            float(observed_plan.required_open_width_m),
        )
        refined.diagnostic = (
            'FINAL_VISUAL_REFINE: translation=%.4fm yaw=%.2fdeg '
            'roll_pitch_frozen=1'
            % (translation_norm, math.degrees(yaw_rad))
        )
        refined.valid = True
        try:
            # Preserving the old tilt can differ from the observed final pose.
            # Such a family needs a fresh remote measurement; copying bounds
            # or rehashing cannot authorize the newly constructed contact.
            decode_contact_evidence(refined, required=unknown_contact)
        except ValueError as exc:
            return reject('CONTACT_EVIDENCE_INVALID', str(exc))
        refined.plan_id = compute_plan_id(refined)
        if not plan_id_matches_content(refined):
            return reject(
                'FINAL_REFINE_PLAN_ID_FAILED',
                'corrected rich plan failed canonical integrity',
            )
    except Exception as exc:
        return reject('FINAL_REFINE_INVALID', str(exc))

    metrics = {
        'translation_m': translation_norm,
        'yaw_rad': yaw_rad,
        'observed_roll_pitch_change_rad': roll_pitch_change_rad,
    }
    return PlanValidationResult(True), refined, metrics


def _plan_support_surface_xyz(plan):
    geometry = getattr(plan, 'object_geometry', None)
    center = getattr(
        getattr(geometry, 'pose_base', None),
        'position',
        None,
    )
    size = getattr(geometry, 'size_xyz_m', None)
    normal = getattr(geometry, 'support_normal_base', None)
    center_xyz = (
        float(center.x),
        float(center.y),
        float(center.z),
    )
    height_m = float(size.z)
    if not all(math.isfinite(value) for value in center_xyz):
        raise ValueError('plan geometry center is non-finite')
    if not math.isfinite(height_m) or height_m <= 0.0:
        raise ValueError('plan geometry height is invalid')
    support_normal = _normalize_vector3(
        (normal.x, normal.y, normal.z),
        'support normal',
    )
    return tuple(
        center_xyz[index] + support_normal[index] * 0.5 * height_m
        for index in range(3)
    )


def _poses_same_enough(first, second, position_tolerance_m=0.001, quaternion_tolerance=0.001):
    try:
        first_pose = getattr(first, 'pose', first)
        second_pose = getattr(second, 'pose', second)
        first_position = first_pose.position
        second_position = second_pose.position
        dx = float(first_position.x) - float(second_position.x)
        dy = float(first_position.y) - float(second_position.y)
        dz = float(first_position.z) - float(second_position.z)
        position_delta = math.sqrt(dx * dx + dy * dy + dz * dz)
        first_orientation = first_pose.orientation
        second_orientation = second_pose.orientation
        dot = (
            float(first_orientation.x) * float(second_orientation.x)
            + float(first_orientation.y) * float(second_orientation.y)
            + float(first_orientation.z) * float(second_orientation.z)
            + float(first_orientation.w) * float(second_orientation.w)
        )
    except Exception:
        return False
    return (
        position_delta <= float(position_tolerance_m)
        and 1.0 - min(1.0, abs(dot)) <= float(quaternion_tolerance)
    )


def make_observation_camera_retreat_pose(
    current_tool_pose,
    camera_position_xyz,
    target_position_xyz,
    nominal_distance_m,
    execution_error_vector_xyz,
):
    """Build one measured radial range correction with endpoint feed-forward.

    The function name is retained for compatibility with existing callers.
    A positive radial correction retreats a too-close camera; a negative one
    continues a too-far observation move toward the same live target ray.
    """

    camera = tuple(float(value) for value in camera_position_xyz)
    target = tuple(float(value) for value in target_position_xyz)
    execution_error = tuple(
        float(value) for value in execution_error_vector_xyz
    )
    nominal = float(nominal_distance_m)
    values = camera + target + execution_error + (nominal,)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('observation retreat evidence must be finite')
    if nominal <= 0.0:
        raise ValueError('nominal observation distance must be positive')
    target_to_camera = tuple(
        camera[index] - target[index] for index in range(3)
    )
    current_distance = math.sqrt(
        sum(value * value for value in target_to_camera)
    )
    if current_distance <= 1e-9:
        raise ValueError('camera and target centres must be distinct')
    radial_distance_delta = nominal - current_distance
    if abs(radial_distance_delta) <= 1e-9:
        raise ValueError('observation range correction is already nominal')
    radial_correction = tuple(
        target_to_camera[index]
        * radial_distance_delta
        / current_distance
        for index in range(3)
    )
    command_delta = tuple(
        radial_correction[index] - execution_error[index]
        for index in range(3)
    )
    corrected = deepcopy(current_tool_pose)
    current_position = corrected.pose.position
    current_xyz = (
        float(current_position.x),
        float(current_position.y),
        float(current_position.z),
    )
    if not all(math.isfinite(value) for value in current_xyz):
        raise ValueError('current tool position must be finite')
    current_position.x = current_xyz[0] + command_delta[0]
    current_position.y = current_xyz[1] + command_delta[1]
    current_position.z = current_xyz[2] + command_delta[2]
    return corrected, {
        'current_camera_target_distance_m': float(current_distance),
        'nominal_camera_target_distance_m': float(nominal),
        'radial_correction_xyz_m': [
            float(value) for value in radial_correction
        ],
        # Retain the legacy field so old audit readers do not fail. Its signed
        # vector now has the same generalized meaning as radial_correction.
        'radial_retreat_xyz_m': [
            float(value) for value in radial_correction
        ],
        'correction_direction': (
            'retreat' if radial_distance_delta > 0.0 else 'approach'
        ),
        'execution_error_feedforward_xyz_m': [
            float(-value) for value in execution_error
        ],
        'command_translation_xyz_m': [float(value) for value in command_delta],
        'command_translation_norm_m': math.sqrt(
            sum(value * value for value in command_delta)
        ),
        'orientation_policy': 'preserve_current_measured_tool_orientation',
        'correction_policy': (
            'single_out_of_range_radial_correction_with_current_endpoint_error_feedforward'
        ),
    }


def is_observation_contract_recoverable_execution_failure(message):
    """Identify a submitted strict path whose controller reported failure."""

    return str(message or '').startswith(
        'execute failed from cached plan (strict pose):'
    )


def is_contact_endpoint_recoverable_execution_failure(message):
    """Identify a submitted cached contact path eligible for FK recovery.

    A controller failure is never accepted by itself.  This predicate only
    proves that the cached strict/cartesian path was actually submitted; the
    task-scoped driver lease and unchanged measured Cartesian endpoint
    contract remain mandatory before the contact sequence may continue.
    """

    text = str(message or '')
    return text.startswith(
        'execute failed from cached plan (strict pose):'
    ) or text.startswith(
        'execute failed from cached plan (cartesian):'
    )


class GraspTaskNode:
    def __init__(self):
        self.latest_obj = None
        self.latest_obj_time = None
        self.latest_visual_obj = None
        self.latest_visual_obj_time = None
        self.latest_target_geometry = None
        self.target_instance_association_threshold_m = rospy.get_param(
            '/grasp_6d/remote/target_instance_association_threshold_m', 0.08
        )
        self.latest_grasp6d_plan = None
        self.latest_grasp6d_preview_plan = None
        self.latest_grasp6d_legacy_plan = None
        self._bound_execution_plan = None
        self._bound_execution_plan_id = ''
        self._bound_execution_plan_digest = ''
        self._execution_authority_revoked = False
        self._direct_contact_started_budget = None
        self._bound_target_occlusion_allowed = False
        self._last_execution_plan_event = ''
        self._last_measured_endpoint_sample = None
        self._last_measured_aperture_sample = None
        self._last_observation_camera_range_evidence = None
        self._last_measured_observation_envelope_sample = None
        self._last_contact_execution_failure = None
        self._grasp6d_watermark_stamp_ns = 0
        self._grasp6d_watermark_plan_id = ''
        self._grasp6d_watermark_tombstoned = False
        self._grasp6d_plan_lock = threading.RLock()
        self._start_lock = threading.RLock()
        self._start_inflight = False
        self.latest_joint_state = None
        self.latest_accepted_joint_state = None
        self._following_evidence_lock = threading.RLock()
        self._following_sdk_history = deque(maxlen=128)
        self._following_accepted_history = deque(maxlen=128)
        self._following_epoch_ns = None
        self._following_fk_cache = None
        self.latest_actuation_status = ''
        self.latest_actuation_status_time = None
        self.latest_raw_detection = False
        self.latest_raw_detection_time = None
        self.active = False
        self._near_field_active = None
        self._near_field_phase_id = 0
        self._near_field_phase_started_sec = 0.0
        self._near_field_phase_deadline_sec = 0.0
        self._near_field_phase_started_ns = 0
        self._near_field_phase_deadline_ns = 0
        self._near_field_reference_center_base = None
        # A clear-view move is a bounded observation aid, never a retry loop.
        # The counter is reset at each new task start and consumed before the
        # first candidate preflight so unreachable candidates cannot trigger a
        # second physical observation move.
        self._clear_view_reacquisition_attempts = 0
        self._clear_view_reacquisition_minimum_stamp_ns = 0
        self._final_refine_move_pose = None
        self._final_refine_strict_execute_pose = None
        self.stage = GraspStages.IDLE
        self.tf_buffer = None
        self.tf_listener = None
        if tf2_ros is not None and bool(rospy.get_param('/handeye/use_tf', True)):
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.pub = rospy.Publisher(
            '/grasp/state',
            GraspState,
            queue_size=10,
            latch=True,
        )
        self.near_field_pub = rospy.Publisher(
            '/grasp/near_field_active',
            Bool,
            queue_size=1,
            latch=True,
        )
        self.near_field_phase_pub = rospy.Publisher(
            '/grasp/near_field_phase',
            NearFieldPlanningPhase,
            queue_size=1,
            latch=True,
        )
        rospy.Subscriber('/perception/object', ObjectPose, self.obj_cb, queue_size=1)
        rospy.Subscriber(
            '/grasp_6d/object_geometry', ObjectGeometry,
            self.target_geometry_cb, queue_size=1,
        )
        rospy.Subscriber(
            rospy.get_param(
                '/grasp/grasp6d_enriched_plan_topic',
                '/grasp_6d/plan_enriched',
            ),
            Grasp6DPlan,
            self.grasp6d_plan_cb,
            queue_size=1,
        )
        rospy.Subscriber(
            rospy.get_param('/grasp/grasp6d_plan_topic', '/grasp_6d/plan'),
            PoseArray,
            self.grasp6d_legacy_plan_cb,
            queue_size=1,
        )
        rospy.Subscriber(
            '/grasp_6d/preview_plan_enriched',
            Grasp6DPlan,
            self.grasp6d_preview_plan_cb,
            queue_size=1,
        )
        rospy.Subscriber('/joint_states', JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber(
            '/alicia_d/accepted_joint_states', JointState,
            self.accepted_joint_cb, queue_size=1,
        )
        rospy.Subscriber('/alicia_d/sdk_command', JointState,
                         self.following_sdk_cb, queue_size=20)
        rospy.Subscriber('/alicia_d/control_reference_epoch', Header,
                         self.following_epoch_cb, queue_size=1)
        rospy.Subscriber('/gui/joint_direct_mode', Bool,
                         self._direct_contact_gui_mode_cb, queue_size=1)
        rospy.Subscriber(
            '/alicia_d/actuation_status',
            String,
            self.actuation_status_cb,
            queue_size=1,
        )
        rospy.Subscriber('/perception/raw_object_detected', Bool, self.raw_detection_cb, queue_size=1)
        rospy.Service('/grasp/start', StartGrasp, self.start_cb)
        rospy.Service(
            '/grasp/current_plan',
            TriggerZero,
            self.current_plan_cb,
        )
        rospy.Service('/grasp/stop', StopGrasp, self.stop_cb)
        rospy.loginfo('GraspTaskNode ready')
        self._set_near_field_active(False, force=True)
        self.set_state(GraspStages.IDLE, 'ready')

    def obj_cb(self, msg):
        if not msg.detected:
            self.latest_visual_obj = None
            self.latest_visual_obj_time = None
            with self._grasp6d_plan_guard():
                if self._target_occlusion_allowed_locked():
                    rospy.logwarn_throttle(
                        1.0,
                        'Preserving frozen 6D execution authority through close-range target occlusion',
                    )
                    return
                self.latest_obj = None
                self.latest_obj_time = None
                self._clear_grasp6d_authority()
            return
        gcfg = rospy.get_param('/grasp', {})
        confidence = float(getattr(msg, 'confidence', 1.0) or 0.0)
        now = rospy.Time.now()
        # Preserve low-confidence close-range detections for visual retargeting.
        # Candidate generation still uses latest_obj and its stricter threshold.
        self.latest_visual_obj = msg
        self.latest_visual_obj_time = now
        source_stamp = self._object_source_stamp(msg)
        source_age = (
            float('inf')
            if source_stamp is None
            else _stamp_seconds(now) - _stamp_seconds(source_stamp)
        )
        source_validity = self._configured_target_observation_validity(gcfg)
        if (
            source_stamp is None
            or not math.isfinite(source_age)
            or source_age < 0.0
            or source_age > source_validity
        ):
            rospy.logwarn_throttle(
                1.0,
                'Grasp ignored stale object source age %.3fs outside [0, %.3f]s',
                source_age,
                source_validity,
            )
            with self._grasp6d_plan_guard():
                if self._target_occlusion_allowed_locked():
                    rospy.logwarn_throttle(
                        1.0,
                        'Preserving frozen 6D execution authority through stale close-range target observation',
                    )
                    return
                self.latest_obj = None
                self.latest_obj_time = None
                self._clear_grasp6d_authority()
            return
        min_confidence = self._cfg_float(gcfg, 'min_object_confidence', 0.50)
        if confidence < min_confidence:
            rospy.logwarn_throttle(
                1.0,
                'Grasp ignored low-confidence object %.3f < %.3f',
                confidence,
                min_confidence,
            )
            with self._grasp6d_plan_guard():
                if self._target_occlusion_allowed_locked():
                    rospy.logwarn_throttle(
                        1.0,
                        'Preserving frozen 6D execution authority through low-confidence close-range target observation',
                    )
                    return
                self.latest_obj = None
                self.latest_obj_time = None
                self._clear_grasp6d_authority()
            return

        previous = getattr(self, 'latest_obj', None)
        previous_time = getattr(self, 'latest_obj_time', None)
        max_jump = self._cfg_float(gcfg, 'max_object_jump_m', 0.12)
        jump_window = self._cfg_float(gcfg, 'object_jump_filter_window_sec', 4.0)
        if previous is not None and previous_time is not None and max_jump > 0.0:
            try:
                age = (now - previous_time).to_sec()
            except Exception:
                age = float('inf')
            jump = self._object_distance(previous, msg)
            if age <= jump_window and jump > max_jump:
                rospy.logwarn_throttle(
                    1.0,
                    'Grasp ignored object jump %.3f m > %.3f m within %.1fs',
                    jump,
                    max_jump,
                    jump_window,
                )
                with self._grasp6d_plan_guard():
                    self.latest_obj = None
                    self.latest_obj_time = None
                    self._clear_grasp6d_authority()
                return

        # Live authority updates share the plan RLock with physical commits so
        # a drift-changing observation cannot cross the action boundary.
        with self._grasp6d_plan_guard():
            # Repeated delivery of one source frame must not renew freshness.
            source_ns = _stamp_nanoseconds(source_stamp)
            previous_receipt_ns = getattr(self, '_latest_obj_received_source_ns',
                _stamp_nanoseconds(getattr(self, 'latest_obj_time', None)))
            if source_ns > previous_receipt_ns:
                self._latest_obj_received_monotonic = time.monotonic()
                self._latest_obj_received_source_ns = source_ns
            self.latest_obj = msg
            self.latest_obj_time = source_stamp

    @staticmethod
    def _object_source_stamp(msg):
        primary = getattr(getattr(msg, 'header', None), 'stamp', None)
        if _stamp_nanoseconds(primary) > 0:
            return primary
        fallback = getattr(
            getattr(getattr(msg, 'pose_base', None), 'header', None),
            'stamp',
            None,
        )
        if _stamp_nanoseconds(fallback) > 0:
            return fallback
        return None

    def joint_cb(self, msg):
        self.latest_joint_state = msg

    def accepted_joint_cb(self, msg):
        # Unlike /joint_states, this topic is never a heartbeat re-publication.
        self.latest_accepted_joint_state = msg
        with self._following_evidence_lock:
            self._following_accepted_history.append(deepcopy(msg))

    def following_sdk_cb(self, msg):
        with self._following_evidence_lock:
            self._following_sdk_history.append(deepcopy(msg))

    def following_epoch_cb(self, msg):
        stamp = _stamp_nanoseconds(msg.stamp)
        with self._following_evidence_lock:
            if msg.frame_id != 'sdk_reference_epoch' or stamp <= 0:
                self._following_epoch_ns = None
                self._following_sdk_history.clear()
                self._following_accepted_history.clear()
            elif self._following_epoch_ns is None or stamp > self._following_epoch_ns:
                self._following_epoch_ns = stamp
                self._following_sdk_history.clear()
                self._following_accepted_history.clear()
        with self._grasp6d_plan_guard():
            budget = getattr(self, '_direct_contact_started_budget', None)
            if budget is not None and self._following_epoch_ns != budget.bindings['epoch_ns']:
                budget.revoke()

    def _direct_contact_gui_mode_cb(self, msg):
        if msg.data is True:
            with self._grasp6d_plan_guard():
                budget = getattr(self, '_direct_contact_started_budget', None)
                if budget is not None:
                    budget.revoke()

    def actuation_status_cb(self, msg):
        self.latest_actuation_status = str(
            getattr(msg, 'data', '') or ''
        ).strip()
        self.latest_actuation_status_time = rospy.Time.now()

    def _automatic_actuation_gate(self, gcfg, now_sec=None):
        if rospy.get_param('/gui/joint_direct_mode', False) is True:
            return False, 'MANUAL_CONTROL_ACTIVE: joint sliders own motion'
        if not self._cfg_bool(
            gcfg,
            'require_actuation_confirmation',
            False,
        ):
            return True, ''
        status = str(
            getattr(self, 'latest_actuation_status', '') or ''
        ).strip()
        received = getattr(
            self,
            'latest_actuation_status_time',
            None,
        )
        if now_sec is None:
            now_sec = _stamp_seconds(rospy.Time.now())
        age = (
            float('inf')
            if received is None
            else float(now_sec) - _stamp_seconds(received)
        )
        freshness = max(
            0.0,
            self._cfg_float(
                gcfg,
                'actuation_confirmation_freshness_sec',
                2.0,
            ),
        )
        if status.split(':', 1)[0] != 'CONFIRMED':
            return (
                False,
                'ACTUATION_UNCONFIRMED: %s'
                % (status or 'status missing'),
            )
        if not math.isfinite(age) or age < 0.0 or age > freshness:
            return (
                False,
                (
                    'ACTUATION_UNCONFIRMED: confirmation age %.3fs '
                    'exceeds %.3fs'
                )
                % (age, freshness),
            )
        return True, ''

    def _actuation_bootstrap_allowed(self, gcfg):
        if rospy.get_param('/gui/joint_direct_mode', False) is True:
            return False
        from alicia_flexible_grasp.robot.actuation_bootstrap import PENDING_BOOTSTRAP_STATES
        if not (self._cfg_bool(gcfg, 'auto_confirm_actuation_from_observation', False)
                and self._cfg_bool(gcfg, 'use_grasp6d_plan', False)):
            return False
        stamp = getattr(self, 'latest_actuation_status_time', None)
        age = float('inf') if stamp is None else _stamp_seconds(rospy.Time.now()) - _stamp_seconds(stamp)
        return (0.0 <= age <= 2.0 and getattr(self, 'latest_actuation_status', '') in PENDING_BOOTSTRAP_STATES)

    def _automatic_start_stationarity_gate(self, gcfg):
        if not self._cfg_bool(gcfg, 'require_actuation_confirmation', False):
            return True, ''
        try:
            min_sec = float(gcfg.get('motion_settle_min_sec', 0.8))
            sample_period = float(gcfg.get('motion_settle_sample_sec', 0.05))
            epsilon = float(gcfg.get('motion_settle_position_epsilon_rad', 0.0025))
            required = max(2, int(gcfg.get('motion_settle_required_samples', 3)))
            if not all(math.isfinite(value) for value in (min_sec, sample_period, epsilon)):
                raise ValueError('non-finite stationarity policy')
            # This is a start-time snapshot of the accepted encoder stream.
            # A live, confirmed actuation response does not establish stillness.
            with self._following_evidence_lock:
                epoch = self._following_epoch_ns
                accepted_stationary_window(
                    tuple(self._following_accepted_history),
                    now_sec=rospy.Time.now().to_sec(), epoch_ns=epoch, after_ns=epoch,
                    duration_sec=max(0.0, min_sec, max(0.02, sample_period) * (required-1)),
                    position_epsilon_rad=max(0.0, epsilon), minimum_samples=required,
                )
        except (AttributeError, TypeError, ValueError, OverflowError) as exc:
            return False, 'ACTUATION_START_NOT_STATIONARY: %s' % exc
        return True, ''

    def _bootstrap_bound_actuation(self, plan, gcfg):
        if is_silhouette_observation_plan(plan):
            self.set_state(GraspStages.FAILED, 'DIAGNOSTIC_OBSERVATION_REQUIRES_CONFIRMED_ACTUATION')
            return False
        if plan is None or _plan_phase(plan) != _FAR_FIELD_OBSERVATION_PLAN:
            self.set_state(GraspStages.FAILED, 'ACTUATION_PREFIX_REQUIRES_FAR_FIELD_OBSERVATION')
            return False
        if not self._actuation_bootstrap_allowed(gcfg):
            self.set_state(GraspStages.FAILED, 'ACTUATION_PREFIX_STATE_CHANGED')
            return False
        observation = observation_plan_pose(plan)
        rospy.wait_for_service('/supervisor/confirm_actuation_for_observation', timeout=5.0)
        service = rospy.ServiceProxy('/supervisor/confirm_actuation_for_observation', SetTargetPose)
        self.set_state(GraspStages.MOVE_PREGRASP, 'confirming actuation along bounded observation prefix')
        validation, response = self._invoke_plan_bound_action(
            plan, gcfg, 'actuation observation prefix', lambda: service(observation, True),
        )
        if not validation.ok or response is None or not response.success:
            reason = validation.reason if not validation.ok else getattr(response, 'message', 'no response')
            self.set_state(GraspStages.FAILED, 'ACTUATION_BOOTSTRAP_FAILED: ' + reason)
            return False
        confirmed, reason = self._automatic_actuation_gate(gcfg)
        if not confirmed:
            self.set_state(GraspStages.FAILED, reason)
        return confirmed

    def raw_detection_cb(self, msg):
        self.latest_raw_detection = bool(msg.data)
        self.latest_raw_detection_time = rospy.Time.now()

    def target_geometry_cb(self, msg):
        """Use the remote geometric track, never a detector class, for revocation."""
        with self._grasp6d_plan_guard():
            incoming_stamp = _stamp_nanoseconds(getattr(getattr(msg, 'header', None), 'stamp', None))
            previous = getattr(self, 'latest_target_geometry', None)
            previous_stamp = _stamp_nanoseconds(getattr(getattr(previous, 'header', None), 'stamp', None))
            if incoming_stamp <= 0 or incoming_stamp < previous_stamp:
                return
            if (not bool(getattr(msg, 'valid', False))
                    and str(getattr(msg, 'failure_reason', '')).partition(':')[0].strip() == 'TARGET_LOST'
                    and self._target_occlusion_allowed_locked()):
                # Retain the last measured geometry along with the frozen plan.
                # This is the same narrow loss exception as the ObjectPose path.
                return
            self.latest_target_geometry = deepcopy(msg)
            frozen = getattr(self, '_bound_execution_plan', None)
            if frozen is None or incoming_stamp < _stamp_nanoseconds(frozen.header.stamp):
                return
            if not bool(getattr(msg, 'valid', False)):
                self._execution_authority_revoked = True
                self._last_execution_plan_event = 'TARGET_GEOMETRY_INVALID'
                return
            try:
                incoming_track = validate_track_id(msg.target_track_id)
                frozen_track = _plan_target_track_id(frozen)
                incoming_point = msg.pose_base.position
                incoming_center = (
                    float(incoming_point.x),
                    float(incoming_point.y),
                    float(incoming_point.z),
                )
                frozen_center = self._plan_geometry_center_xyz(frozen)
                threshold = self._target_association_threshold({})
                try:
                    now_ns = _stamp_nanoseconds(rospy.Time.now())
                except Exception:
                    # Unit-constructed nodes have no initialized ROS clock.
                    now_ns = 0
                future_tolerance_ns = int(round(
                    self._configured_target_observation_validity({}) * 1e9
                ))
                associated = bool(
                    incoming_track == frozen_track
                    and _finite_geometry(msg)
                    and msg.header.frame_id == frozen.header.frame_id
                    and frozen_center is not None
                    and threshold is not None
                    and (
                        now_ns <= 0
                        or incoming_stamp - now_ns <= future_tolerance_ns
                    )
                    and math.sqrt(sum(
                        (incoming_center[index] - frozen_center[index]) ** 2
                        for index in range(3)
                    )) <= threshold
                )
            except (
                TypeError,
                ValueError,
                AttributeError,
                IndexError,
                OverflowError,
            ):
                associated = False
            if not associated:
                self._execution_authority_revoked = True
                self._last_execution_plan_event = 'TARGET_GEOMETRY_TRACK_INVALID'

    def grasp6d_plan_cb(self, msg):
        result = validate_execution_plan(
            msg,
            _stamp_seconds(rospy.Time.now()),
            self._configured_plan_validity({}),
        )
        with self._grasp6d_plan_guard():
            current = getattr(self, 'latest_grasp6d_plan', None)
            self._seed_grasp6d_watermark_locked(current)
            incoming_ns = _stamp_nanoseconds(
                getattr(getattr(msg, 'header', None), 'stamp', None)
            )
            incoming_id = str(getattr(msg, 'plan_id', '') or '')
            execution_frozen = (
                bool(getattr(self, 'active', False))
                and getattr(self, '_bound_execution_plan', None) is not None
            )
            if execution_frozen and bool(getattr(msg, 'valid', False)):
                if result.ok and incoming_ns >= _stamp_nanoseconds(self._bound_execution_plan.header.stamp):
                    if _plan_target_track_id(msg) != _plan_target_track_id(self._bound_execution_plan):
                        self._execution_authority_revoked = True
                        self._last_execution_plan_event = 'TARGET_GEOMETRY_TRACK_INVALID'
                        return
                self._last_execution_plan_event = 'EXECUTION_FROZEN'
                rospy.logwarn(
                    'Ignored rich 6D plan %s: EXECUTION_FROZEN (%s)',
                    incoming_id,
                    result.code if not result.ok else 'VALID_REPLACEMENT',
                )
                return
            if not result.ok:
                if (
                    execution_frozen
                    and result.code == 'TARGET_LOST'
                    and self._target_occlusion_allowed_locked()
                ):
                    self._last_execution_plan_event = (
                        'EXECUTION_FROZEN_TARGET_OCCLUDED'
                    )
                    rospy.logwarn_throttle(
                        1.0,
                        'Ignored TARGET_LOST execution tombstone during '
                        'expected close-range occlusion',
                    )
                    return
                if execution_frozen:
                    self._execution_authority_revoked = True
                    self._last_execution_plan_event = (
                        'EXECUTION_AUTHORITY_REVOKED'
                    )
                if incoming_ns > self._grasp6d_watermark_stamp_ns:
                    self._grasp6d_watermark_stamp_ns = incoming_ns
                    self._grasp6d_watermark_plan_id = incoming_id
                if self._grasp6d_watermark_stamp_ns > 0:
                    self._grasp6d_watermark_tombstoned = True
                self.latest_grasp6d_plan = None
                rospy.logwarn_throttle(
                    1.0,
                    'Rejected rich 6D plan %s: %s',
                    result.code,
                    result.reason,
                )
                return
            replayed_source = (
                incoming_ns < self._grasp6d_watermark_stamp_ns
                or (
                    incoming_ns == self._grasp6d_watermark_stamp_ns
                    and (
                        self._grasp6d_watermark_tombstoned
                        or not strict_plan_id_equal(
                            incoming_id, self._grasp6d_watermark_plan_id
                        )
                    )
                )
            )
            if replayed_source:
                if self._grasp6d_watermark_stamp_ns > 0:
                    self._grasp6d_watermark_tombstoned = True
                self.latest_grasp6d_plan = None
                rospy.logwarn(
                    'Rejected rich 6D plan PLAN_REPLAYED: older, conflicting, or tombstoned source timestamp'
                )
                return
            if incoming_ns > self._grasp6d_watermark_stamp_ns:
                self._grasp6d_watermark_stamp_ns = incoming_ns
                self._grasp6d_watermark_plan_id = incoming_id
                self._grasp6d_watermark_tombstoned = False
            self.latest_grasp6d_plan = deepcopy(msg)
            rospy.loginfo(
                'Accepted rich 6D execution plan plan_id=%s source_stamp_ns=%d',
                incoming_id,
                incoming_ns,
            )

    def grasp6d_preview_plan_cb(self, msg):
        """Cache Preview for diagnostics without changing execution authority."""
        self.latest_grasp6d_preview_plan = deepcopy(msg)

    def grasp6d_legacy_plan_cb(self, msg):
        # Compatibility visualization only. Never assign execution authority.
        self.latest_grasp6d_legacy_plan = deepcopy(msg)

    def _grasp6d_plan_guard(self):
        lock = getattr(self, '_grasp6d_plan_lock', None)
        if lock is None:
            lock = threading.RLock()
            self._grasp6d_plan_lock = lock
        return lock

    def _start_guard(self):
        lock = getattr(self, '_start_lock', None)
        if lock is None:
            lock = threading.RLock()
            self._start_lock = lock
        return lock

    def _seed_grasp6d_watermark_locked(self, current=None):
        if not hasattr(self, '_grasp6d_watermark_stamp_ns'):
            self._grasp6d_watermark_stamp_ns = 0
            self._grasp6d_watermark_plan_id = ''
            self._grasp6d_watermark_tombstoned = False
        if current is None:
            current = getattr(self, 'latest_grasp6d_plan', None)
        if current is not None and self._grasp6d_watermark_stamp_ns <= 0:
            self._grasp6d_watermark_stamp_ns = _stamp_nanoseconds(
                getattr(getattr(current, 'header', None), 'stamp', None)
            )
            self._grasp6d_watermark_plan_id = str(
                getattr(current, 'plan_id', '') or ''
            )
            self._grasp6d_watermark_tombstoned = False

    def _clear_grasp6d_authority(self, expected_plan_id=None):
        with self._grasp6d_plan_guard():
            if getattr(self, '_bound_execution_plan', None) is not None:
                self._execution_authority_revoked = True
                self._last_execution_plan_event = 'EXECUTION_AUTHORITY_REVOKED'
            current = getattr(self, 'latest_grasp6d_plan', None)
            self._seed_grasp6d_watermark_locked(current)
            if (
                expected_plan_id is not None
                and current is not None
                and str(getattr(current, 'plan_id', '') or '')
                != str(expected_plan_id)
            ):
                return False
            if self._grasp6d_watermark_stamp_ns > 0:
                self._grasp6d_watermark_tombstoned = True
            self.latest_grasp6d_plan = None
            return True

    @staticmethod
    def _execution_plan_digest(plan):
        wire = io.BytesIO()
        plan.serialize(wire)
        return hashlib.sha256(wire.getvalue()).hexdigest()

    def _freeze_execution_plan(
        self,
        plan,
        allow_target_occlusion=False,
    ):
        frozen = deepcopy(plan)
        if not plan_id_matches_content(frozen):
            raise ValueError('cannot freeze an invalid rich execution plan')
        digest = self._execution_plan_digest(frozen)
        with self._grasp6d_plan_guard():
            self._bound_execution_plan = frozen
            self._bound_execution_plan_id = str(frozen.plan_id)
            self._bound_execution_plan_digest = digest
            self._execution_authority_revoked = False
            self._bound_target_occlusion_allowed = bool(
                allow_target_occlusion
            )
            self._last_execution_plan_event = 'EXECUTION_FROZEN'
        return deepcopy(frozen)

    def _clear_bound_execution_plan(self):
        with self._grasp6d_plan_guard():
            self._bound_execution_plan = None
            self._bound_execution_plan_id = ''
            self._bound_execution_plan_digest = ''
            self._execution_authority_revoked = False
            self._bound_target_occlusion_allowed = False

    def set_state(self, stage, message='', success=False):
        self.stage = stage
        self._last_state_message = message
        msg = GraspState()
        msg.header.stamp = rospy.Time.now()
        budget = getattr(self, '_direct_contact_started_budget', None)
        if self.active and budget is not None and budget.first_active_publication:
            # Both processes derive the original deadline from this exact
            # transition, even if preflight delays the first state publication.
            stamp = budget.start_stamp_ns
            msg.header.stamp = rospy.Time(stamp//10**9, stamp%10**9)
            budget.first_active_publication = False
        msg.stage = int(stage)
        msg.state = STATE_NAMES.get(stage, 'UNKNOWN')
        msg.active = self.active
        msg.success = success
        msg.message = message
        self.pub.publish(msg)
        # Optional diagnostic mirror receives the exact published stamp,
        # including the original direct-contact first-active budget stamp.
        # Observability must never change task progression or action results.
        try:
            hook = getattr(self, '_task_state_published', None)
            if callable(hook):
                hook(msg)
        except Exception:
            pass
        rospy.loginfo('[Grasp] %s %s', msg.state, message)

    def _set_near_field_active(
        self,
        active,
        force=False,
        budget_sec=None,
        reference_plan=None,
        absolute_deadline_sec=None,
        reference_object=None,
        planning_stage='contact_replan',
        absolute_deadline_ns=None,
    ):
        """Publish the explicit near-field planning phase without moving hardware."""

        active = bool(active)
        previous = getattr(self, '_near_field_active', None)
        self._near_field_active = active
        if previous == active and not force:
            return False
        try:
            now = rospy.Time.now()
        except Exception:
            # Unit-constructed nodes have no initialized ROS clock. Production
            # construction always runs after rospy.init_node.
            now = rospy.Time(0)
        now_sec = _stamp_seconds(now)
        phase_id = int(getattr(self, '_near_field_phase_id', 0) or 0)
        if active:
            phase_id += 1
            try:
                requested_budget_sec = float(
                    30.0 if budget_sec is None else budget_sec
                )
            except (TypeError, ValueError, OverflowError):
                requested_budget_sec = float('nan')
            if (
                not math.isfinite(requested_budget_sec)
                or requested_budget_sec <= 0.0
            ):
                raise ValueError(
                    'near-field phase budget must be finite and positive'
                )
            deadline_sec = now_sec + requested_budget_sec
            if absolute_deadline_sec is not None:
                absolute = float(absolute_deadline_sec)
                if not math.isfinite(absolute) or absolute <= now_sec:
                    raise ValueError('near-field absolute deadline must be in the future')
                deadline_sec = min(deadline_sec, absolute)
            exact_deadline = None
            if absolute_deadline_ns is not None:
                if (type(absolute_deadline_ns) is not int
                        or absolute_deadline_ns <= now.to_nsec()):
                    raise ValueError('near-field exact deadline must be a future integer')
                deadline_ns = min(absolute_deadline_ns,
                    now.to_nsec()+int(requested_budget_sec*1e9))
                if absolute_deadline_sec is not None:
                    deadline_ns = min(deadline_ns, rospy.Time.from_sec(absolute_deadline_sec).to_nsec())
                if deadline_ns <= now.to_nsec():
                    raise ValueError('near-field exact budget quantizes to an expired deadline')
                exact_deadline = rospy.Time(deadline_ns//10**9, deadline_ns%10**9)
                deadline_sec = exact_deadline.to_sec()
        else:
            deadline_sec = 0.0
            self._near_field_reference_center_base = None
        self._near_field_phase_id = phase_id
        phase = NearFieldPlanningPhase()
        phase.header.stamp = now
        phase.header.frame_id = 'base_link'
        phase.active = active
        phase.phase_id = phase_id
        phase.deadline = (
            exact_deadline if active and exact_deadline is not None else rospy.Time.from_sec(deadline_sec)
            if deadline_sec > 0.0
            else rospy.Time(0)
        )
        # The published ROS timestamps own phase identity. At Unix epochs,
        # float(ns)*1e-9 and Time.to_sec() can differ by one ULP, and neither
        # seconds representation round-trips arbitrary nanoseconds exactly.
        self._near_field_phase_started_ns = phase.header.stamp.to_nsec() if active else 0
        self._near_field_phase_deadline_ns = phase.deadline.to_nsec() if active else 0
        self._near_field_phase_started_sec = phase.header.stamp.to_sec() if active else 0.0
        self._near_field_phase_deadline_sec = phase.deadline.to_sec() if active else 0.0
        phase.reference_center_valid = False
        phase.reference_label = ''
        phase.reference_target_track_id = ''
        phase.reference_source_stamp = rospy.Time(0)
        phase.planning_stage = planning_stage if active else 'contact_replan'
        if active and reference_plan is not None:
            with self._grasp6d_plan_guard():
                reference_object = deepcopy(reference_object if reference_object is not None
                                            else getattr(self, 'latest_obj', None))
            reference_label = str(
                getattr(reference_object, 'label', '') or ''
            ).strip().lower()
            reference_surface = self._object_xyz(reference_object)
            reference_source_stamp = self._object_source_stamp(
                reference_object
            )
            try:
                planned_surface = _plan_support_surface_xyz(reference_plan)
                planned_center = self._plan_geometry_center_xyz(
                    reference_plan
                )
            except Exception:
                planned_surface = None
                planned_center = None
            if (
                reference_object is not None
                and bool(getattr(reference_object, 'detected', False))
                and self._observed_target_matches_plan(reference_plan, reference_object, {})
                and reference_surface is not None
                and planned_surface is not None
                and planned_center is not None
                and _stamp_nanoseconds(reference_source_stamp) > 0
            ):
                correction = tuple(
                    float(reference_surface[index])
                    - float(planned_surface[index])
                    for index in range(3)
                )
                reference_center = tuple(
                    float(planned_center[index]) + correction[index]
                    for index in range(3)
                )
                if all(
                    math.isfinite(value)
                    for value in correction + reference_center
                ):
                    phase.reference_center_valid = True
                    phase.reference_label = reference_label
                    phase.reference_target_track_id = _plan_target_track_id(reference_plan)
                    phase.reference_center_base.x = reference_center[0]
                    phase.reference_center_base.y = reference_center[1]
                    phase.reference_center_base.z = reference_center[2]
                    phase.reference_source_stamp = reference_source_stamp
                    self._near_field_reference_center_base = (
                        reference_center
                    )
                    rospy.loginfo(
                        (
                            'Near-field phase %d carries reached-view center '
                            'reference xyz=(%.4f, %.4f, %.4f), correction='
                            '(%.1f, %.1f, %.1f)mm'
                        ),
                        phase_id,
                        reference_center[0],
                        reference_center[1],
                        reference_center[2],
                        correction[0] * 1000.0,
                        correction[1] * 1000.0,
                        correction[2] * 1000.0,
                    )
        if active and planning_stage in ('final_refinement', 'post_refine_confirmation'):
            from alicia_flexible_grasp.grasp.refinement_continuity import binding_from_phase
            phase.reference_contact_plan = deepcopy(reference_plan)
            # Validate before publication. The receiver also binds this exact
            # plan and phase; candidate filtering never grants execution.
            binding_from_phase(phase, {})
        phase_publisher = getattr(self, 'near_field_phase_pub', None)
        # Preserve the exact message (including integer source/start times)
        # for internal continuation audit binding; this grants no authority.
        self._published_near_field_phase = deepcopy(phase)
        if phase_publisher is not None and callable(
            getattr(phase_publisher, 'publish', None)
        ):
            phase_publisher.publish(phase)
        publisher = getattr(self, 'near_field_pub', None)
        if publisher is not None and callable(
            getattr(publisher, 'publish', None)
        ):
            publisher.publish(Bool(data=active))
        rospy.loginfo(
            '6D planning phase signal: %s',
            'near_field' if active else 'far_field',
        )
        return True

    def current_plan_cb(self, req):
        del req
        with self._grasp6d_plan_guard():
            current = deepcopy(
                getattr(self, 'latest_grasp6d_plan', None)
            )
            tombstoned = bool(
                getattr(self, '_grasp6d_watermark_tombstoned', False)
            )
        if current is None:
            return TriggerZeroResponse(
                False,
                'PLAN_MISSING: no current rich plan',
            )
        plan_id = str(getattr(current, 'plan_id', '') or '')
        source_stamp_ns = _stamp_nanoseconds(
            getattr(getattr(current, 'header', None), 'stamp', None)
        )
        if tombstoned:
            return TriggerZeroResponse(
                False,
                'PLAN_REPLAYED: plan_id=%s source_stamp_ns=%d is tombstoned'
                % (plan_id, source_stamp_ns),
            )
        validation = validate_execution_plan(
            current,
            _stamp_seconds(rospy.Time.now()),
            self._configured_plan_validity({}),
        )
        return TriggerZeroResponse(
            bool(validation.ok),
            (
                'plan_id=%s source_stamp_ns=%d validation=%s%s'
                % (
                    plan_id,
                    source_stamp_ns,
                    validation.code or 'VALID',
                    (
                        ': %s' % validation.reason
                        if validation.reason
                        else ''
                    ),
                )
            ),
        )

    def _execution_result_message(self, result, message, slot_released=False):
        """Keep service and first inactive status aligned for specialized tasks."""
        return 'execution slot released: %s' % message if slot_released else message

    def start_cb(self, req):
        if not bool(getattr(req, 'execute', False)):
            return StartGraspResponse(False, 'execute=false')
        gcfg = rospy.get_param('/grasp', {})
        if bool(gcfg.get('calibration_interlock_active', False)):
            reason = str(
                gcfg.get(
                    'calibration_interlock_reason',
                    'hand-eye/TCP calibration is not verified',
                )
                or 'hand-eye/TCP calibration is not verified'
            ).strip()
            message = 'CALIBRATION_INTERLOCK: %s' % reason
            rospy.logerr_throttle(1.0, 'Rejected grasp start: %s', message)
            return StartGraspResponse(False, message)
        actuation_ok, actuation_reason = self._automatic_actuation_gate(gcfg)
        bootstrap_actuation = not actuation_ok and self._actuation_bootstrap_allowed(gcfg)
        if not actuation_ok and not bootstrap_actuation:
            rospy.logerr_throttle(
                1.0,
                'Rejected grasp start: %s',
                actuation_reason,
            )
            return StartGraspResponse(False, actuation_reason)
        bound_plan = None
        result = False
        response_message = 'failed'
        with self._start_guard():
            if getattr(self, '_start_inflight', False) or self.active:
                return StartGraspResponse(False, 'already active')
            with self._grasp6d_plan_guard():
                stationary, reason = self._automatic_start_stationarity_gate(gcfg)
                if not stationary:
                    rospy.logerr_throttle(1.0, 'Rejected grasp start: %s', reason)
                    return StartGraspResponse(False, reason)
                if bool(gcfg.get('use_grasp6d_plan', False)):
                    validation, bound_plan = self._copy_requested_grasp6d_plan(
                        getattr(req, 'plan_id', ''),
                        gcfg,
                    )
                    if not validation.ok:
                        return StartGraspResponse(
                            False,
                            '%s: %s' % (validation.code, validation.reason),
                        )
                    if bootstrap_actuation and _plan_phase(bound_plan) != _FAR_FIELD_OBSERVATION_PLAN:
                        return StartGraspResponse(False, 'ACTUATION_PREFIX_REQUIRES_FAR_FIELD_OBSERVATION')
                    bound_plan = self._freeze_execution_plan(bound_plan)
                self._clear_view_reacquisition_attempts = 0
                self._clear_view_reacquisition_minimum_stamp_ns = 0
                try:
                    self._start_direct_contact_budget(bound_plan, gcfg)
                except (AttributeError, KeyError, TypeError, ValueError) as exc:
                    self._clear_bound_execution_plan()
                    return StartGraspResponse(False, str(exc))
                self._start_inflight = True
                self.active = True
                self._last_state_message = ''
        self._set_near_field_active(False)
        try:
            if bootstrap_actuation and not self._bootstrap_bound_actuation(bound_plan, gcfg):
                response_message = 'actuation bootstrap failed'
                return StartGraspResponse(False, response_message)
            result = self.execute(grasp6d_plan=bound_plan)
            response_message = 'success' if result else 'failed'
            if (not result and getattr(self, 'stage', None) in
                    (GraspStages.HOLDING, GraspStages.FAILED)):
                response_message = getattr(self, '_last_state_message', '') or 'failed'
            response_message = self._execution_result_message(result, response_message)
            return StartGraspResponse(result, response_message)
        except Exception as exc:
            response_message = str(exc)
            self.set_state(GraspStages.FAILED, str(exc), False)
            return StartGraspResponse(False, str(exc))
        finally:
            with self._start_guard():
                with self._grasp6d_plan_guard():
                    self.active = False
                    self._start_inflight = False
                    self._clear_bound_execution_plan()
                    self._direct_contact_started_budget = None
            self._set_near_field_active(False)
            self.set_state(
                getattr(self, 'stage', GraspStages.IDLE),
                self._execution_result_message(result, response_message, slot_released=True),
                bool(result),
            )

    def stop_cb(self, req):
        with self._start_guard():
            with self._grasp6d_plan_guard():
                # Global lock order is start -> plan. A synchronous physical
                # action holding plan first commits before stop returns; a
                # stop that obtains plan first cancels every later action.
                # Only start_cb's finally block releases the execution slot.
                if getattr(self, '_bound_execution_plan', None) is not None:
                    self._execution_authority_revoked = True
                    self._last_execution_plan_event = (
                        'EXECUTION_AUTHORITY_REVOKED'
                    )
                self.active = False
        self._set_near_field_active(False)
        self.set_state(GraspStages.EMERGENCY_STOP if req.emergency else GraspStages.IDLE, 'stop requested')
        return StopGraspResponse(True, 'stop requested')

    def _route_bound_pose_service(self, target, execute, contact_service, observation_service):
        with self._grasp6d_plan_guard():
            frozen = getattr(self, '_bound_execution_plan', None)
            observation = _plan_phase(frozen) == _FAR_FIELD_OBSERVATION_PLAN
            if observation:
                try:
                    header = deepcopy(frozen.header)
                    frame = str(header.frame_id or '')
                    if not frame or str(target.header.frame_id or '') != frame:
                        return SetTargetPoseResponse(
                            False,
                            'OBSERVATION_SOURCE_FRAME_MISMATCH: target and '
                            'frozen observation geometry must use the same base frame',
                        )
                    if _stamp_nanoseconds(header.stamp) <= 0:
                        raise ValueError('frozen observation source stamp is missing')
                    # Derived observation poses originate from measured TF,
                    # whose acquisition stamp is not the frozen scene stamp.
                    # Bind only the service-request envelope to that scene;
                    # preserve the exact 6D goal, input TF and image evidence.
                    target = deepcopy(target)
                    target.header = header
                except (AttributeError, TypeError, ValueError, OverflowError) as exc:
                    return SetTargetPoseResponse(
                        False, 'OBSERVATION_SOURCE_BINDING_INVALID: %s' % exc,
                    )
        return (observation_service if observation else contact_service)(target, execute)

    def execute(self, grasp6d_plan=None):
        gcfg = rospy.get_param('/grasp', {})
        use_grasp6d_plan = bool(gcfg.get('use_grasp6d_plan', False))
        strict_execute_pose = None
        if use_grasp6d_plan:
            rospy.wait_for_service('/supervisor/check_pose_strict', timeout=10)
            rospy.wait_for_service(
                '/supervisor/plan_and_execute_pose_strict',
                timeout=10,
            )
            contact_check = rospy.ServiceProxy(
                '/supervisor/check_pose_strict', SetTargetPose
            )
            contact_execute = rospy.ServiceProxy(
                '/supervisor/plan_and_execute_pose_strict',
                SetTargetPose,
            )
            rospy.wait_for_service('/supervisor/check_observation_pose_strict', timeout=10)
            rospy.wait_for_service('/supervisor/plan_and_execute_observation_pose_strict', timeout=10)
            observation_check = rospy.ServiceProxy('/supervisor/check_observation_pose_strict', SetTargetPose)
            observation_execute = rospy.ServiceProxy('/supervisor/plan_and_execute_observation_pose_strict', SetTargetPose)
            move_pose = lambda target, execute: self._route_bound_pose_service(
                target, execute, contact_check, observation_check)
            strict_execute_pose = lambda target, execute: self._route_bound_pose_service(
                target, execute, contact_execute, observation_execute)
        else:
            rospy.wait_for_service('/supervisor/move_to_pose', timeout=10)
            move_pose = rospy.ServiceProxy('/supervisor/move_to_pose', SetTargetPose)
        rospy.wait_for_service('/supervisor/move_to_pose_linear', timeout=10)
        rospy.wait_for_service('/supervisor/set_gripper', timeout=10)
        move_pose_linear = rospy.ServiceProxy('/supervisor/move_to_pose_linear', SetTargetPose)
        set_gripper = rospy.ServiceProxy('/supervisor/set_gripper', SetFloat)
        gripper_cfg = rospy.get_param('/gripper', {})
        close = None
        if bool(gripper_cfg.get('use_compliant_close', True)):
            rospy.wait_for_service('/supervisor/compliant_close', timeout=10)
            close = rospy.ServiceProxy('/supervisor/compliant_close', StartGrasp)
        pregrasp_distance = float(gcfg.get('pregrasp_distance', gcfg.get('pregrasp_distance_m', 0.08)))
        final_offset = max(0.0, float(gcfg.get('final_approach_offset_m', 0.015)))
        pregrasp_mode = str(gcfg.get('pregrasp_offset_mode', 'base_z'))
        lift_height = float(gcfg.get('lift_height_m', 0.05))
        pregrasp_reached_tolerance = float(gcfg.get('pregrasp_reached_tolerance_m', 0.04))
        open_position = float(gripper_cfg.get('open_position_m', 0.0))

        if use_grasp6d_plan:
            return self._execute_grasp6d_plan(
                gcfg,
                gripper_cfg,
                open_position,
                move_pose,
                move_pose_linear,
                set_gripper,
                close,
                grasp6d_plan,
                strict_execute_pose=strict_execute_pose,
            )

        self.set_state(GraspStages.SEARCH_OBJECT, 'waiting for object')
        t0 = rospy.Time.now()
        while self.latest_obj is None and (rospy.Time.now()-t0).to_sec() < 5.0 and self.active:
            rospy.sleep(0.05)
        if self.latest_obj is None:
            self.set_state(GraspStages.FAILED, 'no object')
            return False
        locked_obj = deepcopy(self.latest_obj)
        self._log_object_pose('locked target', locked_obj)

        self.set_state(GraspStages.PLAN_PREGRASP, 'compute pregrasp')
        camera_pose = self._lookup_camera_pose_base()
        pre = make_pregrasp_pose(
            locked_obj.pose_base,
            pregrasp_distance,
            camera_pose=camera_pose,
            mode=pregrasp_mode,
        )
        if self._pose_close_enough(self._current_tool_pose_base(), pre, pregrasp_reached_tolerance):
            self.set_state(GraspStages.MOVE_PREGRASP, 'already at pregrasp')
        else:
            self.set_state(GraspStages.MOVE_PREGRASP, 'planning')
            resp = move_pose(pre, False)
            if not resp.success:
                self.set_state(GraspStages.FAILED, 'pregrasp planning failed: ' + resp.message)
                return False
            self.set_state(GraspStages.MOVE_PREGRASP, 'moving')
            resp = move_pose(pre, True)
            if not resp.success:
                self.set_state(GraspStages.FAILED, resp.message)
                return False
            if self._wait_for_motion_settle('pregrasp') is False:
                self.set_state(GraspStages.FAILED, 'pregrasp feedback did not settle')
                return False

        if not self._command_gripper_position(
            set_gripper,
            open_position,
            'open gripper',
            self._cfg_float(gripper_cfg, 'open_wait_sec', 0.5),
        ):
            return False
        if self._wait_for_motion_settle('before approach') is False:
            self.set_state(GraspStages.FAILED, 'before approach feedback did not settle')
            return False

        if not self.active:
            self.set_state(GraspStages.IDLE, 'stopped before target approach')
            return False

        camera_pose = self._lookup_camera_pose_base() or camera_pose
        target_obj = self._target_for_approach(locked_obj, gcfg)
        self._log_object_pose('approach target', target_obj)
        approach = make_pregrasp_pose(
            target_obj.pose_base,
            final_offset,
            camera_pose=camera_pose,
            mode=pregrasp_mode,
        )
        self.set_state(GraspStages.APPROACH_TARGET, 'planning target approach')
        resp = move_pose_linear(approach, False)
        if not resp.success:
            self.set_state(GraspStages.FAILED, 'approach target planning failed: ' + resp.message)
            return False

        self.set_state(GraspStages.APPROACH_TARGET, 'moving to target')
        resp = move_pose_linear(approach, True)
        if not resp.success:
            self.set_state(GraspStages.FAILED, 'approach target failed: ' + resp.message)
            return False
        if self._wait_for_motion_settle('approach') is False:
            self.set_state(GraspStages.FAILED, 'approach feedback did not settle')
            return False

        close_label = 'force-guided close' if bool(gripper_cfg.get('use_compliant_close', True)) else 'fixed gripper close'
        self.set_state(GraspStages.COMPLIANT_CLOSE, close_label)
        ok, message = self._close_gripper(gripper_cfg, set_gripper, close)
        if not ok:
            self.set_state(GraspStages.FAILED, message)
            return False

        self.set_state(GraspStages.LIFT_OBJECT, 'lifting')
        lift = make_lift_pose(approach, lift_height)
        if not self._plan_and_execute_pose(
            GraspStages.LIFT_OBJECT,
            'linear lift',
            lift,
            move_pose_linear,
            'lift',
        ):
            return False
        self.set_state(GraspStages.SUCCESS, 'grasp done', True)
        return True

    def _execute_grasp6d_plan(
        self,
        gcfg,
        gripper_cfg,
        open_position,
        move_pose,
        move_pose_linear,
        set_gripper,
        close,
        plan,
        strict_execute_pose=None,
    ):
        if is_silhouette_observation_plan(plan):
            self.set_state(GraspStages.FAILED,
                'DIAGNOSTIC_OBSERVATION_EXECUTOR_REQUIRED: observation cannot enter grasp execution')
            return False
        if is_independent_observation_plan(plan):
            selection = getattr(self, '_mode_bound_selection', None) or {}
            session = getattr(self, '_observe_return_session', None) or {}
            if (selection.get('mode') != 'unknown'
                    or selection.get('strategy') != 'observe_return'
                    or session.get('phase') != 'observing'
                    or session.get('view_plan_id', session.get('origin_plan_id')) != plan.plan_id):
                self.set_state(GraspStages.FAILED,
                    'MEASURED_OBSERVATION_SESSION_REQUIRED: one-view authority requires '
                    'a bound ordinary observe-return session')
                return False
        validation = validate_execution_plan(
            plan,
            _stamp_seconds(rospy.Time.now()),
            self._configured_plan_validity(gcfg),
            enforce_freshness=False,
        )
        if not validation.ok:
            if plan is not None:
                self._clear_grasp6d_authority(
                    expected_plan_id=str(getattr(plan, 'plan_id', '') or '')
                )
            self.set_state(
                GraspStages.FAILED,
                '%s: %s' % (validation.code, validation.reason),
            )
            return False
        if not self._execution_checkpoint(plan, gcfg, 'execution entry'):
            return False
        if self._position_only_execute_globally_enabled():
            self.set_state(
                GraspStages.FAILED,
                'POSITION_ONLY_FALLBACK_FORBIDDEN: rich 6D execution requires '
                '/robot/position_only_execute_enabled=false',
            )
            return False
        if not callable(strict_execute_pose):
            self.set_state(
                GraspStages.FAILED,
                'STRICT_CACHED_EXECUTOR_UNAVAILABLE: rich 6D execution requires '
                '/supervisor/execute_pose_strict before simulation or physical action',
            )
            return False

        # Snapshot this policy for the entire attempt, including a near-field
        # rebind. Changing a ROS parameter mid-motion cannot add a lift.
        lift_after_close = True
        if getattr(plan, 'model_choice', '') == 'unknown_tabletop':
            lift_after_close = gcfg.get('unknown_lift_after_close_enabled', True)
            if not isinstance(lift_after_close, bool):
                self.set_state(GraspStages.FAILED,
                    'GRASP_LIFT_CONFIG_INVALID: unknown_lift_after_close_enabled must be boolean')
                return False
        independent_observation = is_independent_observation_plan(plan)
        if independent_observation:
            pregrasp = observation_plan_pose(plan)
            approach = grasp = lift = None
        else:
            pregrasp, approach, grasp, lift = split_rich_plan_poses(plan)
        direct_near_field = self._direct_near_field_enabled(gcfg)
        if not self._execution_checkpoint(
            plan,
            gcfg,
            (
                'direct near-field gate'
                if direct_near_field
                else 'MuJoCo gate'
            ),
        ):
            return False
        plan_phase = _plan_phase(plan)
        near_field_enabled = self._cfg_bool(
            gcfg,
            'near_field_replan_enabled',
            False,
        )
        near_field_required = self._cfg_bool(
            gcfg,
            'near_field_replan_required',
            True,
        )
        if (
            plan_phase == _FAR_FIELD_OBSERVATION_PLAN
            and not (near_field_enabled and near_field_required)
        ):
            self.set_state(
                GraspStages.FAILED,
                (
                    'NEAR_FIELD_REPLAN_CONFIG_INVALID: far-field observation '
                    'authority cannot execute contact stages'
                ),
            )
            return False
        defer_contact_gate = (
            plan_phase == _FAR_FIELD_OBSERVATION_PLAN
        )
        far_field_reference_plan = plan if defer_contact_gate else None
        reused_observation_pose = None
        if defer_contact_gate:
            self.set_state(
                GraspStages.PLAN_PREGRASP,
                'far-field observation plan; contact simulation deferred '
                'until near-field replan',
            )
        elif (
            not direct_near_field
            and not self._simulate_grasp6d_plan_if_required(
                gcfg,
                gripper_cfg,
                plan,
            )
        ):
            return False
        if not self._execution_checkpoint(plan, gcfg, 'gripper open'):
            return False
        if (plan_phase == _CONTACT_EXECUTION_PLAN
                and getattr(plan, 'model_choice', '') == 'unknown_tabletop'
                and not direct_near_field):
            # Direct mode enters with an already checked contact plan. Unlike
            # the two-stage rebind path it used to leave this flag false until
            # approach, so expected loss of view during pregrasp revoked it.
            # Only enable after the fresh execution simulation/checkpoint;
            # confirmed target changes and non-visual failures still revoke.
            with self._grasp6d_plan_guard():
                if not self._validate_bound_plan_locked(plan, gcfg).ok:
                    return False
                self._bound_target_occlusion_allowed = True
            rospy.loginfo('Frozen unknown contact plan permits expected loss of '
                          'view from pregrasp through closure and optional lift')

        self.set_state(GraspStages.PLAN_PREGRASP, 'using 6D grasp plan')
        if defer_contact_gate:
            reuse_tolerance = max(
                0.0,
                self._cfg_float(
                    gcfg,
                    'observation_reuse_position_tolerance_m',
                    0.0,
                ),
            )
            current_tool_pose = self._current_tool_pose_base()
            observation_distance = self._pose_distance(
                current_tool_pose,
                pregrasp,
            )
            if (
                reuse_tolerance > 0.0
                and observation_distance <= reuse_tolerance
                and self._current_observation_view_reusable(plan, gcfg)
            ):
                reused_observation_pose = current_tool_pose
                pregrasp = current_tool_pose
                self.set_state(
                    GraspStages.MOVE_PREGRASP,
                    'already inside 6D observation region; preserving '
                    'reached camera view',
                )
                rospy.loginfo(
                    'Reusing reached observation pose: position delta '
                    '%.4fm <= %.4fm; candidate wrist orientation will not '
                    'replace the current stable camera view',
                    observation_distance,
                    reuse_tolerance,
                )
            else:
                self.set_state(
                    GraspStages.MOVE_PREGRASP,
                    'preflight planning 6D observation pregrasp',
                )
                preflight = move_pose(pregrasp, False)
                if not preflight.success:
                    self.set_state(
                        GraspStages.FAILED,
                        '6D observation pregrasp preflight failed: %s'
                        % preflight.message,
                    )
                    return False
                if not self._execution_checkpoint(
                    plan,
                    gcfg,
                    'gripper open after observation preflight',
                ):
                    return False
        if not self._command_gripper_position(
            set_gripper,
            open_position,
            'open gripper before 6D motion',
            self._cfg_float(gripper_cfg, 'open_wait_sec', 0.5),
            execution_plan=plan,
            gcfg=gcfg,
            skip_if_reached=True,
            reached_tolerance=self._cfg_float(
                gripper_cfg,
                'open_skip_tolerance_m',
                0.001,
            ),
        ):
            return False
        if not self._execution_checkpoint(plan, gcfg, 'pregrasp'):
            return False
        if reused_observation_pose is None:
            if not self._plan_and_execute_pose(
                GraspStages.MOVE_PREGRASP,
                '6D pregrasp',
                pregrasp,
                move_pose,
                '6D pregrasp',
                execution_plan_id=plan.plan_id,
                execution_plan=plan,
                gcfg=gcfg,
                execute_pose=strict_execute_pose,
                allow_post_failure_observation_validation=defer_contact_gate,
            ):
                return False
            if (
                defer_contact_gate
                and not self._converge_far_field_observation_endpoint(
                    pregrasp,
                    plan,
                    gcfg,
                    move_pose,
                    strict_execute_pose,
                )
            ):
                return False
        else:
            if self._wait_for_motion_settle('reused 6D observation') is False:
                self.set_state(
                    GraspStages.FAILED,
                    'MEASURED_OBSERVATION_NOT_SETTLED: reused observation '
                    'feedback did not settle; refusing endpoint acceptance',
                )
                return False
            if (
                self._cfg_bool(
                    gcfg,
                    'measured_endpoint_check_enabled',
                    False,
                )
                and not self._record_reused_observation_following(plan)
            ):
                return False

        if defer_contact_gate:
            if not self._validate_measured_observation_envelope(
                plan, gcfg, 'reached 6D observation',
            ):
                return False
            minimum_observation_stamp_ns = _stamp_nanoseconds(
                rospy.Time.now()
            )
            observation_range = (
                self._wait_for_fresh_observation_camera_target_range(
                    plan,
                    gcfg,
                    minimum_observation_stamp_ns,
                )
            )
            if not observation_range.ok:
                correction = self._maybe_execute_observation_camera_retreat(
                    plan,
                    gcfg,
                    observation_range,
                    move_pose,
                    strict_execute_pose,
                )
                if correction is None:
                    return False
                if correction:
                    minimum_observation_stamp_ns = _stamp_nanoseconds(
                        rospy.Time.now()
                    )
                    observation_range = (
                        self._wait_for_fresh_observation_camera_target_range(
                            plan,
                            gcfg,
                            minimum_observation_stamp_ns,
                        )
                    )
            if not observation_range.ok:
                self.set_state(
                    GraspStages.FAILED,
                    '%s: %s'
                    % (observation_range.code, observation_range.reason),
                )
                return False
            phase_budget_sec = self._cfg_float(
                gcfg,
                'near_field_replan_timeout_sec',
                60.0,
            )
            if (
                not math.isfinite(phase_budget_sec)
                or phase_budget_sec <= 0.0
            ):
                self.set_state(
                    GraspStages.FAILED,
                    'NEAR_FIELD_PHASE_BUDGET_INVALID: near-field budget '
                    'must be finite and positive',
                )
                return False
            station_phase_hook = getattr(self, '_ensure_qualified_station_phase', None)
            station_phase = (station_phase_hook(far_field_reference_plan, gcfg)
                             if callable(station_phase_hook) else None)
            if station_phase is None:
                self._set_near_field_active(
                    True,
                    budget_sec=phase_budget_sec,
                    reference_plan=far_field_reference_plan,
                )

        rebound = self._maybe_rebind_near_field_grasp6d_plan(
            gcfg,
            gripper_cfg,
            plan,
            move_pose=move_pose,
            strict_execute_pose=strict_execute_pose,
        )
        if rebound is None:
            return False
        if (
            defer_contact_gate
            and (_plan_phase(rebound) != _CONTACT_EXECUTION_PLAN
                 or is_independent_observation_plan(rebound)
                 or len(getattr(rebound, 'poses', ()) or ()) != 4
                 or (independent_observation and strict_plan_id_equal(
                     getattr(rebound, 'plan_id', ''), getattr(plan, 'plan_id', ''))))
        ):
            self.set_state(
                GraspStages.FAILED,
                'NEAR_FIELD_PLAN_PHASE_INVALID: observation authority cannot '
                'continue without a strictly checked contact execution plan',
            )
            return False
        if defer_contact_gate:
            anchor_validation = validate_near_field_planar_center_anchor(
                far_field_reference_plan,
                rebound,
                gcfg,
                reference_center_base=getattr(
                    self,
                    '_near_field_reference_center_base',
                    None,
                ),
            )
            if not anchor_validation.ok:
                self.set_state(
                    GraspStages.FAILED,
                    '%s: %s'
                    % (
                        anchor_validation.code,
                        anchor_validation.reason,
                    ),
                )
                return False
            _log_support_offset_warning(anchor_validation)
            if anchor_validation.code in (
                    'NEAR_FIELD_CENTER_ANCHOR_OK', 'NEAR_FIELD_REGISTERED_SURFACE_OK'):
                rospy.loginfo(
                    'Near-field geometry continuity verified: %s',
                    anchor_validation.reason,
                )
        centering_validation = validate_calibration_centering_margin(
            rebound,
            gcfg,
            gripper_cfg,
        )
        if not centering_validation.ok:
            self.set_state(
                GraspStages.FAILED,
                '%s: %s'
                % (
                    centering_validation.code,
                    centering_validation.reason,
                ),
            )
            return False
        if centering_validation.code == (
            'CALIBRATION_CENTERING_MARGIN_OVERRIDE'
        ):
            rospy.logwarn(
                'Contact centering margin explicitly overridden: %s',
                centering_validation.reason,
            )
        if not strict_plan_id_equal(
            getattr(rebound, 'plan_id', ''),
            getattr(plan, 'plan_id', ''),
        ):
            prior_pregrasp = pregrasp
            plan = rebound
            pregrasp, approach, grasp, lift = split_rich_plan_poses(plan)
            if not self._execution_checkpoint(
                plan,
                gcfg,
                'near-field pregrasp',
            ):
                return False
            if _poses_same_enough(prior_pregrasp, pregrasp):
                self.set_state(
                    GraspStages.PLAN_PREGRASP,
                    'near-field plan reuses reached pregrasp',
                )
                if not self._validate_reused_contact_pregrasp(plan, pregrasp, gcfg):
                    return False
            else:
                if not self._plan_and_execute_pose(
                    GraspStages.MOVE_PREGRASP,
                    '6D near-field pregrasp',
                    pregrasp,
                    move_pose,
                    '6D near-field pregrasp',
                    execution_plan_id=plan.plan_id,
                    execution_plan=plan,
                    gcfg=gcfg,
                    execute_pose=strict_execute_pose,
                ):
                    return False

        # Keep the historical three-argument refinement call compatible with
        # existing integrations while making the strict services available to
        # the optional clear-view detour.
        self._final_refine_move_pose = move_pose
        self._final_refine_strict_execute_pose = strict_execute_pose
        refined = self._maybe_final_refine_grasp6d_plan(
            gcfg,
            gripper_cfg,
            plan,
        )
        if refined is None:
            return False
        final_refinement_applied = not strict_plan_id_equal(
            getattr(refined, 'plan_id', ''),
            getattr(plan, 'plan_id', ''),
        )
        if final_refinement_applied:
            reached_pregrasp = pregrasp
            plan = refined
            pregrasp, approach, grasp, lift = split_rich_plan_poses(plan)
            if not self._execution_checkpoint(
                plan,
                gcfg,
                'final visual correction pregrasp',
            ):
                return False
            if _poses_same_enough(reached_pregrasp, pregrasp):
                self.set_state(
                    GraspStages.PLAN_PREGRASP,
                    'final visual correction keeps reached pregrasp',
                )
                if not self._validate_reused_contact_pregrasp(plan, pregrasp, gcfg):
                    return False
            elif not self._plan_and_execute_pose(
                GraspStages.MOVE_PREGRASP,
                'bounded final visual correction',
                pregrasp,
                move_pose,
                'bounded final visual correction',
                execution_plan_id=plan.plan_id,
                execution_plan=plan,
                gcfg=gcfg,
                execute_pose=strict_execute_pose,
            ):
                return False

        if final_refinement_applied:
            post_move_confirmation = self._post_move_confirmation_or_fail(
                plan,
                gcfg,
            )
            if not post_move_confirmation.ok:
                return False

        if not self._validate_measured_aperture(plan, gcfg, 0, 'reached contact pregrasp'):
            return False
        if not self._execution_checkpoint(plan, gcfg, 'approach'):
            return False
        with self._grasp6d_plan_guard():
            self._bound_target_occlusion_allowed = True
        if not self._plan_and_execute_pose(
            GraspStages.APPROACH_TARGET,
            'linear 6D approach',
            approach,
            move_pose_linear,
            '6D approach',
            execution_plan_id=plan.plan_id,
            execution_plan=plan,
            gcfg=gcfg,
            execute_pose=move_pose_linear,
        ):
            return False

        if not self._validate_measured_aperture(plan, gcfg, 1, 'reached contact approach'):
            return False
        if not self._execution_checkpoint(plan, gcfg, 'grasp pose'):
            return False
        if not self._plan_and_execute_pose(
            GraspStages.APPROACH_TARGET,
            'linear 6D grasp pose',
            grasp,
            move_pose_linear,
            '6D grasp pose',
            execution_plan_id=plan.plan_id,
            execution_plan=plan,
            gcfg=gcfg,
            execute_pose=move_pose_linear,
        ):
            return False

        if not self._execution_checkpoint(plan, gcfg, 'gripper close'):
            return False
        if not self._validate_measured_contact_before_close(plan, gcfg):
            return False
        if not self._validate_measured_aperture(plan, gcfg, 2, 'reached final contact'):
            return False
        close_label = 'force-guided close' if bool(gripper_cfg.get('use_compliant_close', True)) else 'fixed gripper close'
        self.set_state(GraspStages.COMPLIANT_CLOSE, close_label)
        ok, message = self._close_gripper(
            gripper_cfg,
            set_gripper,
            close,
            execution_plan=plan,
            gcfg=gcfg,
        )
        if not ok:
            self.set_state(GraspStages.FAILED, message)
            return False

        if not lift_after_close:
            return self._finish_grasp_without_lift(plan, gcfg)

        if not self._execution_checkpoint(plan, gcfg, 'lift'):
            return False
        if not self._plan_and_execute_pose(
            GraspStages.LIFT_OBJECT,
            'linear 6D lift',
            lift,
            move_pose_linear,
            '6D lift',
            execution_plan_id=plan.plan_id,
            execution_plan=plan,
            gcfg=gcfg,
            execute_pose=move_pose_linear,
        ):
            return False
        post_lift_minimum_stamp_ns = _stamp_nanoseconds(rospy.Time.now())
        post_lift_visual = self._post_lift_visual_verification_result(
            plan,
            gcfg,
            post_lift_minimum_stamp_ns,
        )
        if not post_lift_visual.ok:
            self._clear_grasp6d_authority(
                expected_plan_id=str(getattr(plan, 'plan_id', '') or '')
            )
            self.set_state(
                GraspStages.FAILED,
                '%s: %s'
                % (post_lift_visual.code, post_lift_visual.reason),
            )
            return False
        if not self._execution_checkpoint(plan, gcfg, 'success acknowledgement'):
            return False
        self.set_state(GraspStages.SUCCESS, '6D grasp done', True)
        return True

    @staticmethod
    def _contact_stage_next_path_contract(gcfg, pose_index):
        """Share the same route selection with pose0 compensation admission."""
        return contact_stage_next_path_contract(gcfg, pose_index)

    def _validate_measured_aperture(self, plan, gcfg, pose_index, label):
        """Boundedly re-evaluate new SDK values; reports are never motion tokens."""
        if (getattr(plan, 'model_choice', '') != 'unknown_tabletop'
                or _plan_phase(plan) != _CONTACT_EXECUTION_PLAN):
            return True
        from alicia_flexible_grasp.vision.regular_box_inference import box_model_validation_scope
        with box_model_validation_scope():
            return self._validate_contact_aperture_sample(plan, gcfg, pose_index, label)

    def _validate_contact_aperture_sample(self, plan, gcfg, pose_index, label):
        report = dict(ok=False, code='MEASURED_APERTURE_EVIDENCE_INVALID',
            reason='', plan_id=str(plan.plan_id), stage_label=str(label),
            stage_reference_pose_index=pose_index, physical_grip_verified=False,
            continuous_tracking_tube_checked=False)
        try:
            with self._following_evidence_lock:
                epoch = self._following_epoch_ns
                joints = deepcopy(self.latest_accepted_joint_state)
            maximum_age = float(rospy.get_param(
                '/robot/strict_execution_controller_sync_max_feedback_age_sec', .5))
            def sample_values(message):
                if message is None or message.header.frame_id != 'sdk_measured':
                    raise ValueError('MEASURED_APERTURE_ACCEPTED_FEEDBACK_MISSING')
                names, values = list(message.name), list(message.position)
                if len(names) != len(values) or len(set(names)) != len(names):
                    raise ValueError('MEASURED_APERTURE_JOINT_NAMES_INVALID')
                measured = dict(zip(names, values))
                numbers = tuple(float(measured[name]) for name in (*ARM_NAMES, 'right_finger'))
                if not all(math.isfinite(v) for v in numbers):
                    raise ValueError('MEASURED_APERTURE_FEEDBACK_INVALID')
                return numbers
            def require_fresh():
                now = _stamp_nanoseconds(rospy.Time.now())
                if (type(epoch) is not int or epoch <= 0
                        or stamp < max(epoch, _stamp_nanoseconds(plan.header.stamp))
                        or not math.isfinite(maximum_age) or not 0. < maximum_age <= .5
                        or not 0. <= (now-stamp)*1e-9 <= maximum_age):
                    raise ValueError('MEASURED_APERTURE_FEEDBACK_STALE_OR_EPOCH_INVALID')
            description = rospy.get_param('/robot_description', '')
            config = deepcopy(rospy.get_param('/grasp_6d/remote/gripper_geometry', {}))
            fk = SerialUrdfFk(description, ARM_NAMES)
            def require_context():
                with self._grasp6d_plan_guard():
                    validation = self._validate_bound_plan_locked(plan, gcfg or {})
                    if not validation.ok:
                        raise ValueError('MEASURED_APERTURE_AUTHORITY_CHANGED: '+validation.code)
                if (rospy.get_param('/robot_description', '') != description
                        or rospy.get_param('/grasp_6d/remote/gripper_geometry', {}) != config):
                    raise ValueError('MEASURED_APERTURE_MODEL_CHANGED')
                with self._following_evidence_lock:
                    if self._following_epoch_ns != epoch:
                        raise ValueError('MEASURED_APERTURE_EPOCH_CHANGED')
                    latest = deepcopy(self.latest_accepted_joint_state)
                if sample_values(latest) != numbers:
                    if _stamp_nanoseconds(latest.header.stamp) <= stamp:
                        raise ValueError('MEASURED_APERTURE_CHANGED_VALUES_SOURCE_REGRESSED')
                    return latest
                # Equal values do not renew the sample's original timestamp.
                require_fresh()
                return None
            first_stamp = _stamp_nanoseconds(getattr(getattr(joints, 'header', None), 'stamp', None))
            # No waiting or task/lease renewal: at most two genuine value
            # changes may trigger a fresh FK/geometry computation here.
            for refresh in range(3):
                numbers = sample_values(joints)
                stamp = _stamp_nanoseconds(joints.header.stamp)
                require_fresh()
                arm, opening = numbers[:6], numbers[6]
                next_path_contract = self._contact_stage_next_path_contract(gcfg, pose_index)
                factory = (plan_current_stage_cad_evaluator if next_path_contract
                           else plan_aperture_evaluator)
                evaluate = factory(plan, config, opening, pose_index,
                    require_measured_bilateral_contact=(gcfg or {}).get(
                        'unknown_require_measured_bilateral_contact', False))
                actual = fk(arm)
                sample_binding = dict(accepted_stamp_ns=stamp, epoch_ns=epoch,
                    model_sha256=fk.model_sha256, measured_opening_width_m=opening)
                report.update(evaluate(actual), accepted_stamp_ns=stamp, epoch_ns=epoch,
                    initial_accepted_stamp_ns=first_stamp, measurement_refresh_count=refresh,
                    model_sha256=fk.model_sha256, measured_opening_width_m=opening,
                    stage_label=str(label))
                if next_path_contract:
                    report['required_next_path_contract'] = next_path_contract
                if pose_index == 2:
                    # A newer SDK packet may fix jaw clearance while losing
                    # final patch overlap or height. Every close evaluation
                    # therefore repeats the original final gates at the SAME
                    # FK/opening, including after bounded packet recomputation.
                    contact = plan_contact_evaluator(plan, config, opening,
                        require_measured_bilateral_contact=(gcfg or {}).get(
                            'unknown_require_measured_bilateral_contact', False))(actual)
                    height, height_report = validate_contact_height_registration_margin(
                        plan, gcfg or {}, config, opening, actual_T_base_tool0=actual)
                    report['final_contact_overlap'] = dict(contact, **sample_binding)
                    report['height_registration_margin'] = dict(height_report or {},
                        **sample_binding, ok=height.ok, code=height.code, reason=height.reason)
                    if report.get('ok') is True and not contact.get('ok'):
                        report.update(ok=False, code=contact['code'], reason=contact['reason'])
                    if report.get('ok') is True and not height.ok:
                        report.update(ok=False, code=height.code, reason=height.reason)
                newer = require_context()
                if newer is not None:
                    joints = newer
                    continue
                rospy.loginfo('Measured contact aperture: %s', json.dumps(report, sort_keys=True))
                # Logging/validation wait does not make the source fresh or
                # allow changed joint/opening values to reuse this old FK.
                newer = require_context()
                if newer is not None:
                    joints = newer
                    continue
                break
            else:
                raise ValueError('MEASURED_APERTURE_FEEDBACK_CHANGED_DURING_VALIDATION')
        except Exception as exc:
            report.update(ok=False, code='MEASURED_APERTURE_EVIDENCE_INVALID', reason=str(exc))
        self._last_measured_aperture_sample = deepcopy(report)
        if report.get('ok') is not True:
            self.set_state(GraspStages.FAILED, '%s: %s' % (
                report.get('code', 'MEASURED_APERTURE_EVIDENCE_INVALID'), report.get('reason', '')))
            return False
        return True

    def _guard_measured_aperture_action(self, plan, gcfg, pose_index, label, action):
        """Run only inside the original atomic plan-bound action callback."""
        def guarded():
            if not self._validate_measured_aperture(plan, gcfg, pose_index, label):
                raise _MeasuredApertureRejected(deepcopy(self._last_measured_aperture_sample))
            return action()
        return guarded

    def _validate_measured_contact_before_close(self, plan, gcfg):
        """Recheck finite finger contact after real motion, before any close.

        Camera loss does not invalidate the admitted geometry. Conversely, a
        10 mm tool0 tolerance cannot manufacture overlap with a small object.
        This check uses fresh accepted encoders and the frozen contact band.
        """
        if getattr(plan, 'model_choice', '') != 'unknown_tabletop':
            return True
        report = dict(plan_id=str(plan.plan_id), physical_grip_verified=False)
        try:
            if _plan_phase(plan) != _CONTACT_EXECUTION_PLAN:
                raise ValueError('MEASURED_CONTACT_PHASE_INVALID')
            with self._following_evidence_lock:
                epoch = self._following_epoch_ns
                joints = deepcopy(self.latest_accepted_joint_state)
            if joints is None or joints.header.frame_id != 'sdk_measured':
                raise ValueError('MEASURED_CONTACT_ACCEPTED_FEEDBACK_MISSING')
            stamp = _stamp_nanoseconds(joints.header.stamp)
            now = _stamp_nanoseconds(rospy.Time.now())
            maximum_age = float(rospy.get_param(
                '/robot/strict_execution_controller_sync_max_feedback_age_sec', .5))
            if (type(epoch) is not int or epoch <= 0 or stamp < epoch
                    or not math.isfinite(maximum_age) or not 0 < maximum_age <= .5
                    or not 0 <= (now-stamp)*1e-9 <= maximum_age):
                raise ValueError('MEASURED_CONTACT_FEEDBACK_STALE_OR_EPOCH_INVALID')
            names, positions = list(joints.name), list(joints.position)
            if len(names) != len(positions) or len(set(names)) != len(names):
                raise ValueError('MEASURED_CONTACT_JOINT_NAMES_INVALID')
            measured = dict(zip(names, positions))
            arm = [float(measured[name]) for name in ARM_NAMES]
            opening = float(measured['right_finger'])
            description = rospy.get_param('/robot_description', '')
            gripper_config = deepcopy(rospy.get_param('/grasp_6d/remote/gripper_geometry', {}))
            fk = SerialUrdfFk(description, ARM_NAMES)
            completed = getattr(self, '_last_fixed_endpoint_compensation_report', None)
            if (not isinstance(completed, dict)
                    or completed.get('code') != 'PREGRASP_MEASURED_CONVERGED'
                    or completed.get('plan_id') != plan.plan_id
                    or completed.get('fixed_goal_pose_index') != 2
                    or completed.get('fixed_goal_pose') != list(pose_values(plan.poses[2]))
                    or completed.get('epoch_ns') != epoch
                    or completed.get('model_sha256') != fk.model_sha256
                    or _stamp_nanoseconds(plan.header.stamp) < epoch
                    or type(completed.get('accepted_stamp_ns')) is not int
                    or stamp < completed['accepted_stamp_ns']):
                raise ValueError('MEASURED_CONTACT_COMPLETED_ENDPOINT_CHANGED_OR_MISSING')
            evaluate = plan_contact_evaluator(plan, gripper_config, opening,
                require_measured_bilateral_contact=gcfg.get(
                    'unknown_require_measured_bilateral_contact', False))
            report.update(evaluate(fk(arm)), accepted_stamp_ns=stamp, epoch_ns=epoch,
                          model_sha256=fk.model_sha256, measured_opening_width_m=opening)
            height_validation, height_report = validate_contact_height_registration_margin(
                plan, gcfg, gripper_config, opening, actual_T_base_tool0=fk(arm))
            report['height_registration_margin'] = height_report
            if not height_validation.ok:
                report.update(ok=False, code=height_validation.code,
                              reason=height_validation.reason)
            with self._grasp6d_plan_guard():
                validation = self._validate_bound_plan_locked(plan, gcfg or {})
                if not validation.ok:
                    raise ValueError('MEASURED_CONTACT_AUTHORITY_CHANGED: '+validation.code)
            # Authority validation may wait for locks or ROS parameters. Check
            # model and epoch after that wait, not only before entering it.
            if (rospy.get_param('/robot_description', '') != description
                    or rospy.get_param('/grasp_6d/remote/gripper_geometry', {}) != gripper_config):
                raise ValueError('MEASURED_CONTACT_MODEL_CHANGED')
            with self._following_evidence_lock:
                if epoch != self._following_epoch_ns:
                    raise ValueError('MEASURED_CONTACT_EPOCH_CHANGED')
            # FK/config/authority validation can take time. Age the same source
            # again at the handoff, never treat validation time as new feedback.
            if not 0 <= (_stamp_nanoseconds(rospy.Time.now())-stamp)*1e-9 <= maximum_age:
                raise ValueError('MEASURED_CONTACT_FEEDBACK_EXPIRED_DURING_VALIDATION')
        except Exception as exc:
            report.update(ok=False, code='MEASURED_CONTACT_EVIDENCE_INVALID', reason=str(exc))
        self._last_measured_contact_sample = deepcopy(report)
        rospy.loginfo('Measured contact before closure: %s', json.dumps(report, sort_keys=True))
        if report.get('ok') is not True:
            self.set_state(GraspStages.FAILED, '%s: %s' % (
                report.get('code', 'MEASURED_CONTACT_UNAVAILABLE'), report.get('reason', '')))
            return False
        return True

    @staticmethod
    def _fresh_bilateral_hold_sample(sample, after_ns, now_ns):
        """Closure commands and old/simulated tactile values prove no grasp."""
        try:
            stamps = [_stamp_nanoseconds(item.header.stamp)
                      for item in (sample, sample.left, sample.right)]
            forces = [float(item.total_force_mn)
                      for item in (sample.left, sample.right)]
            flags = (sample.valid, sample.left.valid, sample.right.valid,
                     sample.left_contact, sample.right_contact,
                     sample.left.contact, sample.right.contact, sample.object_grasped)
            return (all(value is True for value in flags)
                    and sample.slip_detected is False
                    and all(after_ns < stamp <= now_ns
                            and now_ns - stamp <= 500000000 for stamp in stamps)
                    and all(math.isfinite(force) and force > 0.0 for force in forces)
                    and math.isfinite(float(sample.total_grip_force_mn))
                    and sample.total_grip_force_mn > 0.0)
        except (AttributeError, TypeError, ValueError, OverflowError):
            return False

    def _finish_grasp_without_lift(self, plan, gcfg):
        """Leave the accepted closure in place; never reopen, retreat or lift."""
        if not self._execution_checkpoint(plan, gcfg, 'hold after closure'):
            return False
        after_ns = _stamp_nanoseconds(rospy.Time.now())
        verified = False
        # A short observation window only. Never move to obtain verification.
        # A missing/disconnected sensor leaves the result explicitly unknown.
        if rospy.get_param('/tactile/simulate', None) is False:
            deadline = time.monotonic() + 2.0
            consecutive = 0
            first_ns = last_ns = 0
            while time.monotonic() < deadline and self.active and not rospy.is_shutdown():
                try:
                    sample = rospy.wait_for_message('/tactile/state', TactileState,
                        timeout=min(0.4, max(0.001, deadline - time.monotonic())))
                except rospy.ROSException:
                    consecutive = 0
                    first_ns = last_ns = 0
                    continue
                stamp_ns = _stamp_nanoseconds(sample.header.stamp)
                now_ns = _stamp_nanoseconds(rospy.Time.now())
                if (not self._fresh_bilateral_hold_sample(sample, after_ns, now_ns)
                        or stamp_ns <= last_ns
                        or (last_ns and stamp_ns - last_ns > 500000000)):
                    consecutive = 0
                    first_ns = last_ns = 0
                    continue
                first_ns = first_ns or stamp_ns
                last_ns = stamp_ns
                consecutive += 1
                if consecutive >= 3 and last_ns - first_ns >= 200000000:
                    verified = True
                    break
        if not self._execution_checkpoint(plan, gcfg, 'hold result acknowledgement'):
            return False
        if verified:
            self.set_state(GraspStages.SUCCESS,
                'GRASP_HOLD_CONFIRMED: fresh bilateral tactile contact; no lift executed', True)
            return True
        self.set_state(GraspStages.HOLDING,
            'GRASP_HOLD_UNVERIFIED: close command accepted; holding without lift; '
            'physical grip is not confirmed', False)
        return False

    @staticmethod
    def _near_field_strategy(gcfg):
        config = gcfg if isinstance(gcfg, dict) else {}
        return str(
            config.get('near_field_strategy', 'legacy_gated')
            or 'legacy_gated'
        ).strip().lower()

    def _direct_near_field_enabled(self, gcfg):
        return (
            self._near_field_strategy(gcfg)
            == 'single_snapshot_direct'
        )

    def _maybe_rebind_near_field_grasp6d_plan(
        self,
        gcfg,
        gripper_cfg,
        current_plan,
        move_pose=None,
        strict_execute_pose=None,
    ):
        if not self._cfg_bool(gcfg, 'near_field_replan_enabled', False):
            return current_plan
        direct_near_field = self._direct_near_field_enabled(gcfg)
        required = self._cfg_bool(gcfg, 'near_field_replan_required', True)

        def stop_for_bound_failure():
            # Optional mode-specific revocation of this observation request.
            # Stop inference only; trajectory handling stays at its original
            # action boundaries, and no contact plan is fabricated/reused.
            check = getattr(self, '_near_field_wait_failure', None)
            failure = check(current_plan, gcfg) if callable(check) else None
            if failure is None or failure.ok:
                return False
            self._set_near_field_preview_stream(gcfg, False)
            self.set_state(GraspStages.FAILED, '%s: %s' % (failure.code, failure.reason))
            return True

        if stop_for_bound_failure():
            return None
        timeout = max(
            0.0,
            self._cfg_float(gcfg, 'near_field_replan_timeout_sec', 60.0),
        )
        poll_sec = max(
            0.02,
            self._cfg_float(gcfg, 'near_field_replan_poll_sec', 0.05),
        )
        slack_sec = max(
            0.0,
            self._cfg_float(
                gcfg,
                'near_field_replan_snapshot_slack_sec',
                0.20,
            ),
        )
        now = rospy.Time.now()
        minimum_stamp_ns = max(
            _stamp_nanoseconds(
                getattr(getattr(current_plan, 'header', None), 'stamp', None)
            ) + 1,
            _stamp_nanoseconds(now) - int(slack_sec * 1e9),
        )
        self.set_state(
            GraspStages.PLAN_PREGRASP,
            'waiting for near-field 6D preview',
        )
        stream_requested = (
            self._set_near_field_preview_stream(gcfg, True)
            if direct_near_field
            else self._request_near_field_preview_stream(gcfg)
        )
        if not stream_requested:
            if required:
                self.set_state(
                    GraspStages.FAILED,
                    'NEAR_FIELD_REPLAN_UNAVAILABLE: cannot request 6D preview stream',
                )
                return None
            rospy.logwarn(
                'Near-field 6D preview stream request failed; keeping existing bound plan'
            )
            return current_plan

        phase_started_sec = float(
            getattr(self, '_near_field_phase_started_sec', 0.0) or 0.0
        )
        phase_deadline_sec = float(
            getattr(self, '_near_field_phase_deadline_sec', 0.0) or 0.0
        )
        if direct_near_field and (
            not math.isfinite(phase_started_sec)
            or phase_started_sec <= 0.0
            or not math.isfinite(phase_deadline_sec)
            or phase_deadline_sec <= phase_started_sec
            or phase_deadline_sec <= _stamp_seconds(rospy.Time.now())
        ):
            self._set_near_field_preview_stream(gcfg, False)
            message = (
                'NEAR_FIELD_PHASE_DEADLINE_INVALID: direct near-field '
                'selection has no current positive phase deadline'
            )
            if required:
                self.set_state(GraspStages.FAILED, message)
                return None
            rospy.logwarn('%s; keeping existing bound plan', message)
            return current_plan
        if direct_near_field:
            minimum_stamp_ns = max(
                minimum_stamp_ns,
                _stamp_nanoseconds(
                    rospy.Time.from_sec(phase_started_sec)
                ),
            )

        start = time.monotonic()
        last_result = PlanValidationResult(
            False,
            'NEAR_FIELD_PLAN_WAITING',
            'waiting for fresh Preview rich plan',
        )
        recovery_attempted = False
        recovery_waiting = False
        recovery_stamp_ns = 0
        while self.active and not rospy.is_shutdown():
            if stop_for_bound_failure():
                return None
            within_budget = (
                _stamp_seconds(rospy.Time.now()) < phase_deadline_sec
                if direct_near_field
                else time.monotonic() - start <= timeout
            )
            if not within_budget:
                break
            if recovery_waiting:
                last_result = self._clear_view_observation_ready(
                    current_plan, recovery_stamp_ns, gcfg)
                if not last_result.ok:
                    if last_result.code == 'CLEAR_VIEW_OBSERVATION_WAITING':
                        rospy.sleep(poll_sec)
                        continue
                    self._set_near_field_preview_stream(gcfg, False)
                    self.set_state(GraspStages.FAILED,
                                   '%s: %s' % (last_result.code, last_result.reason))
                    return None
                # Keep the original deadline and target identity. The phase
                # handoff cancels old tickets and registers this new view
                # against the measured surface from before the motion.
                remaining = phase_deadline_sec - _stamp_seconds(rospy.Time.now())
                if remaining <= 0.0:
                    break
                self._set_near_field_active(
                    True, force=True, budget_sec=remaining,
                    reference_plan=current_plan,
                    absolute_deadline_sec=phase_deadline_sec)
                minimum_stamp_ns = max(minimum_stamp_ns, recovery_stamp_ns,
                                       _stamp_nanoseconds(rospy.Time.now()))
                recovery_waiting = False
            last_result, candidate = self._copy_near_field_preview_candidate(
                current_plan,
                minimum_stamp_ns,
                gcfg,
            )
            if last_result.ok:
                if stop_for_bound_failure():
                    return None
                before_freeze = getattr(self, '_before_near_field_contact_freeze', None)
                handoff = before_freeze(candidate, current_plan, gcfg) if callable(before_freeze) else None
                if handoff is not None:
                    if handoff.get('failed'):
                        return None
                    if not direct_near_field or handoff.get('retry') is not True:
                        self.set_state(GraspStages.FAILED, 'CONTACT_HANDOFF_INVALID')
                        return None
                    minimum_stamp_ns = max(minimum_stamp_ns, int(handoff['minimum_stamp_ns']))
                    phase_deadline_sec = float(handoff['phase_deadline_sec'])
                    if not math.isfinite(phase_deadline_sec) or phase_deadline_sec <= _stamp_seconds(rospy.Time.now()):
                        self.set_state(GraspStages.FAILED, 'CONTACT_HANDOFF_EXPIRED')
                        return None
                    continue
                def freeze_candidate():
                    # Recheck the unchanged phase budget after any asynchronous
                    # metadata wait, at the same atomic authority boundary.
                    if not (_stamp_seconds(rospy.Time.now()) < phase_deadline_sec
                            if direct_near_field else time.monotonic() - start <= timeout):
                        return None
                    return self._freeze_execution_plan(candidate,
                        allow_target_occlusion=(direct_near_field
                            and _plan_phase(candidate) == _CONTACT_EXECUTION_PLAN))
                validation, frozen = self._invoke_plan_bound_action(current_plan, gcfg,
                    'near-field contact rebind', freeze_candidate)
                if not validation.ok:
                    self.set_state(GraspStages.FAILED,
                        '%s: %s before near-field contact rebind' % (validation.code, validation.reason))
                    return None
                if frozen is None:
                    break  # No freeze after the original phase budget expired.
                after_freeze = getattr(self, '_after_near_field_contact_freeze', None)
                if callable(after_freeze):
                    try:
                        after_freeze(frozen, gcfg)
                    except Exception as exc:
                        self._execution_authority_revoked = True
                        self.set_state(GraspStages.FAILED,
                            'CONTACT_FREEZE_HANDOFF_FAILED: ' + str(exc))
                        return None
                # The remote single-snapshot gate holds this phase after success.
                # Keep the stream identity for the later final-refinement phase.
                rospy.loginfo(
                    'Rebound 6D execution authority to near-field plan %s '
                    'from Preview stamp age %.3fs',
                    str(getattr(frozen, 'plan_id', '') or ''),
                    float(last_result.age_sec),
                )
                self.set_state(
                    GraspStages.PLAN_PREGRASP,
                    'near-field 6D plan rebound: %s'
                    % str(getattr(frozen, 'plan_id', '') or ''),
                )
                if (
                    not direct_near_field
                    and not self._simulate_grasp6d_plan_if_required(
                        gcfg,
                        gripper_cfg,
                        frozen,
                    )
                ):
                    return None
                return frozen
            supplement = getattr(self, '_before_near_field_terminal_recovery', None)
            recovery = (supplement(last_result, current_plan, gcfg, move_pose,
                                   strict_execute_pose)
                        if direct_near_field and callable(supplement) else None)
            if recovery is not None:
                if recovery.get('failed'):
                    return None
                if recovery.get('waiting') is True:
                    rospy.sleep(poll_sec)
                    continue
                if recovery.get('retry') is not True:
                    self._set_near_field_preview_stream(gcfg, False)
                    self.set_state(GraspStages.FAILED, 'OBSERVATION_CONTINUATION_INVALID')
                    return None
                try:
                    next_stamp = int(recovery['minimum_stamp_ns'])
                    next_deadline = float(recovery['phase_deadline_sec'])
                    next_plan = recovery['current_plan']
                    if (next_stamp <= minimum_stamp_ns or next_plan is None
                            or not math.isfinite(next_deadline)
                            or next_deadline <= _stamp_seconds(rospy.Time.now())):
                        raise ValueError('invalid observation continuation binding')
                except (KeyError, TypeError, ValueError, OverflowError):
                    self._set_near_field_preview_stream(gcfg, False)
                    self.set_state(GraspStages.FAILED, 'OBSERVATION_CONTINUATION_INVALID')
                    return None
                minimum_stamp_ns = next_stamp
                phase_deadline_sec = next_deadline
                current_plan = next_plan
                continue
            coordinated_views = getattr(self, '_coordinated_observation_views', None)
            if (direct_near_field
                    and not (callable(coordinated_views) and coordinated_views())
                    and last_result.code == 'NEAR_FIELD_SURFACE_VIEW_REQUIRED'
                    and not recovery_attempted
                    and _plan_phase(current_plan) == _FAR_FIELD_OBSERVATION_PLAN
                    and callable(move_pose) and callable(strict_execute_pose)):
                recovery_attempted = True
                recovery_config = dict(gcfg)
                # This observation starts 18-22 cm away. Keep it in that
                # range; the final-refinement retreat profile starts closer.
                recovery_config['clear_view_reacquisition_radial_retreat_m'] = 0.0
                recovery_config['clear_view_reacquisition_lateral_offset_m'] = min(
                    0.040, self._cfg_float(gcfg,
                        'clear_view_reacquisition_lateral_offset_m', 0.060))
                recovery_config['clear_view_observation_range_required'] = True
                recovery_config['clear_view_bilateral_surface_required'] = True
                last_result = self._execute_clear_view_reacquisition(
                    current_plan, recovery_config, move_pose,
                    strict_execute_pose, gripper_cfg)
                if not last_result.ok:
                    self._set_near_field_preview_stream(gcfg, False)
                    self.set_state(GraspStages.FAILED,
                                   '%s: %s' % (last_result.code, last_result.reason))
                    return None
                recovery_stamp_ns = int(getattr(
                    self, '_clear_view_reacquisition_minimum_stamp_ns', 0) or 0)
                if recovery_stamp_ns <= 0:
                    recovery_stamp_ns = _stamp_nanoseconds(rospy.Time.now()) + 1
                recovery_waiting = True
                continue
            if (
                direct_near_field
                and (last_result.code in _DIRECT_NEAR_FIELD_TERMINAL_CODES
                     or getattr(last_result, 'terminal_for_request', False))
            ):
                if not self._set_near_field_preview_stream(gcfg, False):
                    rospy.logwarn(
                        'Direct near-field preview stream disable request '
                        'failed after terminal Preview'
                    )
                message = '%s: %s' % (
                    last_result.code,
                    last_result.reason,
                )
                if required:
                    self.set_state(GraspStages.FAILED, message)
                    return None
                rospy.logwarn('%s; keeping existing bound plan', message)
                return current_plan
            rospy.sleep(poll_sec)

        if direct_near_field:
            if not self._set_near_field_preview_stream(gcfg, False):
                rospy.logwarn(
                    'Direct near-field preview stream disable request failed '
                    'after terminal replan wait'
                )
        timeout_code = (
            'NEAR_FIELD_DIRECT_TIMEOUT'
            if direct_near_field
            else 'NEAR_FIELD_REPLAN_TIMEOUT'
        )
        message = (
            '%s: no fresh near-field 6D preview after '
            '%.1fs; last=%s: %s'
        ) % (
            timeout_code,
            timeout,
            last_result.code,
            last_result.reason,
        )
        if required:
            self.set_state(GraspStages.FAILED, message)
            return None
        rospy.logwarn('%s; keeping existing bound plan', message)
        return current_plan

    def _set_near_field_preview_stream(self, gcfg, enabled):
        if not self._cfg_bool(gcfg, 'near_field_replan_request_stream', True):
            return True
        timeout = max(
            0.0,
            self._cfg_float(
                gcfg,
                'near_field_replan_service_timeout_sec',
                3.0,
            ),
        )
        desired = bool(enabled)
        try:
            rospy.wait_for_service('/grasp_6d/request_plan', timeout=timeout)
            response = rospy.ServiceProxy(
                '/grasp_6d/request_plan',
                TriggerZero,
            )(desired)
        except Exception as exc:
            rospy.logwarn(
                'Near-field 6D stream %s request failed: %s',
                'enable' if desired else 'disable',
                exc,
            )
            return False
        if bool(getattr(response, 'success', False)):
            return True
        rospy.logwarn(
            'Near-field 6D stream %s request rejected: %s',
            'enable' if desired else 'disable',
            str(getattr(response, 'message', '') or ''),
        )
        return False

    def _request_near_field_preview_stream(self, gcfg):
        return self._set_near_field_preview_stream(gcfg, True)

    @staticmethod
    def _clear_view_preflight_metrics(response):
        """Extract the strict planner's duration/path metrics from a reply.

        ``SetTargetPose`` predates the duration field and therefore carries the
        metrics in its bounded status string.  Test doubles and future service
        versions may expose structured attributes; both forms are accepted,
        while malformed values are rejected so ranking never uses invented
        numbers.
        """
        message = str(getattr(response, 'message', '') or '')
        nested = getattr(response, 'metrics', None)
        if not isinstance(nested, dict):
            nested = {}

        def read(names):
            for name in names:
                if name in nested:
                    value = nested.get(name)
                else:
                    value = getattr(response, name, None)
                if value is not None:
                    try:
                        number = float(value)
                    except (TypeError, ValueError, OverflowError):
                        return None
                    if not math.isfinite(number) or number < 0.0:
                        return None
                    return number
            for name in names:
                match = re.search(
                    r'(?:^|\s|;)%s=([-+0-9.eE]+)' % re.escape(name),
                    message,
                )
                if match:
                    try:
                        number = float(match.group(1))
                    except (TypeError, ValueError, OverflowError):
                        return None
                    if not math.isfinite(number) or number < 0.0:
                        return None
                    return number
            return None

        duration = read(
            (
                'joint_duration_lower_bound_sec',
                'execution_duration_lower_bound_sec',
                'duration_lower_bound_sec',
            )
        )
        path_cost = read(('joint_path_cost', 'path_cost'))
        max_delta = read(('joint_max_delta', 'max_delta'))
        if duration is None or path_cost is None or max_delta is None:
            return None
        limiting_joint = str(
            nested.get('hardware_limiting_joint', '')
            if 'hardware_limiting_joint' in nested
            else getattr(response, 'hardware_limiting_joint', '') or ''
        )
        if not limiting_joint:
            match = re.search(
                r'(?:^|\s|;)hardware_limiting_joint=([^\s;]+)',
                message,
            )
            if match:
                limiting_joint = match.group(1)
        return {
            'joint_duration_lower_bound_sec': float(duration),
            'execution_duration_lower_bound_sec': float(duration),
            'joint_path_cost': float(path_cost),
            'joint_max_delta': float(max_delta),
            'hardware_limiting_joint': limiting_joint,
        }

    @staticmethod
    def _clear_view_response_success(response):
        if isinstance(response, tuple) and response:
            return bool(response[0])
        return bool(getattr(response, 'success', False))

    @staticmethod
    def _clear_view_response_message(response):
        if isinstance(response, tuple):
            return str(response[1] if len(response) > 1 else '')
        return str(getattr(response, 'message', '') or '')

    def _qualify_clear_view_candidate(self, response, target, plan, config, gripper):
        """Rank only complete candidate paths when path evidence is required.

        This is prospective evidence, never permission to move. The gateway
        repeats validation against the final trajectory and current reference.
        """
        metrics = self._clear_view_preflight_metrics(response)
        if metrics is None:
            raise ValueError('malformed strict metrics')
        if not self._cfg_bool(config, 'clear_view_reacquisition_path_evidence_required', False):
            return metrics
        from alicia_flexible_grasp.robot.observation_path_guard import FrozenObservationScene
        from alicia_flexible_grasp.robot.observation_preview import decode_path_evidence
        from alicia_flexible_grasp.robot.observation_tracking_contract import qualify_contract_path
        match = re.search(r'(?:^|\s)observation_path_evidence=(\S+)',
                          self._clear_view_response_message(response))
        if match is None or gripper is None:
            raise ValueError('timed path evidence and gripper geometry are required')
        if rospy.get_param('/robot/observation_tracking_contract_enabled', False) is not True:
            raise ValueError('candidate tracking contract must match the enabled executor')
        fk = SerialUrdfFk(rospy.get_param('/robot_description'), ARM_NAMES)
        # _route_bound_pose_service sends the frozen scene's Header, while the
        # input candidate retains measured TF time. Verify the exact wire goal.
        if str(target.header.frame_id) != str(plan.header.frame_id):
            raise ValueError('clear-view candidate frame differs from frozen scene')
        request_target = deepcopy(target)
        request_target.header = deepcopy(plan.header)
        evidence, trajectory, hold = decode_path_evidence(match.group(1), request_target, fk)
        result = qualify_contract_path(trajectory, hold, FrozenObservationScene.from_plan(plan),
            fk, gripper, evidence['opening'], rospy.get_param('/alicia_controller/constraints'),
            rospy.get_param('/alicia_controller/stop_trajectory_duration'))
        if not result['ok']:
            raise ValueError('candidate path not qualified: %s' % result)
        duration = float(trajectory.joint_trajectory.points[-1].time_from_start.to_sec())
        if not math.isfinite(duration) or duration <= 0.:
            raise ValueError('invalid timed candidate duration')
        metrics['timed_execution_duration_sec'] = duration
        rospy.loginfo('Clear-view candidate path qualified: duration=%.3fs max_delta=%.3frad '
                      'trajectory=%s', duration, metrics['joint_max_delta'], evidence['trajectory_sha256'])
        return metrics

    def _clear_view_observation_ready(
        self,
        plan,
        minimum_stamp_ns,
        gcfg,
    ):
        """Require a post-move target observation before accepting a Preview."""
        latest = getattr(self, 'latest_obj', None)
        if latest is None or not bool(getattr(latest, 'detected', False)):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_OBSERVATION_WAITING',
                'waiting for a detected target after clear-view motion',
            )
        source_stamp = self._object_source_stamp(latest)
        source_ns = _stamp_nanoseconds(source_stamp)
        if source_ns <= 0 or source_ns < int(minimum_stamp_ns):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_OBSERVATION_WAITING',
                'target observation is older than the clear-view move',
            )
        try:
            if not self._observed_target_matches_plan(plan, latest, gcfg):
                return PlanValidationResult(
                    False,
                    'FINAL_REFINE_3D_INVALID',
                    'post-clear-view target track no longer matches the bound plan',
                )
        except Exception as exc:
            return PlanValidationResult(
                False,
                'FINAL_REFINE_3D_INVALID',
                'post-clear-view target association failed: %s' % exc,
            )
        return PlanValidationResult(True, 'CLEAR_VIEW_OBSERVATION_READY', '')

    def _execute_clear_view_reacquisition(
        self,
        current_plan,
        gcfg,
        move_pose,
        strict_execute_pose,
        gripper_cfg=None,
    ):
        """Strictly plan and execute at most one no-contact observation move."""
        config = dict(gcfg) if isinstance(gcfg, dict) else {}
        if _plan_phase(current_plan) != _FAR_FIELD_OBSERVATION_PLAN:
            # Final contact refinement uses the separate contact planner and
            # has no observation trajectory evidence transport contract.
            config['clear_view_reacquisition_path_evidence_required'] = False
            config['clear_view_reacquisition_camera_roll_offsets_deg'] = (0.0,)
        if not self._cfg_bool(
            config,
            'clear_view_reacquisition_enabled',
            True,
        ):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'clear-view reacquisition is disabled',
            )
        try:
            maximum_attempts = int(
                config.get('clear_view_reacquisition_max_attempts', 1)
            )
        except (TypeError, ValueError, OverflowError):
            maximum_attempts = 0
        attempts = int(
            getattr(self, '_clear_view_reacquisition_attempts', 0) or 0
        )
        if maximum_attempts != 1 or attempts >= maximum_attempts:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'the single clear-view reacquisition attempt is already consumed',
            )
        if not callable(move_pose) or not callable(strict_execute_pose):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'strict MoveIt planning and execution services are required',
            )
        if 'clear_view_reacquisition_camera_body_radius_m' not in config:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'clear-view camera body radius configuration is required',
            )
        envelope_radius = self._cfg_float(
            config,
            'clear_view_reacquisition_camera_body_radius_m',
            float('nan'),
        )
        if not math.isfinite(envelope_radius) or envelope_radius <= 0.0:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'clear-view camera body radius must be finite and positive',
            )
        opening = None
        runtime_gripper = None
        if gripper_cfg is not None:
            physical_opening = self._cfg_float(
                gripper_cfg,
                'open_position_m',
                float('nan'),
            )
            required_opening = _strict_json_number(
                getattr(current_plan, 'required_open_width_m', float('nan'))
            )
            if (
                not math.isfinite(physical_opening)
                or physical_opening <= 0.0
                or required_opening is None
                or required_opening <= 0.0
            ):
                return PlanValidationResult(
                    False,
                    'CLEAR_VIEW_REACQUISITION_FAILED',
                    'physical and plan-required gripper openings are required',
                )
            opening = max(physical_opening, required_opening)
            runtime_gripper = GripperGeometry(
                max_inner_gap_m=ANALYTICAL_MAX_INNER_GAP_M,
                jaw_clearance_each_side_m=0.002,
                finger_size_xyz_m=ANALYTICAL_FINGER_SIZE_XYZ_M,
                palm_size_xyz_m=ANALYTICAL_PALM_SIZE_XYZ_M,
                support_clearance_m=0.003,
            )

        current_pose = self._current_tool_pose_base()
        current_camera_pose = self._current_camera_pose_base()
        target_center = self._plan_geometry_center_xyz(current_plan)
        geometry = getattr(current_plan, 'object_geometry', None)
        normal_msg = getattr(geometry, 'support_normal_base', None)
        if (
            current_pose is None
            or current_camera_pose is None
            or target_center is None
            or normal_msg is None
        ):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'measured tool/camera poses and frozen support geometry are required',
            )
        try:
            lateral_offset = self._cfg_float(
                config, 'clear_view_reacquisition_lateral_offset_m', 0.060)
            camera_distance_band = None
            if self._cfg_bool(config, 'clear_view_observation_range_required', False):
                camera_xyz = self._pose_position_xyz(current_camera_pose)
                radius_squared = sum((camera_xyz[i] - target_center[i]) ** 2
                                     for i in range(3))
                maximum = self._cfg_float(
                    config, 'observation_camera_target_max_distance_m', 0.220)
                minimum = self._cfg_float(
                    config, 'observation_camera_target_min_distance_m', 0.180)
                if (not all(math.isfinite(value) for value in
                            (minimum, maximum, radius_squared))
                        or minimum <= 0.0 or maximum - minimum <= 0.010
                        or not minimum ** 2 <= radius_squared <= maximum ** 2):
                    raise ValueError('current camera is outside observation range')
                # Reserve the same 5 mm endpoint margin, including when the
                # measured start is near the maximum observation distance.
                camera_distance_band = (minimum + 0.005, maximum - 0.005)
            bilateral_axis = None
            if self._cfg_bool(config, 'clear_view_bilateral_surface_required', False):
                normal = _normalize_vector3((normal_msg.x, normal_msg.y, normal_msg.z),
                                            'support normal')
                dimensions = geometry.size_xyz_m
                obb_q = _quaternion_xyzw(geometry.pose_base)
                axes = []
                for size, local_axis in zip((dimensions.x, dimensions.y, dimensions.z),
                                           ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))):
                    axis = _rotate_vector(obb_q, local_axis)
                    if (math.isfinite(size) and 0. < size < ANALYTICAL_MAX_INNER_GAP_M
                            and abs(_dot3(axis, normal)) < 0.1):
                        planar = tuple(axis[i] - _dot3(axis, normal)*normal[i] for i in range(3))
                        axes.append((size, _normalize_vector3(planar, 'planar OBB jaw axis')))
                if not axes:
                    raise ValueError('no physically graspable planar OBB axis for bilateral recovery')
                bilateral_axis = min(axes, key=lambda item: item[0])[1]
                rospy.loginfo('Bilateral surface recovery targets opposite jaw hemisphere: axis=%s',
                              str(bilateral_axis))
            candidates = make_clear_view_reacquisition_poses(
                current_pose,
                target_center,
                (
                    normal_msg.x,
                    normal_msg.y,
                    normal_msg.z,
                ),
                lateral_offset_m=lateral_offset,
                radial_retreat_m=self._cfg_float(
                    config,
                    'clear_view_reacquisition_radial_retreat_m',
                    0.040,
                ),
                minimum_contact_clearance_m=self._cfg_float(
                    config,
                    'clear_view_reacquisition_minimum_contact_clearance_m',
                    0.080,
                ),
                current_camera_pose=current_camera_pose,
                envelope_radius_m=envelope_radius,
                opening_width_m=opening,
                gripper_geometry=runtime_gripper,
                camera_distance_band_m=camera_distance_band,
                bilateral_jaw_axis_base=bilateral_axis,
                camera_roll_offsets_deg=config.get(
                    'clear_view_reacquisition_camera_roll_offsets_deg', (0.0,)),
                bilateral_azimuth_offsets_deg=config.get(
                    'clear_view_reacquisition_bilateral_azimuth_offsets_deg')
                    if bilateral_axis is not None else None,
            )
        except Exception as exc:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'cannot construct clear-view candidates: %s' % exc,
            )

        # Consume the budget before any preflight. Failed preflights are
        # still one attempted observation and may not unlock another move.
        self._clear_view_reacquisition_attempts = attempts + 1
        self.set_state(
            GraspStages.PLAN_PREGRASP,
            'strictly preflighting clear-view reacquisition candidates',
        )
        reachable = []
        failures = []
        rejected_for_phase_budget = False
        comparison_seconds = self._cfg_float(
            config, 'clear_view_reacquisition_comparison_budget_sec', 8.0)
        search_seconds = self._cfg_float(
            config, 'clear_view_reacquisition_search_budget_sec', 25.0)
        if (not all(math.isfinite(v) for v in (comparison_seconds, search_seconds))
                or comparison_seconds < 0.0 or search_seconds <= 0.0
                or comparison_seconds > search_seconds):
            return PlanValidationResult(False, 'CLEAR_VIEW_REACQUISITION_FAILED',
                                        'invalid clear-view search budget')
        search_started = time.monotonic()
        first_qualified_at = None
        last_preflight_index = -1
        for index, candidate in enumerate(candidates):
            now = time.monotonic()
            if (now - search_started >= search_seconds
                    or (first_qualified_at is not None
                        and now - first_qualified_at >= comparison_seconds)):
                break
            if self._cfg_bool(config, 'clear_view_observation_range_required', False):
                reserve = self._cfg_float(config, 'clear_view_reacquisition_inference_reserve_sec', 20.0)
                deadline = float(getattr(self, '_near_field_phase_deadline_sec', 0.0))
                incumbent_duration = min((item[0].get('timed_execution_duration_sec',
                    item[0]['joint_duration_lower_bound_sec']) for item in reachable), default=0.)
                if _stamp_seconds(rospy.Time.now()) + incumbent_duration + .9 + reserve >= deadline:
                    break
            last_preflight_index = index
            try:
                response = move_pose(candidate, False)
            except Exception as exc:
                failures.append('candidate_%d exception: %s' % (index, exc))
                continue
            response_message = self._clear_view_response_message(response)
            if not self._clear_view_response_success(response):
                failures.append(
                    'candidate_%d strict planning failed: %s'
                    % (index, response_message)
                )
                continue
            if (
                is_position_only_fallback_message(response_message)
                or is_orientation_fallback_message(response_message)
            ):
                failures.append(
                    'candidate_%d used a forbidden MoveIt fallback' % index
                )
                continue
            try:
                metrics = self._qualify_clear_view_candidate(
                    response, candidate, current_plan, config, runtime_gripper)
            except Exception as exc:
                failures.append('candidate_%d: %s' % (index, exc))
                continue
            if self._cfg_bool(config, 'clear_view_observation_range_required', False):
                duration = float(metrics.get('timed_execution_duration_sec',
                                             metrics['joint_duration_lower_bound_sec']))
                # Qualification can itself take seconds. A path that no longer
                # fits the original phase deadline is not an incumbent; allow
                # the bounded search to find a shorter path instead.
                if _stamp_seconds(rospy.Time.now()) + duration + .9 + reserve >= deadline:
                    rejected_for_phase_budget = True
                    failures.append('candidate_%d exceeds remaining near-field budget' % index)
                    continue
            reachable.append((metrics, index, candidate))
            if first_qualified_at is None:
                first_qualified_at = time.monotonic()
            # Zero comparison time uses the first fully qualified, time-feasible
            # path. Do not begin another non-preemptible planning/proof call or
            # invalidate the cached trajectory while an executable path exists.
            if comparison_seconds == 0.0:
                break
        rospy.loginfo('Clear-view bounded search: generated=%d checked=%d qualified=%d unchecked=%d',
                      len(candidates), last_preflight_index + 1, len(reachable),
                      len(candidates) - last_preflight_index - 1)
        if not reachable:
            if self._cfg_bool(config, 'clear_view_observation_range_required', False):
                if (rejected_for_phase_budget or _stamp_seconds(rospy.Time.now()) + .9 + self._cfg_float(
                        config, 'clear_view_reacquisition_inference_reserve_sec', 20.0)
                        >= float(getattr(self, '_near_field_phase_deadline_sec', 0.0))):
                    return PlanValidationResult(False, 'NEAR_FIELD_DIRECT_TIMEOUT',
                                                'near-field budget exhausted during clear-view search')
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'bounded clear-view search found no qualified path (checked=%d/%d): %s'
                % (last_preflight_index + 1, len(candidates), '; '.join(failures)),
            )

        preferred = str(
            config.get('clear_view_reacquisition_preferred_side', 'negative')
            or 'negative'
        ).strip().lower()
        preferred_index = 0 if preferred in ('negative', 'minus', '-1', 'left') else 1
        selected_metrics, selected_index, selected_pose = min(
            reachable,
            key=lambda item: (
                float(item[0].get('timed_execution_duration_sec',
                                 item[0]['joint_duration_lower_bound_sec'])),
                float(item[0]['joint_path_cost']),
                0 if item[1] == preferred_index else 1,
                item[1],
            ),
        )
        # The strict MoveIt endpoint intentionally retains only its most
        # recently planned trajectory.  Planning a later candidate therefore
        # invalidates the cache for an earlier winner, even when that later
        # candidate is unreachable.  Re-plan an earlier winner immediately
        # before the atomic execute boundary; a last-candidate winner already
        # owns the current cache and needs no duplicate planning request.
        if selected_index != last_preflight_index:
            try:
                selected_response = move_pose(selected_pose, False)
            except Exception as exc:
                return PlanValidationResult(
                    False,
                    'CLEAR_VIEW_REACQUISITION_FAILED',
                    'selected clear-view candidate replan raised: %s' % exc,
                )
            selected_message = self._clear_view_response_message(
                selected_response
            )
            if (
                not self._clear_view_response_success(selected_response)
                or is_position_only_fallback_message(selected_message)
                or is_orientation_fallback_message(selected_message)
                or self._clear_view_preflight_metrics(selected_response) is None
            ):
                return PlanValidationResult(
                    False,
                    'CLEAR_VIEW_REACQUISITION_FAILED',
                    'selected clear-view candidate could not be strictly replanned',
                )
            try:
                selected_metrics = self._qualify_clear_view_candidate(
                    selected_response, selected_pose, current_plan, config, runtime_gripper)
            except Exception as exc:
                return PlanValidationResult(False, 'CLEAR_VIEW_REACQUISITION_FAILED',
                                            'selected clear-view path no longer qualified: %s' % exc)
        checkpoint = getattr(self, '_execution_checkpoint', None)
        if self._cfg_bool(config, 'clear_view_observation_range_required', False):
            deadline = float(getattr(self, '_near_field_phase_deadline_sec', 0.0))
            motion_seconds = float(selected_metrics.get('timed_execution_duration_sec',
                                                        selected_metrics['joint_duration_lower_bound_sec']))
            inference_reserve = self._cfg_float(
                config, 'clear_view_reacquisition_inference_reserve_sec', 20.0)
            if (not math.isfinite(deadline)
                    or not math.isfinite(inference_reserve) or inference_reserve <= 0.0
                    or _stamp_seconds(rospy.Time.now()) + motion_seconds + 0.9
                    + inference_reserve >= deadline):
                return PlanValidationResult(
                    False, 'NEAR_FIELD_DIRECT_TIMEOUT',
                    'remaining near-field budget cannot cover observation motion, settling and fresh inference')
        if callable(checkpoint) and not checkpoint(
            current_plan,
            config,
            'clear-view reacquisition execution',
        ):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'bound plan changed before clear-view execution',
            )
        try:
            action = lambda: strict_execute_pose(selected_pose, True)
            invoke = getattr(self, '_invoke_plan_bound_action', None)
            if callable(invoke):
                action_validation, response = invoke(
                    current_plan,
                    config,
                    'clear-view reacquisition',
                    action,
                )
                if not action_validation.ok:
                    return PlanValidationResult(
                        False,
                        'CLEAR_VIEW_REACQUISITION_FAILED',
                        'bound plan invalid before clear-view execution: %s: %s'
                        % (
                            action_validation.code,
                            action_validation.reason,
                        ),
                    )
            else:
                response = action()
        except Exception as exc:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'clear-view execution raised: %s' % exc,
            )
        if not self._clear_view_response_success(response):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'selected clear-view candidate failed: %s'
                % self._clear_view_response_message(response),
            )
        settle = getattr(self, '_wait_for_motion_settle', None)
        if callable(settle) and settle('clear-view reacquisition') is False:
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'clear-view feedback did not settle; refusing endpoint acceptance',
            )
        if not self._validate_measured_observation_envelope(
            current_plan, config, 'clear-view reacquisition',
        ):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'measured observation CAD envelope rejected after clear-view motion',
            )
        try:
            minimum_stamp_ns = _stamp_nanoseconds(rospy.Time.now()) + 1
        except Exception:
            minimum_stamp_ns = 1
        self._clear_view_reacquisition_minimum_stamp_ns = int(
            max(1, minimum_stamp_ns)
        )
        if not self._request_near_field_preview_stream(config):
            return PlanValidationResult(
                False,
                'CLEAR_VIEW_REACQUISITION_FAILED',
                'fresh near-field preview request failed after clear-view motion',
            )
        self.set_state(
            GraspStages.PLAN_PREGRASP,
            (
                'clear-view candidate %d executed; awaiting fresh registered '
                'observation (duration_lb=%.3fs path_cost=%.3f)'
            )
            % (
                selected_index,
                float(selected_metrics['joint_duration_lower_bound_sec']),
                float(selected_metrics['joint_path_cost']),
            ),
        )
        return PlanValidationResult(
            True,
            'CLEAR_VIEW_REACQUIRED',
            'one strict clear-view observation move completed',
        )

    def _check_final_refine_sequence(self, plan, gcfg):
        timeout = max(
            0.0,
            self._cfg_float(
                gcfg,
                'final_visual_refine_service_timeout_sec',
                3.0,
            ),
        )
        deadline_sec = 0.0
        if self._direct_near_field_enabled(gcfg):
            deadline_sec = float(getattr(self, '_near_field_phase_deadline_sec', 0.0))
            remaining = deadline_sec - _stamp_seconds(rospy.Time.now())
            if not math.isfinite(deadline_sec) or remaining <= 0.0:
                return PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                    'original final refinement deadline expired before sequence check')
            timeout = min(timeout, remaining)
        try:
            pregrasp, approach, grasp, lift = split_rich_plan_poses(plan)
            service_name = '/supervisor/check_pose_sequence_strict'
            rospy.wait_for_service(service_name, timeout=timeout)
            if deadline_sec > 0.0 and _stamp_seconds(rospy.Time.now()) >= deadline_sec:
                return PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                    'original final refinement deadline expired waiting for sequence service')
            request_args = [
                [pregrasp, approach, grasp, lift],
                ['pregrasp', 'approach', 'grasp', 'lift'],
                [False, True, True, True],
            ]
            if deadline_sec > 0.0:
                request_args.append(rospy.Time.from_sec(deadline_sec))
            response = rospy.ServiceProxy(
                service_name,
                CheckPoseSequence,
            )(*request_args)
        except Exception as exc:
            return PlanValidationResult(
                False,
                'MOVEIT_CHECK_ERROR',
                str(exc),
            )
        if deadline_sec > 0.0 and _stamp_seconds(rospy.Time.now()) >= deadline_sec:
            return PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                'original final refinement deadline expired during sequence check')
        if not bool(getattr(response, 'success', False)):
            failed_stage = str(
                getattr(response, 'failed_stage', '') or ''
            )
            message = str(getattr(response, 'message', '') or '')
            failure_code = normalize_final_refine_moveit_failure_code(
                getattr(response, 'failure_code', '')
            )
            return PlanValidationResult(
                False,
                failure_code,
                (
                    'final refinement %s failed: %s'
                    % (failed_stage or 'sequence', message)
                ),
            )
        return PlanValidationResult(
            True,
            reason=str(getattr(response, 'message', '') or ''),
        )

    def _final_visual_wait_failure(self, plan):
        """Mode-specific terminal evidence while explicitly waiting for vision."""
        return None

    def _wait_for_final_refine_reference(self, plan, minimum_stamp_ns, deadline, poll_sec):
        """Wait for a newly received observation acquired after arrival.

        The RGB-D receiver still verifies exact components and their original
        admission gates. This only prevents choosing an already stale anchor
        from before the final compensation step.
        """
        # Use the receiver's deployed latency contract. Its default (1.2 s)
        # differs from installations configured for slower image processing;
        # hard-coding that default would reject otherwise admissible new frames.
        try:
            maximum_source_age = float(rospy.get_param(
                '/grasp_6d/remote/planning_snapshot_max_inference_latency_sec', 1.2))
        except (TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(maximum_source_age) or maximum_source_age <= 0.:
            return None
        while self.active and not rospy.is_shutdown() and time.monotonic() < deadline:
            if self._final_visual_wait_failure(plan) is not None:
                return None
            with self._grasp6d_plan_guard():
                obj = deepcopy(getattr(self, 'latest_obj', None))
                received = getattr(self, '_latest_obj_received_monotonic', float('-inf'))
                received_source_ns = getattr(self, '_latest_obj_received_source_ns', 0)
            stamp = _stamp_nanoseconds(self._object_source_stamp(obj))
            source_age = (_stamp_nanoseconds(rospy.Time.now())-stamp)*1e-9
            age = time.monotonic()-received
            if (obj is not None and bool(getattr(obj, 'detected', False))
                    and stamp == received_source_ns
                    and stamp > minimum_stamp_ns and 0. <= source_age <= maximum_source_age
                    and 0. <= age <= .4
                    and self._observed_target_matches_plan(plan, obj, {})):
                return obj if self._final_visual_wait_failure(plan) is None else None
            remaining = deadline-time.monotonic()
            if remaining <= 0.:
                break
            rospy.sleep(min(poll_sec, remaining))
        return None

    def _maybe_final_refine_grasp6d_plan(
        self,
        gcfg,
        gripper_cfg,
        current_plan,
        move_pose=None,
        strict_execute_pose=None,
    ):
        move_pose = move_pose or getattr(
            self,
            '_final_refine_move_pose',
            None,
        )
        strict_execute_pose = strict_execute_pose or getattr(
            self,
            '_final_refine_strict_execute_pose',
            None,
        )
        if not self._cfg_bool(
            gcfg,
            'final_visual_refine_enabled',
            False,
        ):
            return current_plan
        required = self._cfg_bool(
            gcfg,
            'final_visual_refine_required',
            True,
        )
        timeout = max(
            0.0,
            self._cfg_float(
                gcfg,
                'final_visual_refine_timeout_sec',
                8.0,
            ),
        )
        poll_sec = max(
            0.02,
            self._cfg_float(
                gcfg,
                'final_visual_refine_poll_sec',
                0.05,
            ),
        )
        slack_sec = max(
            0.0,
            self._cfg_float(
                gcfg,
                'final_visual_refine_snapshot_slack_sec',
                0.20,
            ),
        )
        start = time.monotonic()
        now = rospy.Time.now()
        def within_deadline():
            return (time.monotonic() < start + timeout
                    and _stamp_seconds(rospy.Time.now()) < _stamp_seconds(now) + timeout)

        minimum_stamp_ns = max(
            _stamp_nanoseconds(
                getattr(getattr(current_plan, 'header', None), 'stamp', None)
            ) + 1,
            _stamp_nanoseconds(now) - int(slack_sec * 1e9),
        )
        self.set_state(
            GraspStages.PLAN_PREGRASP,
            'waiting for bounded final visual refinement',
        )
        if self._direct_near_field_enabled(gcfg) and timeout > 0.0:
            # Acquisition, phase handoff and inference share the original
            # final-refinement deadline; waiting does not grant another 20 s.
            reference = self._wait_for_final_refine_reference(
                current_plan, _stamp_nanoseconds(now), start+timeout, poll_sec)
            if (reference is None or not within_deadline()
                    or self._final_visual_wait_failure(current_plan) is not None):
                loss = self._final_visual_wait_failure(current_plan)
                if loss is not None:
                    self._set_near_field_preview_stream(gcfg, False)
                self.set_state(GraspStages.FAILED,
                    ('%s: %s' % (loss.code, loss.reason)) if loss is not None else
                    'FINAL_REFINE_REFERENCE_UNAVAILABLE: no fresh post-arrival observation within original deadline')
                return None
            self._set_near_field_active(
                True,
                force=True,
                budget_sec=timeout,
                reference_plan=current_plan,
                reference_object=reference,
                absolute_deadline_sec=_stamp_seconds(now)+timeout,
                planning_stage='final_refinement',
            )
            minimum_stamp_ns = max(
                minimum_stamp_ns,
                _stamp_nanoseconds(
                    rospy.Time.from_sec(self._near_field_phase_started_sec)
                ),
            )
        if not self._request_near_field_preview_stream(gcfg):
            if required:
                self.set_state(
                    GraspStages.FAILED,
                    'FINAL_REFINE_UNAVAILABLE: cannot request 6D preview stream',
                )
                return None
            rospy.logwarn(
                'Final visual refinement stream unavailable; keeping bound plan'
            )
            return current_plan

        try:
            refinement_policy = _final_refinement_registration_policy(gcfg)
        except (TypeError, ValueError, AttributeError) as exc:
            self.set_state(
                GraspStages.FAILED,
                'FINAL_REFINE_3D_INVALID: %s' % str(exc),
            )
            return None
        translation_limit = refinement_policy['maximum_translation_m']
        yaw_limit = math.radians(refinement_policy['maximum_yaw_deg'])
        roll_pitch_limit = math.radians(
            max(
                0.0,
                self._cfg_float(
                    gcfg,
                    'final_visual_refine_max_roll_pitch_change_deg',
                    4.0,
                ),
            )
        )
        last_result = PlanValidationResult(
            False,
            'FINAL_REFINE_WAITING',
            'waiting for a same-candidate close-range Preview plan',
        )
        clear_view_pending = False
        clear_view_observation_stamp_ns = 0
        while (
            self.active
            and not rospy.is_shutdown()
            and within_deadline()
        ):
            loss = self._final_visual_wait_failure(current_plan)
            if loss is not None:
                self._set_near_field_preview_stream(gcfg, False)
                self.set_state(GraspStages.FAILED, '%s: %s' % (loss.code, loss.reason))
                return None
            if clear_view_pending:
                observation_ready = self._clear_view_observation_ready(
                    current_plan,
                    clear_view_observation_stamp_ns,
                    gcfg,
                )
                if not observation_ready.ok:
                    last_result = observation_ready
                    if observation_ready.code != 'CLEAR_VIEW_OBSERVATION_WAITING':
                        break
                    rospy.sleep(poll_sec)
                    continue
            preview_result, observed = (
                self._copy_near_field_preview_candidate(
                    current_plan,
                    minimum_stamp_ns,
                    gcfg,
                    minimum_observation_stamp_ns=(
                        clear_view_observation_stamp_ns
                        if clear_view_pending
                        else 0
                    ),
                    preview_stage='final_refinement',
                )
            )
            if preview_result.code == 'CLEAR_VIEW_REQUIRED':
                if clear_view_pending:
                    last_result = PlanValidationResult(
                        False,
                        'CLEAR_VIEW_REACQUISITION_FAILED',
                        'fresh clear-view Preview still lacks sufficient 3D evidence',
                    )
                    break
                reacquisition = self._execute_clear_view_reacquisition(
                    current_plan,
                    gcfg,
                    move_pose,
                    strict_execute_pose,
                    gripper_cfg,
                )
                last_result = reacquisition
                if reacquisition.ok:
                    clear_view_pending = True
                    clear_view_observation_stamp_ns = int(
                        getattr(
                            self,
                            '_clear_view_reacquisition_minimum_stamp_ns',
                            0,
                        )
                        or 0
                    )
                    if clear_view_observation_stamp_ns <= 0:
                        clear_view_observation_stamp_ns = (
                            _stamp_nanoseconds(rospy.Time.now()) + 1
                        )
                    # Do not let the old Preview be mistaken for the fresh
                    # post-move registration while the stream catches up.
                    minimum_stamp_ns = max(
                        minimum_stamp_ns,
                        clear_view_observation_stamp_ns,
                    )
                    rospy.sleep(poll_sec)
                    continue
                break
            elif preview_result.ok:
                refinement, candidate, metrics = (
                    build_bounded_final_visual_refinement(
                        current_plan,
                        observed,
                        translation_limit,
                        yaw_limit,
                        roll_pitch_limit,
                    )
                )
                if (
                    not refinement.ok
                    and clear_view_pending
                    and refinement.code == 'FINAL_REFINE_CANDIDATE_SWITCH'
                ):
                    # A new clear view may expose a different hard-safe
                    # candidate family.  Treat it as a complete rebind, then
                    # retain the same evidence/track/support gates below.
                    candidate = deepcopy(observed)
                    refinement = PlanValidationResult(
                        True,
                        'CLEAR_VIEW_PLAN_REBOUND',
                        'fresh clear-view plan accepted as a complete rebind',
                    )
                    metrics = {
                        'translation_m': 0.0,
                        'yaw_rad': 0.0,
                        'observed_roll_pitch_change_rad': 0.0,
                    }
                last_result = refinement
                if refinement.ok:
                    centering = validate_calibration_centering_margin(
                        candidate,
                        gcfg,
                        gripper_cfg,
                    )
                    if not centering.ok:
                        last_result = centering
                        break
                    if centering.code == 'CALIBRATION_CENTERING_MARGIN_OVERRIDE':
                        rospy.logwarn(
                            'Refined plan contact centering margin explicitly '
                            'overridden: %s',
                            centering.reason,
                        )
                    if not self._execution_checkpoint(
                        current_plan,
                        gcfg,
                        'final visual refinement sequence',
                    ):
                        last_result = PlanValidationResult(
                            False,
                            'FINAL_REFINE_3D_INVALID',
                            'bound plan changed before final refinement sequence',
                        )
                        break
                    if not within_deadline():
                        last_result = PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                            'original final refinement deadline expired before sequence check')
                        break
                    sequence_result = self._check_final_refine_sequence(
                        candidate,
                        gcfg,
                    )
                    last_result = sequence_result
                    if sequence_result.ok:
                        if not within_deadline():
                            last_result = PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                                'original final refinement deadline expired during sequence check')
                            break
                        rebind_validation, frozen = self._invoke_plan_bound_action(
                            current_plan,
                            gcfg,
                            'final visual refinement rebind',
                            lambda: (self._freeze_execution_plan(candidate)
                                     if within_deadline() else None),
                        )
                        if not within_deadline():
                            last_result = PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                                'original final refinement deadline expired during rebind')
                            break
                        if not rebind_validation.ok or frozen is None:
                            last_result = PlanValidationResult(
                                False,
                                'FINAL_REFINE_3D_INVALID',
                                'bound plan changed before refinement rebind: %s: %s'
                                % (
                                    rebind_validation.code,
                                    rebind_validation.reason,
                                ),
                            )
                            break
                        rospy.loginfo(
                            (
                                'Bound final visual refinement plan %s: '
                                'translation=%.1fmm yaw=%.2fdeg '
                                'observed_roll_pitch=%.2fdeg; %s'
                            ),
                            str(getattr(frozen, 'plan_id', '') or ''),
                            float(metrics['translation_m']) * 1000.0,
                            math.degrees(float(metrics['yaw_rad'])),
                            math.degrees(
                                float(
                                    metrics[
                                        'observed_roll_pitch_change_rad'
                                    ]
                                )
                            ),
                            sequence_result.reason,
                        )
                        self.set_state(
                            GraspStages.PLAN_PREGRASP,
                            'bounded final visual refinement rebound: %s'
                            % str(getattr(frozen, 'plan_id', '') or ''),
                        )
                        if not self._simulate_grasp6d_plan_if_required(
                            gcfg,
                            gripper_cfg,
                            frozen,
                        ):
                            return None
                        if not within_deadline():
                            last_result = PlanValidationResult(False, 'FINAL_REFINE_TIMEOUT',
                                'original final refinement deadline expired before completion')
                            break
                        return frozen
            else:
                last_result = preview_result
                if clear_view_pending and preview_result.code not in _CLEAR_VIEW_WAITING_CODES:
                    break

            if (getattr(last_result, 'terminal_for_request', False)
                    or (self._direct_near_field_enabled(gcfg)
                        and (last_result.code in _DIRECT_NEAR_FIELD_TERMINAL_CODES
                             or (preview_result.ok and not last_result.ok)))):
                # A fresh one-shot Preview cannot repair its failed geometry
                # or sequence by polling the same snapshot again. Cached old
                # previews and missing frames still wait for this request.
                if clear_view_pending:
                    break
                self._set_near_field_preview_stream(gcfg, False)
                message = '%s: %s' % (last_result.code, last_result.reason)
                if required or last_result.code == 'FINAL_REFINE_PHASE_INVALID':
                    self.set_state(GraspStages.FAILED, message)
                    return None
                rospy.logwarn('%s; keeping existing bound plan', message)
                return current_plan

            elapsed = time.monotonic() - start
            rospy.sleep(poll_sec)

        clear_view_failed = (
            clear_view_pending
            or last_result.code == 'CLEAR_VIEW_REACQUISITION_FAILED'
        )
        if clear_view_failed:
            message = (
                'CLEAR_VIEW_REACQUISITION_FAILED: no valid post-move '
                'registration after the single clear-view attempt in %.1fs; '
                'last=%s: %s'
            ) % (timeout, last_result.code, last_result.reason)
        else:
            message = (
                'FINAL_REFINE_TIMEOUT: no bounded same-candidate refinement after '
                '%.1fs; last=%s: %s'
            ) % (timeout, last_result.code, last_result.reason)
        if required or clear_view_failed:
            self.set_state(GraspStages.FAILED, message)
            return None
        rospy.logwarn('%s; keeping existing bound plan', message)
        return current_plan

    def _copy_near_field_preview_candidate(
        self,
        current_plan,
        minimum_stamp_ns,
        gcfg,
        minimum_observation_stamp_ns=0,
        *,
        preview_stage='observation',
    ):
        # The observation view has its own planned camera standoff. After
        # pregrasp arrival, a registered close-range refinement must retain
        # contact authority, not return to the observation standoff interval.
        if (preview_stage not in ('observation', 'final_refinement')
                or (preview_stage == 'final_refinement'
                    and _plan_phase(current_plan) != _CONTACT_EXECUTION_PLAN)):
            return PlanValidationResult(
                False, 'FINAL_REFINE_PHASE_INVALID',
                'final refinement requires a bound contact execution plan',
                terminal_for_request=True,
            ), None
        with self._grasp6d_plan_guard():
            preview = deepcopy(
                getattr(self, 'latest_grasp6d_preview_plan', None)
            )
        if preview is None:
            return (
                PlanValidationResult(
                    False,
                    'NEAR_FIELD_PLAN_MISSING',
                    'no Preview rich plan has arrived',
                ),
                None,
            )
        preview_id = str(getattr(preview, 'plan_id', '') or '')
        current_id = str(getattr(current_plan, 'plan_id', '') or '')
        stamp_ns = _stamp_nanoseconds(
            getattr(getattr(preview, 'header', None), 'stamp', None)
        )
        # Freshness is a hard admission prerequisite.  In particular, a
        # stale cached Preview with the same plan_id must not be reported as a
        # harmless unchanged plan.
        if stamp_ns <= 0 or stamp_ns < int(minimum_stamp_ns):
            return (
                PlanValidationResult(
                    False,
                    (
                        'CLEAR_VIEW_PREVIEW_WAITING'
                        if int(minimum_observation_stamp_ns or 0) > 0
                        else 'FINAL_REFINE_3D_INVALID'
                    ),
                    (
                        'waiting for a Preview newer than the clear-view '
                        'move'
                        if int(minimum_observation_stamp_ns or 0) > 0
                        else 'Preview source timestamp is older than the near-field request window'
                    ),
                ),
                None,
            )
        diagnostic = str(getattr(preview, 'diagnostic', '') or '')

        def reject_current(result):
            # Source freshness above binds this rejection to the new request;
            # repeating the same frozen snapshot cannot repair invalid geometry.
            return PlanValidationResult(
                result.ok, result.code, result.reason, result.age_sec,
                terminal_for_request=(self._direct_near_field_enabled(gcfg)
                                      and result.code != 'CLEAR_VIEW_REQUIRED'),
            ), None

        terminal_code, separator, terminal_reason = diagnostic.partition(':')
        terminal_code = terminal_code.strip()
        terminal_reason = terminal_reason.strip()
        if (
            self._direct_near_field_enabled(gcfg)
            and not bool(getattr(preview, 'valid', False))
            and str(getattr(preview, 'candidate_source', '') or '')
            == _DIRECT_NEAR_FIELD_TERMINAL_SOURCE
            and stamp_ns > 0
            and stamp_ns >= int(minimum_stamp_ns)
            and separator
            and terminal_code in _DIRECT_NEAR_FIELD_TERMINAL_CODES
        ):
            return (
                PlanValidationResult(
                    False,
                    terminal_code,
                    terminal_reason or 'direct near-field planning failed',
                ),
                None,
            )
        current_phase = _plan_phase(current_plan)
        if (
            current_phase
            in (_FAR_FIELD_OBSERVATION_PLAN, _CONTACT_EXECUTION_PLAN)
            and _plan_phase(preview) != _CONTACT_EXECUTION_PLAN
        ):
            return reject_current(
                PlanValidationResult(
                    False,
                    'NEAR_FIELD_PLAN_PHASE_INVALID',
                    'Preview is not a contact execution plan',
                )
            )
        if int(minimum_observation_stamp_ns or 0) > 0:
            observation_ready = self._clear_view_observation_ready(
                current_plan,
                int(minimum_observation_stamp_ns),
                gcfg,
            )
            if not observation_ready.ok:
                return observation_ready, None
        # A genuinely fresh same-ID preview remains a harmless no-op.  The
        # freshness gate above must run first so stale cached plans cannot
        # leak NEAR_FIELD_PLAN_UNCHANGED and bypass final-refinement checks.
        if strict_plan_id_equal(preview_id, current_id):
            return (
                PlanValidationResult(
                    False,
                    'NEAR_FIELD_PLAN_UNCHANGED',
                    'Preview still matches the current execution plan',
                ),
                None,
            )
        now_sec = _stamp_seconds(rospy.Time.now())
        validation = validate_execution_plan(
            preview,
            now_sec,
            self._configured_plan_validity(gcfg),
        )
        if not validation.ok:
            # A final-refinement Preview has no authority to expose generic
            # plan/stamp/geometry diagnostics to the execution state machine.
            return reject_current(PlanValidationResult(
                False,
                'FINAL_REFINE_3D_INVALID',
                '%s: %s' % (validation.code, validation.reason),
            ))
        try:
            refinement_validation = validate_final_refinement_execution(
                current_plan,
                preview,
                gcfg,
            )
        except (TypeError, ValueError, AttributeError) as exc:
            return reject_current(PlanValidationResult(False, 'FINAL_REFINE_3D_INVALID', str(exc)))
        if not refinement_validation.ok:
            return reject_current(refinement_validation)
        _log_support_offset_warning(refinement_validation)
        drift = self._target_drift_result(
            preview,
            gcfg,
            clear_authority_on_fail=False,
        )
        if not drift.ok:
            return reject_current(drift)
        if preview_stage == 'observation':
            observation_range = self._observation_camera_target_range_result(
                preview,
                gcfg,
            )
            if not observation_range.ok:
                return reject_current(observation_range)
        return validation, preview

    def _confirm_final_center_alignment(self, plan, gcfg):
        """Require fresh, same-track 3D registration evidence after motion.

        This is deliberately independent of image centroids.  Each accepted
        Preview must be newer than the corrected plan and the preceding
        Preview, must retain the plan lineage/support binding, and must report
        a bounded registration translation residual.  Only the observation
        stream is read; this method never commands another motion.
        """
        config = gcfg if isinstance(gcfg, dict) else {}
        if not self._cfg_bool(
            config,
            'final_visual_refine_post_move_confirm_enabled',
            True,
        ):
            return PlanValidationResult(True, 'NOT_APPLICABLE', '')
        timeout = self._cfg_float(
            config,
            'final_visual_refine_post_move_confirm_timeout_sec',
            float('nan'),
        )
        required_raw = config.get(
            'final_visual_refine_post_move_confirm_required_samples',
            None,
        )
        max_jitter = self._cfg_float(
            config,
            'final_visual_refine_post_move_confirm_max_jitter_m',
            float('nan'),
        )
        max_residual = self._cfg_float(
            config,
            'final_visual_refine_post_move_confirm_max_residual_m',
            float('nan'),
        )
        try:
            required = int(required_raw)
            required_is_integral = (
                not isinstance(required_raw, bool)
                and float(required_raw) == float(required)
            )
        except (TypeError, ValueError, OverflowError):
            required = 0
            required_is_integral = False
        if (
            not math.isfinite(timeout)
            or timeout <= 0.0
            or required <= 0
            or not required_is_integral
            or not math.isfinite(max_jitter)
            or max_jitter < 0.0
            or not math.isfinite(max_residual)
            or max_residual < 0.0
        ):
            return PlanValidationResult(
                False,
                'FINAL_REFINE_POST_MOVE_CONFIRM_CONFIG_INVALID',
                'post-move confirmation thresholds must be finite and positive',
            )
        started = time.monotonic()
        try:
            confirmation_start_ns = _stamp_nanoseconds(rospy.Time.now())
            minimum_stamp_ns = (
                _stamp_nanoseconds(getattr(getattr(plan, 'header', None), 'stamp', None))
            )
            plan_id = str(getattr(plan, 'plan_id', '') or '')
        except Exception as exc:
            return PlanValidationResult(
                False,
                'FINAL_REFINE_POST_MOVE_CONFIRM_INVALID',
                'corrected plan timestamp is invalid: %s' % exc,
            )
        minimum_stamp_ns = max(
            minimum_stamp_ns,
            int(confirmation_start_ns),
        ) + 1

        deadline = started + timeout
        ros_deadline_sec = confirmation_start_ns * 1e-9 + timeout
        poll_sec = max(0.02, self._cfg_float(config, 'final_visual_refine_poll_sec', 0.05))

        def within_deadline():
            return (time.monotonic() < deadline
                    and _stamp_seconds(rospy.Time.now()) < ros_deadline_sec)

        def start_confirmation_phase():
            try:
                # The corrected pregrasp has already arrived. A cached object
                # from before arrival must not become the registration anchor.
                # All reference waits and repeated phases share one deadline.
                reference = self._wait_for_final_refine_reference(
                    plan, minimum_stamp_ns - 1, deadline, poll_sec)
                if (reference is None or not within_deadline()
                        or self._final_visual_wait_failure(plan) is not None):
                    loss = self._final_visual_wait_failure(plan)
                    if loss is not None:
                        return loss
                    return PlanValidationResult(
                        False,
                        'FINAL_REFINE_POST_MOVE_CONFIRM_REFERENCE_UNAVAILABLE',
                        'no fresh post-arrival reference within original confirmation deadline',
                    )
                remaining = min(deadline - time.monotonic(),
                                ros_deadline_sec - _stamp_seconds(rospy.Time.now()))
                phase_ok = self._set_near_field_active(
                    True,
                    force=True,
                    budget_sec=remaining,
                    reference_plan=plan,
                    reference_object=reference,
                    absolute_deadline_sec=ros_deadline_sec,
                    planning_stage='post_refine_confirmation',
                )
            except Exception as exc:
                return PlanValidationResult(
                    False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_PHASE_FAILED',
                    'cannot start fresh near-field phase: %s' % exc,
                )
            if phase_ok is False:
                return PlanValidationResult(
                    False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_PHASE_FAILED',
                    'fresh near-field phase was rejected',
                )
            if not within_deadline():
                return PlanValidationResult(False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_TIMEOUT',
                    'original confirmation deadline expired during phase handoff')
            try:
                requested = self._request_near_field_preview_stream(config)
            except Exception as exc:
                return PlanValidationResult(
                    False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_STREAM_FAILED',
                    'cannot request fresh Preview stream: %s' % exc,
                )
            if not within_deadline():
                return PlanValidationResult(False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_TIMEOUT',
                    'original confirmation deadline expired during stream request')
            if not requested:
                return PlanValidationResult(
                    False,
                    'FINAL_REFINE_POST_MOVE_CONFIRM_STREAM_FAILED',
                    'fresh Preview stream request was rejected',
                )
            return PlanValidationResult(True)

        phase_result = start_confirmation_phase()
        if not phase_result.ok:
            return phase_result
        samples = []
        last_stamp_ns = minimum_stamp_ns - 1
        last_invalid_reason = 'no fresh Preview registration evidence'
        while (
            getattr(self, 'active', True)
            and not rospy.is_shutdown()
            and within_deadline()
        ):
            loss = self._final_visual_wait_failure(plan)
            if loss is not None:
                return loss
            with self._grasp6d_plan_guard():
                preview = deepcopy(
                    getattr(self, 'latest_grasp6d_preview_plan', None)
                )
            if preview is not None:
                stamp_ns = _stamp_nanoseconds(
                    getattr(getattr(preview, 'header', None), 'stamp', None)
                )
                preview_id = str(getattr(preview, 'plan_id', '') or '')
                if stamp_ns <= last_stamp_ns or stamp_ns < minimum_stamp_ns:
                    if not samples:
                        last_invalid_reason = (
                            'Preview registration evidence is stale or non-monotonic'
                        )
                elif preview_id == plan_id:
                    last_invalid_reason = (
                        'post-move Preview must be a fresh plan-bound registration'
                    )
                else:
                    try:
                        if (
                            str(getattr(preview, 'candidate_source', '') or '')
                            != str(getattr(plan, 'candidate_source', '') or '')
                            or tuple(getattr(preview, 'candidate_source_lineage', ()) or ())
                            != tuple(getattr(plan, 'candidate_source_lineage', ()) or ())
                        ):
                            return PlanValidationResult(
                                False,
                                'FINAL_REFINE_POST_MOVE_CONFIRM_INVALID',
                                'candidate source lineage changed after corrected pregrasp',
                            )
                        validation = validate_execution_plan(
                            preview,
                            _stamp_seconds(rospy.Time.now()),
                            self._configured_plan_validity(config),
                            enforce_freshness=False,
                        )
                        if not validation.ok:
                            raise ValueError(
                                '%s: %s' % (validation.code, validation.reason)
                            )
                        refinement = validate_final_refinement_execution(
                            plan,
                            preview,
                            config,
                        )
                        if not refinement.ok:
                            raise ValueError(
                                '%s: %s' % (
                                    refinement.code,
                                    refinement.reason,
                                )
                            )
                        _log_support_offset_warning(refinement)
                        residual = float(
                            getattr(preview, 'refinement_translation_m')
                        )
                        if (
                            not math.isfinite(residual)
                            or residual < 0.0
                            or residual > max_residual + 1e-12
                        ):
                            raise ValueError(
                                'registration residual %.6fm exceeds %.6fm'
                                % (residual, max_residual)
                            )
                        try:
                            point = preview.object_geometry.pose_base.position
                            center_xyz = tuple(
                                float(getattr(point, axis))
                                for axis in ('x', 'y', 'z')
                            )
                        except (AttributeError, TypeError, ValueError):
                            raise ValueError(
                                'Preview registration center is unavailable'
                            )
                        if not all(math.isfinite(value) for value in center_xyz):
                            raise ValueError(
                                'Preview registration center is non-finite'
                            )
                        if not within_deadline():
                            break
                        samples.append((stamp_ns, residual, center_xyz))
                        last_stamp_ns = stamp_ns
                        if len(samples) >= required:
                            window = samples[-required:]
                            values = [item[1] for item in window]
                            jitter = max(values) - min(values)
                            centers = [item[2] for item in window]
                            center_jitter = max(
                                math.sqrt(
                                    sum(
                                        (centers[first][axis] - centers[second][axis])
                                        ** 2
                                        for axis in range(3)
                                    )
                                )
                                for first in range(len(centers))
                                for second in range(first + 1, len(centers))
                            ) if len(centers) > 1 else 0.0
                            if (
                                jitter <= max_jitter + 1e-12
                                and center_jitter <= max_jitter + 1e-12
                            ):
                                return PlanValidationResult(
                                    True,
                                    'FINAL_REFINE_POST_MOVE_CONFIRM_OK',
                                    'accepted %d fresh 3D registration frames; '
                                    'residual jitter %.6fm center jitter %.6fm'
                                    % (required, jitter, center_jitter),
                                )
                            last_invalid_reason = (
                                'registration jitter residual=%.6fm center=%.6fm '
                                'exceeds %.6fm'
                                % (jitter, center_jitter, max_jitter)
                            )
                        # ``single_snapshot_direct`` permits only one remote
                        # submission per near-field phase.  Every accepted
                        # sample which does not complete a stable window must
                        # therefore request another phase, including when an
                        # unstable window needs a replacement frame.
                        next_phase = start_confirmation_phase()
                        if not next_phase.ok:
                            return next_phase
                    except (TypeError, ValueError, AttributeError, IndexError) as exc:
                        last_invalid_reason = str(exc)
            remaining = min(deadline - time.monotonic(),
                            ros_deadline_sec - _stamp_seconds(rospy.Time.now()))
            if remaining > 0.0:
                rospy.sleep(min(poll_sec, remaining))
        return PlanValidationResult(
            False,
            'FINAL_REFINE_POST_MOVE_CONFIRM_TIMEOUT',
            'accepted %d/%d fresh 3D registration frames: %s'
            % (len(samples), required, last_invalid_reason),
        )

    def _post_move_confirmation_or_fail(self, plan, gcfg):
        result = self._confirm_final_center_alignment(plan, gcfg)
        if not result.ok:
            self.set_state(
                GraspStages.FAILED,
                '%s: %s' % (result.code, result.reason),
            )
        return result

    def _set_contact_endpoint_precision(self, enabled, gcfg):
        config = gcfg if isinstance(gcfg, dict) else {}
        service_name = str(
            config.get(
                'contact_endpoint_precision_service',
                '/alicia_d_driver_node/set_task_endpoint_precision',
            )
            or '/alicia_d_driver_node/set_task_endpoint_precision'
        ).strip()
        timeout = max(
            0.1,
            self._cfg_float(
                config,
                'contact_endpoint_precision_service_timeout_sec',
                2.0,
            ),
        )
        try:
            proxy_entry = getattr(
                self,
                '_contact_endpoint_precision_proxy',
                None,
            )
            if (
                not isinstance(proxy_entry, tuple)
                or len(proxy_entry) != 2
                or proxy_entry[0] != service_name
            ):
                rospy.wait_for_service(service_name, timeout=timeout)
                proxy_entry = (
                    service_name,
                    rospy.ServiceProxy(service_name, SetBool),
                )
                self._contact_endpoint_precision_proxy = proxy_entry
            response = proxy_entry[1](bool(enabled))
        except Exception as exc:
            self._contact_endpoint_precision_last_error = str(exc)
            rospy.logerr(
                'Contact endpoint precision lease %s failed: %s',
                'acquire' if enabled else 'release',
                exc,
            )
            return False
        success = bool(getattr(response, 'success', False))
        message = str(getattr(response, 'message', '') or '')
        self._contact_endpoint_precision_last_error = message
        if success:
            rospy.loginfo(
                'Contact endpoint precision lease %s: %s',
                'acquired' if enabled else 'released',
                message,
            )
        else:
            rospy.logerr(
                'Contact endpoint precision lease %s rejected: %s',
                'acquire' if enabled else 'release',
                message,
            )
        return success

    @contextmanager
    def _contact_endpoint_precision_scope(self, gcfg, requested):
        acquired = False
        if requested:
            acquired = self._set_contact_endpoint_precision(True, gcfg)
        try:
            yield bool(not requested or acquired)
        finally:
            if acquired and not self._set_contact_endpoint_precision(
                False,
                gcfg,
            ):
                # A finite lease does not clear a latched trim FAULT. Both
                # explicit release and expiry preserve its last composed target.
                # Do not turn a release fault into an actuator stop command.
                rospy.logerr(
                    'Contact endpoint precision lease release failed; '
                    'watchdog expiry does not clear a latched trim FAULT; '
                    'the driver retains its last commanded target in FAULT'
                )

    def _validate_reused_contact_pregrasp(self, plan, pose, gcfg):
        """Reusing a nominal waypoint does not waive measured pregrasp arrival."""
        if not (_plan_phase(plan) == _CONTACT_EXECUTION_PLAN
                and all(self._cfg_bool(gcfg, key, False) for key in (
                    'pregrasp_cartesian_compensation_enabled',
                    'contact_endpoint_precision_enabled', 'measured_endpoint_check_enabled'))):
            return True
        if (getattr(plan, 'model_choice', '') == 'unknown_tabletop'
                and gcfg.get('unknown_approach_held_axes_feedforward_enabled') is True):
            # Same nominal pose is not proof that this joint configuration can
            # perform the held-axis approach. Re-enter the exact same checked
            # nominal route, including any outstanding station retirement.
            service = self._contact_pregrasp_service(plan)
            return self._plan_and_execute_pose(
                GraspStages.MOVE_PREGRASP, 'reused contact pregrasp', pose,
                service, 'reused contact pregrasp', execution_plan=plan,
                gcfg=gcfg, execute_pose=service)
        label = 'reused contact pregrasp'
        self.set_state(GraspStages.MOVE_PREGRASP, label)
        if self._wait_for_motion_settle(label) is False:
            self.set_state(GraspStages.FAILED, 'PREGRASP_FEEDBACK_NOT_SETTLED')
            return False
        if not self._compensate_pregrasp_endpoint(plan, gcfg):
            return False
        stable, _, _ = self._wait_for_measured_endpoint_contract(pose,
            self._cfg_float(gcfg, 'measured_endpoint_position_tolerance_m', .006),
            self._cfg_float(gcfg, 'measured_endpoint_orientation_tolerance_deg', 5.), label)
        recorded = self._record_and_validate_measured_endpoint(pose, plan, gcfg, label, required=True)
        if not stable:
            self.set_state(GraspStages.FAILED, 'PREGRASP_MEASURED_ARRIVAL_NOT_STABLE')
        return bool(stable and recorded)

    def _compensate_pregrasp_endpoint(self, plan, gcfg):
        return self._compensate_fixed_endpoint(plan, gcfg, 0)

    def _compensate_fixed_endpoint(self, plan, gcfg, pose_index):
        """The gateway adjusts commands; the frozen visual plan stays unchanged."""
        try:
            if type(pose_index) is not int or pose_index not in (0, 1, 2):
                raise ValueError('invalid compensation pose index')
            name = '/supervisor/' + ('compensate_pregrasp', 'compensate_approach',
                                    'compensate_grasp_pose')[pose_index]
            rospy.wait_for_service(name, timeout=2.)
            proxy = rospy.ServiceProxy(name, CompensatePregrasp)
            action = lambda: proxy(deepcopy(plan), True)
            if pose_index in (1, 2):
                reference = (0 if pose_index == 1 and gcfg.get(
                    'unknown_approach_held_axes_feedforward_enabled') is True else pose_index)
                action = self._guard_measured_aperture_action(plan, gcfg, reference,
                    'fixed endpoint compensation submission', action)
            validation, response = self._invoke_plan_bound_action(
                plan, gcfg, 'fixed endpoint Cartesian compensation pose %d' % pose_index,
                action)
            if not validation.ok:
                raise ValueError('%s: %s' % (validation.code, validation.reason))
            if not response.success:
                raise ValueError(response.message)
            report = json.loads(response.message)
            if (report.get('code') != 'PREGRASP_MEASURED_CONVERGED'
                    or report.get('plan_id') != plan.plan_id
                    or (pose_index and report.get('fixed_goal_pose_index') != pose_index)
                    or report.get('fixed_goal_pose') != list(pose_values(plan.poses[pose_index]))):
                raise ValueError('gateway did not certify the same frozen endpoint goal')
            self._last_fixed_endpoint_compensation_report = deepcopy(report)
            rospy.loginfo('Measured fixed endpoint compensation completed: %s', response.message)
            return True
        except Exception as exc:
            prefix = 'CONTACT_ENDPOINT_COMPENSATION_FAILED' if pose_index else 'PREGRASP_COMPENSATION_FAILED'
            self.set_state(GraspStages.FAILED, '%s: %s' % (prefix, exc))
            return False

    def _execute_held_axes_approach(self, plan, pose, gcfg):
        """One atomic bounded approach; never recover by another motion policy.

        The gateway plans and certifies its exact joint path before submission,
        keeps Joint2/Joint5 in their current SDK cells, and spends the existing
        pose1 episode only once. Its actual endpoint report does not replace
        this task's independent fresh FK/stability checks.
        """
        label = 'bounded 6D approach'
        self.set_state(GraspStages.APPROACH_TARGET, 'planning ' + label)
        # The gateway captures the visual authority first and then requires a
        # fresh stationary encoder/SDK window. Do not insert an unscoped wait
        # between the previous episode and that capture.
        self._last_fixed_endpoint_compensation_report = None
        self.set_state(GraspStages.APPROACH_TARGET, 'moving ' + label)
        if not self._compensate_fixed_endpoint(plan, gcfg, 1):
            return False
        # This approach uses the 12 mm software arrival gate.
        # A relaxed unknown-object endpoint limit must not skip a still-needed
        # approach merely because its starting pose is within 20 mm.
        position_tolerance = min(.012, max(0.0, self._cfg_float(
            gcfg, 'measured_endpoint_position_tolerance_m', 0.006)))
        report = self._last_fixed_endpoint_compensation_report
        if (not isinstance(report, dict)
                or report.get('execution_policy') != 'held_axes_approach'
                or report.get('approach_convergence_policy') != 'bounded_approach_max_12mm'
                or report.get('position_tolerance_m') != position_tolerance
                or report.get('code') != 'PREGRASP_MEASURED_CONVERGED'
                or report.get('plan_id') != plan.plan_id
                or report.get('fixed_goal_pose_index') != 1
                or report.get('fixed_goal_pose') != list(pose_values(plan.poses[1]))):
            self.set_state(GraspStages.FAILED,
                           'HELD_APPROACH_MEASURED_REPORT_MISMATCH')
            return False
        try:
            with self._following_evidence_lock:
                epoch = self._following_epoch_ns
            description = rospy.get_param('/robot_description', '')
            if (type(epoch) is not int or epoch <= 0
                    or not isinstance(description, str) or not description.strip()
                    or report.get('epoch_ns') != epoch
                    or report.get('model_sha256') != hashlib.sha256(
                        description.encode('utf-8')).hexdigest()
                    or _stamp_nanoseconds(plan.header.stamp) < epoch):
                raise ValueError('epoch/model/plan source mismatch')
            def require_fresh_report():
                now = _stamp_nanoseconds(rospy.Time.now())
                for key in ('sdk_stamp_ns', 'accepted_stamp_ns'):
                    stamp = report.get(key)
                    if (type(stamp) is not int
                            or stamp < max(epoch, _stamp_nanoseconds(plan.header.stamp))
                            or not 0 <= (now-stamp)*1e-9 <= .5):
                        raise ValueError('stale or invalid '+key)
            require_fresh_report()
            validation = self._validate_bound_plan(plan, gcfg)
            if not validation.ok:
                raise ValueError(validation.code+': '+validation.reason)
            with self._following_evidence_lock:
                if self._following_epoch_ns != epoch:
                    raise ValueError('epoch changed during report validation')
            if rospy.get_param('/robot_description', '') != description:
                raise ValueError('model changed during report validation')
            require_fresh_report()
        except Exception as exc:
            self.set_state(GraspStages.FAILED,
                           'HELD_APPROACH_REPORT_AUTHORITY_INVALID: '+str(exc))
            return False
        angle_tolerance = max(0.0, self._cfg_float(
            gcfg, 'measured_endpoint_orientation_tolerance_deg', 5.0))
        stable, _, _ = self._wait_for_measured_endpoint_contract(
            pose, position_tolerance, angle_tolerance, label)
        endpoint_config = dict(gcfg, measured_endpoint_position_tolerance_m=position_tolerance)
        recorded = self._record_and_validate_measured_endpoint(
            pose, plan, endpoint_config, label, required=True)
        with self._following_evidence_lock:
            same_epoch = self._following_epoch_ns == epoch
        if not same_epoch or rospy.get_param('/robot_description', '') != description:
            self.set_state(GraspStages.FAILED, 'HELD_APPROACH_FINAL_CONTEXT_CHANGED')
            return False
        if not stable:
            self.set_state(GraspStages.FAILED,
                           'HELD_APPROACH_MEASURED_ENDPOINT_NOT_STABLE')
        return bool(stable and recorded)

    def _contact_linear_service(self, plan, pose_index, gcfg=None):
        name = '/supervisor/' + {1:'move_contact_approach', 2:'move_contact_grasp_pose'}[pose_index]
        def move(pose, execute):
            if pose_values(pose.pose) != pose_values(plan.poses[pose_index]):
                raise ValueError('CONTACT_LINEAR_GOAL_MISMATCH')
            rospy.wait_for_service(name, timeout=2.)
            proxy = rospy.ServiceProxy(name, CompensatePregrasp)
            action = lambda: proxy(deepcopy(plan), execute)
            if execute:
                action = self._guard_measured_aperture_action(plan, gcfg or {},
                    pose_index-1, 'contact descent after service discovery', action)
            return action()
        return move

    def _contact_pregrasp_service(self, plan):
        """Full frozen-plan nominal move; local endpoint correction stays separate."""
        name = '/supervisor/move_contact_pregrasp'
        def move(pose, execute):
            if pose_values(pose.pose) != pose_values(plan.poses[0]):
                return SetTargetPoseResponse(False, 'CONTACT_PREGRASP_GOAL_MISMATCH')
            try:
                rospy.wait_for_service(name, timeout=2.)
                response = rospy.ServiceProxy(name, CompensatePregrasp)(deepcopy(plan), execute)
                if not response.success:
                    return response
                report = json.loads(response.message)
                no_motion = (execute and report.get('code') == 'CONTACT_PREGRASP_ALREADY_SATISFIED'
                    and report.get('current_joint_start_verified') is True
                    and report.get('no_motion_submitted') is True
                    and report.get('execution_submitted') is False)
                if (report.get('execution_policy') != 'frozen_contact_held_approach_pregrasp_start'
                        or report.get('plan_id') != plan.plan_id
                        or report.get('plan_source_ns') != _stamp_nanoseconds(plan.header.stamp)
                        or report.get('fixed_goal_pose') != list(pose_values(plan.poses[0]))
                        or (not no_motion and report.get('code') != ('CONTACT_PREGRASP_EXECUTED' if execute
                                                 else 'CONTACT_PREGRASP_CHECKED_ONLY'))
                        or report.get('endpoint_confirmation_required') is not True
                        or (execute and not no_motion and report.get('complete_execution_path_checked') is not True)):
                    raise ValueError('CONTACT_PREGRASP_REPORT_MISMATCH')
                return response
            except Exception as exc:
                return SetTargetPoseResponse(False, 'CONTACT_PREGRASP_SERVICE_FAILED: '+str(exc))
        return move

    def _contact_lift_service(self, plan):
        name = '/supervisor/move_contact_lift'
        def move(pose, execute):
            if pose_values(pose.pose) != pose_values(plan.poses[3]):
                raise ValueError('LIFT_COMPENSATION_GOAL_MISMATCH')
            rospy.wait_for_service(name, timeout=2.)
            return rospy.ServiceProxy(name, CompensatePregrasp)(deepcopy(plan), execute)
        return move

    def _wrap_pose_submission_executor(self, stage, plan, gcfg, executor):
        """Mode wrappers bind handoff to the final selected strict service."""
        return executor

    def _plan_and_execute_pose(
        self,
        stage,
        label,
        pose,
        move_pose,
        settle_reason,
        execution_plan_id=None,
        execution_plan=None,
        gcfg=None,
        execute_pose=None,
        allow_post_failure_observation_validation=False,
    ):
        bound_plan = execution_plan
        if bound_plan is None and execution_plan_id is not None:
            with self._grasp6d_plan_guard():
                frozen = getattr(self, '_bound_execution_plan', None)
                frozen_id = str(
                    getattr(self, '_bound_execution_plan_id', '') or ''
                )
                if frozen is not None and strict_plan_id_equal(
                    frozen_id, execution_plan_id
                ):
                    bound_plan = deepcopy(frozen)
        if bound_plan is not None:
            validation = self._validate_bound_plan(bound_plan, gcfg or {})
            if not validation.ok:
                self.set_state(
                    GraspStages.FAILED,
                    '%s: %s before planning %s'
                    % (validation.code, validation.reason, label),
                )
                return False
        elif execution_plan_id is not None:
            frozen = getattr(self, '_bound_execution_plan', None)
            code = (
                'EXECUTION_PLAN_NOT_FROZEN'
                if frozen is None
                else 'EXECUTION_PLAN_MISMATCH'
            )
            self.set_state(
                GraspStages.FAILED,
                '%s: no matching frozen execution authority before planning %s'
                % (code, label),
            )
            return False
        strict_rich_plan = (
            bound_plan is not None or execution_plan_id is not None
        )
        recoverable_observation_execution = (
            bool(allow_post_failure_observation_validation)
            and bound_plan is not None
            and _plan_phase(bound_plan) == _FAR_FIELD_OBSERVATION_PLAN
        )
        if recoverable_observation_execution:
            # This marker is consumed only if the following live
            # camera-to-target range check asks for another physical motion.
            # A successful new observation execution supersedes any older
            # failure marker for the same task.
            self._last_observation_execution_failure = None
        selected_contact_pregrasp = False
        if (bound_plan is not None and _plan_phase(bound_plan) == _CONTACT_EXECUTION_PLAN
                and stage == GraspStages.MOVE_PREGRASP
                and getattr(bound_plan, 'model_choice', '') == 'unknown_tabletop'):
            held_approach = (gcfg or {}).get('unknown_approach_held_axes_feedforward_enabled', False)
            if type(held_approach) is not bool:
                self.set_state(GraspStages.FAILED, 'HELD_PREGRASP_CONFIG_INVALID')
                return False
            if held_approach:
                if pose_values(pose.pose) != pose_values(bound_plan.poses[0]):
                    self.set_state(GraspStages.FAILED, 'CONTACT_PREGRASP_GOAL_MISMATCH')
                    return False
                # The existing plan-bound submission still retires the prior
                # observation station. The service re-solves from fresh state
                # and never falls through to pose-only IK or a previous path.
                move_pose = execute_pose = self._contact_pregrasp_service(bound_plan)
                selected_contact_pregrasp = True
        if (
            strict_rich_plan
            and self._position_only_execute_globally_enabled()
        ):
            self.set_state(
                GraspStages.FAILED,
                'POSITION_ONLY_FALLBACK_FORBIDDEN: rich 6D planning requires '
                '/robot/position_only_execute_enabled=false',
            )
            return False
        if stage == GraspStages.LIFT_OBJECT:
            lift_compensation = (gcfg or {}).get('unknown_lift_cartesian_compensation_enabled', False)
            if type(lift_compensation) is not bool:
                self.set_state(GraspStages.FAILED, 'LIFT_COMPENSATION_CONFIG_INVALID')
                return False
            if lift_compensation:
                if (bound_plan is None or _plan_phase(bound_plan) != _CONTACT_EXECUTION_PLAN
                        or getattr(bound_plan, 'model_choice', '') != 'unknown_tabletop'
                        or label != 'linear 6D lift'
                        or pose_values(pose.pose) != pose_values(bound_plan.poses[3])):
                    self.set_state(GraspStages.FAILED, 'LIFT_COMPENSATION_GOAL_MISMATCH')
                    return False
                # An opted-in lift rejection is terminal. Never silently use
                # the original measured-start path that unwinds the SDK bias.
                move_pose = execute_pose = self._contact_lift_service(bound_plan)
        use_contact_compensation = (
            bound_plan is not None and _plan_phase(bound_plan) == _CONTACT_EXECUTION_PLAN
            and stage == GraspStages.APPROACH_TARGET
            and getattr(bound_plan, 'model_choice', '') == 'unknown_tabletop'
            and (gcfg or {}).get('unknown_contact_cartesian_compensation_enabled') is True
            and all(self._cfg_bool(gcfg or {}, key, False) for key in
                    ('measured_endpoint_check_enabled', 'contact_endpoint_precision_enabled'))
        )
        if use_contact_compensation:
            index = {'linear 6D approach':1, 'linear 6D grasp pose':2}.get(label)
            if index is None or pose_values(pose.pose) != pose_values(bound_plan.poses[index]):
                self.set_state(GraspStages.FAILED, 'CONTACT_COMPENSATION_GOAL_MISMATCH')
                return False
            if index == 1:
                held_approach = (gcfg or {}).get(
                    'unknown_approach_held_axes_feedforward_enabled', False)
                if type(held_approach) is not bool:
                    self.set_state(GraspStages.FAILED, 'HELD_APPROACH_CONFIG_INVALID')
                    return False
                if held_approach:
                    # This atomic service plans, proves and executes one bounded
                    # joint path. It is not a cached Cartesian request and must
                    # never pass through the generic failed-motion recovery or
                    # the second endpoint-compensation episode below.
                    return self._execute_held_axes_approach(bound_plan, pose, gcfg or {})
            move_pose = execute_pose = self._contact_linear_service(bound_plan, index, gcfg or {})
        self.set_state(stage, 'planning ' + label)
        resp = move_pose(pose, False)
        if not resp.success:
            self.set_state(GraspStages.FAILED, '%s planning failed: %s' % (label, resp.message))
            return False
        if (
            is_position_only_fallback_message(getattr(resp, 'message', ''))
            and not self._position_only_execute_allowed(
                strict_rich_plan=strict_rich_plan
            )
        ):
            self.set_state(
                GraspStages.FAILED,
                position_only_rejection_message(label, getattr(resp, 'message', '')),
            )
            return False
        if (
            is_orientation_fallback_message(getattr(resp, 'message', ''))
            and not self._orientation_fallback_execute_allowed(
                strict_rich_plan=strict_rich_plan
            )
        ):
            self.set_state(
                GraspStages.FAILED,
                orientation_fallback_rejection_message(label, getattr(resp, 'message', '')),
            )
            return False
        if strict_rich_plan and not callable(execute_pose):
            self.set_state(
                GraspStages.FAILED,
                'STRICT_CACHED_EXECUTOR_UNAVAILABLE: %s cannot use the planning '
                'service or generic move_to_pose as an execution fallback' % label,
            )
            return False
        execute_pose = self._wrap_pose_submission_executor(
            stage, bound_plan, gcfg or {}, execute_pose or move_pose)
        contact_phase = (
            bound_plan is not None
            and _plan_phase(bound_plan) == _CONTACT_EXECUTION_PLAN
        )
        precision_requested = (
            contact_phase
            and self._cfg_bool(
                gcfg or {},
                'measured_endpoint_check_enabled',
                False,
            )
            and self._cfg_bool(
                gcfg or {},
                'contact_endpoint_precision_enabled',
                False,
            )
        )
        # Endpoint acceptance applies to lift as well, but the contact trim
        # lease and recovery path are only authorized before gripper closure.
        # A failed lift must not initiate another physical correction episode.
        contact_correction_allowed = (
            precision_requested
            and stage in (GraspStages.MOVE_PREGRASP, GraspStages.APPROACH_TARGET)
        )
        software_pregrasp = (
            precision_requested and stage == GraspStages.MOVE_PREGRASP
            and self._cfg_bool(gcfg or {}, 'pregrasp_cartesian_compensation_enabled', False)
        )
        if software_pregrasp and pose_values(pose.pose) != pose_values(bound_plan.poses[0]):
            self.set_state(GraspStages.FAILED, 'PREGRASP_COMPENSATION_GOAL_MISMATCH')
            return False
        software_contact = (
            precision_requested and stage == GraspStages.APPROACH_TARGET
            and getattr(bound_plan, 'model_choice', '') == 'unknown_tabletop'
            and (gcfg or {}).get('unknown_contact_cartesian_compensation_enabled') is True
        )
        contact_pose_index = None
        if software_contact:
            contact_pose_index = {'linear 6D approach': 1, 'linear 6D grasp pose': 2}.get(label)
            if (contact_pose_index is None
                    or pose_values(pose.pose) != pose_values(bound_plan.poses[contact_pose_index])):
                self.set_state(GraspStages.FAILED, 'CONTACT_COMPENSATION_GOAL_MISMATCH')
                return False
        self.set_state(stage, 'moving ' + label)
        if bound_plan is not None:
            action = lambda: execute_pose(pose, True)
            if (stage == GraspStages.APPROACH_TARGET
                    and _plan_phase(bound_plan) == _CONTACT_EXECUTION_PLAN
                    and getattr(bound_plan, 'model_choice', '') == 'unknown_tabletop'):
                matches = [index for index in (1, 2)
                    if pose_values(pose.pose) == pose_values(bound_plan.poses[index])]
                if len(matches) != 1:
                    self.set_state(GraspStages.FAILED, 'MEASURED_APERTURE_SUBMISSION_GOAL_INVALID')
                    return False
                action = self._guard_measured_aperture_action(bound_plan, gcfg or {},
                    matches[0]-1, 'contact descent submission: '+label, action)
            validation, resp = self._invoke_plan_bound_action(
                bound_plan,
                gcfg or {},
                label,
                action,
            )
            if not validation.ok:
                self.set_state(
                    GraspStages.FAILED,
                    '%s: %s before moving %s'
                    % (validation.code, validation.reason, label),
                )
                return False
        else:
            resp = execute_pose(pose, True)
        recoverable_contact_execution = False
        if not resp.success:
            response_message = str(getattr(resp, 'message', '') or '')
            if selected_contact_pregrasp:
                self.set_state(GraspStages.FAILED, '%s failed: %s' % (label, response_message))
                return False
            may_validate_actual_observation = (
                recoverable_observation_execution
                and is_observation_contract_recoverable_execution_failure(
                    response_message
                )
            )
            recoverable_contact_execution = (
                contact_correction_allowed
                and is_contact_endpoint_recoverable_execution_failure(
                    response_message
                )
            )
            if (
                not may_validate_actual_observation
                and not recoverable_contact_execution
            ):
                self.set_state(
                    GraspStages.FAILED,
                    '%s failed: %s' % (label, response_message),
                )
                return False
            if may_validate_actual_observation:
                rospy.logwarn(
                    '%s controller reported failure after strict submission; '
                    'waiting for motion settle before the unchanged live '
                    'observation-range contract decides acceptance: %s',
                    label,
                    response_message,
                )
                self._last_observation_execution_failure = {
                    'plan_id': str(getattr(bound_plan, 'plan_id', '') or ''),
                    'stage_label': str(label),
                    'message': response_message,
                }
            if recoverable_contact_execution:
                rospy.logwarn(
                    '%s controller reported failure after cached contact '
                    'submission; using the configured endpoint correction '
                    'and requiring the unchanged measured FK contract: %s',
                    label,
                    response_message,
                )
                self._last_contact_execution_failure = {
                    'plan_id': str(getattr(bound_plan, 'plan_id', '') or ''),
                    'stage_label': str(label),
                    'message': response_message,
                }
        # Acquire precision only after the trajectory controller has finished
        # and is holding one stable target. This prevents the lease from
        # following intermediate trajectory setpoints or ordinary GUI motion.
        with self._contact_endpoint_precision_scope(
            gcfg or {},
            contact_correction_allowed and not (software_pregrasp or software_contact),
        ) as precision_ready:
            if not precision_ready:
                self.set_state(
                    GraspStages.FAILED,
                    'CONTACT_ENDPOINT_PRECISION_UNAVAILABLE: %s cannot '
                    'acquire the task-scoped driver lease: %s'
                    % (
                        label,
                        getattr(
                            self,
                            '_contact_endpoint_precision_last_error',
                            'unknown service failure',
                        ),
                    ),
                )
                return False
            settled = self._wait_for_motion_settle(settle_reason)
            if settled is False:
                self.set_state(
                    GraspStages.FAILED,
                    '%s feedback did not settle; refusing to overlap the next motion' % label,
                )
                return False
            if software_pregrasp and not self._compensate_pregrasp_endpoint(bound_plan, gcfg or {}):
                return False
            if software_contact and not self._compensate_fixed_endpoint(
                    bound_plan, gcfg or {}, contact_pose_index):
                return False
            if (
                strict_rich_plan
                and self._cfg_bool(
                    gcfg or {},
                    'measured_endpoint_check_enabled',
                    False,
                )
            ):
                if precision_requested:
                    position_tolerance = max(
                        0.0,
                        self._cfg_float(
                            gcfg or {},
                            'measured_endpoint_position_tolerance_m',
                            0.006,
                        ),
                    )
                    orientation_tolerance_deg = max(
                        0.0,
                        self._cfg_float(
                            gcfg or {},
                            'measured_endpoint_orientation_tolerance_deg',
                            5.0,
                        ),
                    )
                    endpoint_stable, _position_error, _orientation_error = (
                        self._wait_for_measured_endpoint_contract(
                            pose,
                            position_tolerance,
                            orientation_tolerance_deg,
                            label,
                        )
                    )
                    endpoint_recorded = (
                        self._record_and_validate_measured_endpoint(
                            pose,
                            bound_plan,
                            gcfg or {},
                            label,
                            required=True,
                        )
                    )
                    if not endpoint_stable:
                        if endpoint_recorded:
                            self.set_state(
                                GraspStages.FAILED,
                                'MEASURED_ENDPOINT_STABILITY_TIMEOUT: %s did '
                                'not remain inside the contact endpoint '
                                'contract for consecutive live samples'
                                % label,
                            )
                        return False
                    if not endpoint_recorded:
                        return False
                    if recoverable_contact_execution:
                        rospy.loginfo(
                            '%s cached contact execution failure recovered '
                            'only after the measured FK endpoint contract '
                            'passed',
                            label,
                        )
                elif not self._record_and_validate_measured_endpoint(
                    pose,
                    bound_plan,
                    gcfg or {},
                    label,
                    required=contact_phase,
                ):
                    return False
        return True

    def _visual_retarget_6d_poses(self, reference_obj, poses, gcfg, stage_label, required=False):
        """Legacy entry point retained as a drift guard; never translate rich poses."""
        if not bool(gcfg.get('visual_retarget_enabled', False)):
            return [deepcopy(pose) for pose in poses], reference_obj
        if reference_obj is None or not bool(getattr(reference_obj, 'detected', False)):
            message = 'visual retarget unavailable: no object locked with the 6D plan'
            if required:
                self.set_state(GraspStages.FAILED, message)
                return None
            rospy.logwarn('%s', message)
            return [deepcopy(pose) for pose in poses], reference_obj

        live_obj = self._wait_for_stable_visual_target(reference_obj, gcfg, stage_label)
        if live_obj is None:
            message = 'target not visible/stable after %s; keeping last trusted 6D pose' % stage_label
            if required:
                self.set_state(GraspStages.FAILED, message)
                return None
            rospy.logwarn('%s', message)
            return [deepcopy(pose) for pose in poses], reference_obj

        delta = self._object_delta_xyz(reference_obj, live_obj)
        distance = math.sqrt(sum(float(value) ** 2 for value in delta))
        max_drift = self._configured_target_max_drift(gcfg)
        if distance > max_drift:
            self.set_state(
                GraspStages.FAILED,
                (
                    'TARGET_DRIFT after %s: target shifted %.3fm > %.3fm; '
                    'generate a new rich plan'
                ) % (stage_label, distance, max_drift),
            )
            return None

        rospy.loginfo(
            'Grasp rich-plan drift guard after %s: delta=(%.3f, %.3f, %.3f)m norm=%.3fm retarget=0',
            stage_label,
            float(delta[0]),
            float(delta[1]),
            float(delta[2]),
            distance,
        )
        self.set_state(
            GraspStages.APPROACH_TARGET,
            'rich-plan target stable after %s; drift %.1f mm; retarget disabled'
            % (stage_label, distance * 1000.0),
        )
        return [deepcopy(pose) for pose in poses], reference_obj

    def _wait_for_stable_visual_target(self, reference_obj, gcfg, stage_label):
        timeout = max(0.0, self._cfg_float(gcfg, 'visual_retarget_timeout_sec', 1.2))
        sample_period = max(0.02, self._cfg_float(gcfg, 'visual_retarget_sample_sec', 0.05))
        required = max(1, int(gcfg.get('visual_retarget_required_samples', 3)))
        max_jitter = max(0.0, self._cfg_float(gcfg, 'visual_retarget_max_jitter_m', 0.012))
        raw_max_age = max(0.0, self._cfg_float(gcfg, 'visual_retarget_raw_max_age_sec', 0.30))
        min_confidence = max(
            0.0,
            min(1.0, self._cfg_float(gcfg, 'visual_retarget_min_object_confidence', 0.35)),
        )
        samples = []
        last_token = None
        start = time.monotonic()

        while self.active and time.monotonic() - start < timeout and not rospy.is_shutdown():
            obj = getattr(self, 'latest_visual_obj', None)
            obj_time = getattr(self, 'latest_visual_obj_time', None)
            if obj is None or obj_time is None:
                obj = getattr(self, 'latest_obj', None)
                obj_time = getattr(self, 'latest_obj_time', None)
            token = self._time_token(obj_time)
            if (
                obj is not None
                and bool(getattr(obj, 'detected', False))
                and float(getattr(obj, 'confidence', 1.0) or 0.0) >= min_confidence
                and token is not None
                and token != last_token
                and self._raw_detection_is_fresh(raw_max_age)
                and self._same_target_geometry(reference_obj, obj, gcfg)
            ):
                last_token = token
                xyz = self._object_xyz(obj)
                if xyz is not None:
                    samples.append((xyz, deepcopy(obj)))
                    samples = samples[-required:]
                    if len(samples) >= required:
                        center = tuple(
                            sorted(float(item[0][axis]) for item in samples)[len(samples) // 2]
                            for axis in range(3)
                        )
                        spread = max(
                            math.sqrt(sum((float(item[0][axis]) - center[axis]) ** 2 for axis in range(3)))
                            for item in samples
                        )
                        if spread <= max_jitter:
                            result = samples[-1][1]
                            point = result.pose_base.pose.position
                            point.x, point.y, point.z = center
                            rospy.loginfo(
                                (
                                    'Grasp live target after %s: xyz=(%.3f, %.3f, %.3f) '
                                    'samples=%d spread=%.3fm confidence=%.3f'
                                ),
                                stage_label,
                                center[0],
                                center[1],
                                center[2],
                                len(samples),
                                spread,
                                float(getattr(result, 'confidence', 1.0) or 0.0),
                            )
                            return result
                        samples = samples[-max(1, required - 1):]
            rospy.sleep(sample_period)
        return None

    def _raw_detection_is_fresh(self, max_age_sec):
        if not bool(getattr(self, 'latest_raw_detection', False)):
            return False
        stamp = getattr(self, 'latest_raw_detection_time', None)
        if stamp is None:
            return False
        if max_age_sec <= 0.0:
            return True
        try:
            return (rospy.Time.now() - stamp).to_sec() <= max_age_sec
        except Exception:
            return False

    @staticmethod
    def _time_token(stamp):
        if stamp is None:
            return None
        try:
            return float(stamp.to_sec())
        except Exception:
            return id(stamp)

    def _same_target_geometry(self, first, second, gcfg):
        bound = getattr(self, '_bound_execution_plan', None)
        if bound is not None:
            return self._observed_target_matches_plan(bound, second, gcfg)
        first_xyz, second_xyz = self._object_xyz(first), self._object_xyz(second)
        if first_xyz is None or second_xyz is None:
            return False
        try:
            if (not first.detected or not second.detected
                    or not first.pose_base.header.frame_id
                    or first.pose_base.header.frame_id != second.pose_base.header.frame_id
                    or _stamp_nanoseconds(self._object_source_stamp(first)) <= 0
                    or _stamp_nanoseconds(self._object_source_stamp(second)) <= 0):
                return False
        except AttributeError:
            return False
        threshold = self._target_association_threshold(gcfg)
        return (threshold is not None
                and all(math.isfinite(v) for v in first_xyz + second_xyz)
                and self._object_distance(first, second) <= threshold)

    def _target_association_threshold(self, gcfg):
        value = (gcfg or {}).get(
            'target_instance_association_threshold_m',
            getattr(self, 'target_instance_association_threshold_m', 0.08),
        )
        if isinstance(value, bool):
            return None
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
        return value if math.isfinite(value) and value > 0.0 else None

    def _observed_target_matches_plan(self, plan, observed, gcfg, after_lift=False):
        """Associate raw RGB-D observations with a bound opaque geometric track.

        ObjectPose has no identity field. Its timestamp, base-frame position,
        and bounded distance provide association; remote ObjectGeometry can
        explicitly invalidate the track even when two components are nearby.
        Labels and preview plans supply no association authority.
        """
        try:
            track = _plan_target_track_id(plan)
            if not bool(getattr(observed, 'detected', False)):
                return False
            source_ns = _stamp_nanoseconds(self._object_source_stamp(observed))
            pose_ns = _stamp_nanoseconds(observed.pose_base.header.stamp)
            if (source_ns <= 0 or pose_ns != source_ns
                    or observed.pose_base.header.frame_id != plan.header.frame_id):
                return False
            center = self._plan_geometry_center_xyz(plan)
            xyz = self._object_xyz(observed)
            threshold = self._target_association_threshold(gcfg)
            if center is None or xyz is None or threshold is None:
                return False
            if not all(math.isfinite(v) for v in xyz):
                return False
            geometry = getattr(self, 'latest_target_geometry', None)
            geometry_ns = _stamp_nanoseconds(getattr(getattr(geometry, 'header', None), 'stamp', None))
            if geometry is not None:
                validity = self._configured_target_observation_validity(gcfg)
                # Single-snapshot phases cache measured geometry through motion.
                # Its source must cover this plan; live ObjectPose freshness is
                # checked by the caller independently of the cached measurement.
                if (not bool(getattr(geometry, 'valid', False))
                        or geometry.header.frame_id != plan.header.frame_id
                        or geometry_ns <= 0
                        or geometry_ns < _stamp_nanoseconds(plan.header.stamp)
                        or (geometry_ns - source_ns) * 1e-9 > validity
                        or validate_track_id(getattr(geometry, 'target_track_id', None)) != track):
                    return False
                gp = geometry.pose_base.position
                geometry_xyz = (float(gp.x), float(gp.y), float(gp.z))
                if (not all(math.isfinite(value) for value in geometry_xyz)
                        or math.sqrt(sum((xyz[i] - geometry_xyz[i]) ** 2 for i in range(3))) > threshold):
                    return False
            distance = math.sqrt(sum((xyz[i] - center[i]) ** 2 for i in range(3)))
            if after_lift:
                # Both a still-on-table contradiction and expected lifted
                # geometry must be observable without assigning a new label.
                grasp, lift = plan.poses[2].position, plan.poses[3].position
                lifted_center = tuple(center[i] + getattr(lift, axis) - getattr(grasp, axis)
                                      for i, axis in enumerate(('x', 'y', 'z')))
                distance = min(distance, math.sqrt(sum((xyz[i] - lifted_center[i]) ** 2 for i in range(3))))
            return distance <= threshold
        except (TypeError, ValueError, AttributeError, IndexError, OverflowError):
            return False

    @staticmethod
    def _object_xyz(obj):
        try:
            p = obj.pose_base.pose.position
            return float(p.x), float(p.y), float(p.z)
        except Exception:
            return None

    @staticmethod
    def _object_bbox_edge_clearance_px(obj, image_width, image_height):
        width = int(image_width)
        height = int(image_height)
        x = int(getattr(obj, 'bbox_x'))
        y = int(getattr(obj, 'bbox_y'))
        bbox_width = int(getattr(obj, 'bbox_width'))
        bbox_height = int(getattr(obj, 'bbox_height'))
        if width <= 0 or height <= 0:
            raise ValueError('camera image dimensions must be positive')
        if bbox_width <= 0 or bbox_height <= 0:
            raise ValueError('target bounding box must be positive')
        right = width - (x + bbox_width)
        bottom = height - (y + bbox_height)
        return min(x, y, right, bottom)

    def _object_bbox_clipped_at_image_edge(self, obj, gcfg):
        try:
            camera_cfg = rospy.get_param('/camera', {})
            edge_margin_px = max(
                0,
                int(
                    gcfg.get(
                        'final_visual_refine_center_fallback_edge_margin_px',
                        4,
                    )
                ),
            )
            edge_clearance_px = self._object_bbox_edge_clearance_px(
                obj,
                camera_cfg.get('width', 640),
                camera_cfg.get('height', 480),
            )
        except Exception:
            return False, None, None
        return (
            edge_clearance_px < edge_margin_px,
            edge_clearance_px,
            edge_margin_px,
        )

    def _object_delta_xyz(self, first, second):
        a = self._object_xyz(first)
        b = self._object_xyz(second)
        if a is None or b is None:
            return 0.0, 0.0, 0.0
        return tuple(float(b[index]) - float(a[index]) for index in range(3))

    @staticmethod
    def _translate_pose(pose, delta_xyz):
        shifted = deepcopy(pose)
        shifted.pose.position.x += float(delta_xyz[0])
        shifted.pose.position.y += float(delta_xyz[1])
        shifted.pose.position.z += float(delta_xyz[2])
        return shifted

    def _configured_plan_validity(self, gcfg):
        if isinstance(gcfg, dict) and 'plan_validity_sec' in gcfg:
            return max(0.0, self._cfg_float(gcfg, 'plan_validity_sec', 2.0))
        try:
            default = rospy.get_param('/grasp_6d/plan_validity_sec', 2.0)
        except Exception:
            default = 2.0
        return max(0.0, float(default))

    def _configured_target_max_drift(self, gcfg):
        if isinstance(gcfg, dict) and 'target_max_drift_m' in gcfg:
            return max(0.0, self._cfg_float(gcfg, 'target_max_drift_m', 0.02))
        try:
            default = rospy.get_param('/grasp_6d/target_max_drift_m', 0.02)
        except Exception:
            default = 0.02
        return max(0.0, float(default))

    def _configured_target_observation_validity(self, gcfg):
        if isinstance(gcfg, dict) and 'target_observation_validity_sec' in gcfg:
            return max(
                0.0,
                self._cfg_float(
                    gcfg, 'target_observation_validity_sec', 3.0
                ),
            )
        try:
            default = rospy.get_param(
                '/grasp_6d/target_observation_validity_sec', 3.0
            )
        except Exception:
            default = 3.0
        return max(0.0, float(default))

    def _copy_requested_grasp6d_plan(self, plan_id, gcfg=None):
        requested_id = plan_id if isinstance(plan_id, str) else ''
        if not requested_id:
            return (
                PlanValidationResult(
                    False,
                    'PLAN_ID_MISSING',
                    '6D execution requires a non-empty plan_id',
                ),
                None,
            )
        with self._grasp6d_plan_guard():
            current = getattr(self, 'latest_grasp6d_plan', None)
            self._seed_grasp6d_watermark_locked(current)
            if current is None:
                return (
                    PlanValidationResult(
                        False,
                        'PLAN_MISSING',
                        'no current rich plan',
                    ),
                    None,
                )
            if self._grasp6d_watermark_tombstoned:
                return (
                    PlanValidationResult(
                        False,
                        'PLAN_REPLAYED',
                        'current rich plan source timestamp is tombstoned',
                    ),
                    None,
                )
            current_id = getattr(current, 'plan_id', None)
            if not strict_plan_id_equal(current_id, requested_id):
                return (
                    PlanValidationResult(
                        False,
                        'PLAN_ID_MISMATCH',
                        (
                            'requested plan_id %s is not current rich plan %s'
                            % (requested_id, str(current_id or ''))
                        ),
                    ),
                    None,
                )
            now_sec = _stamp_seconds(rospy.Time.now())
            validity_sec = self._configured_plan_validity(gcfg or {})
            if not self._near_field_replan_required_enabled(gcfg or {}):
                superseded = self._preview_supersedes_execution_locked(
                    requested_id,
                    now_sec,
                    validity_sec,
                )
                if superseded is not None:
                    return superseded, None
            copied = deepcopy(current)
            validation = validate_execution_plan(
                copied,
                now_sec,
                validity_sec,
            )
            if not validation.ok:
                self._clear_grasp6d_authority(
                    expected_plan_id=requested_id
                )
                return validation, None
        drift = self._bound_target_drift_result(copied, gcfg or {})
        if not drift.ok:
            return drift, None
        return validation, copied

    def _preview_supersedes_execution_locked(
        self,
        execution_plan_id,
        now_sec,
        validity_sec,
    ):
        preview = getattr(self, 'latest_grasp6d_preview_plan', None)
        if preview is None:
            return None
        preview_validation = validate_execution_plan(
            preview,
            now_sec,
            validity_sec,
        )
        if not preview_validation.ok:
            return None
        preview_id = str(getattr(preview, 'plan_id', '') or '')
        execution_id = str(execution_plan_id or '')
        if (
            not preview_id
            or not execution_id
            or strict_plan_id_equal(preview_id, execution_id)
        ):
            return None
        current = getattr(self, 'latest_grasp6d_plan', None)
        execution_stamp_ns = _stamp_nanoseconds(
            getattr(getattr(current, 'header', None), 'stamp', None)
        )
        preview_stamp_ns = _stamp_nanoseconds(
            getattr(getattr(preview, 'header', None), 'stamp', None)
        )
        if (
            execution_stamp_ns <= 0
            or preview_stamp_ns <= 0
            or preview_stamp_ns < execution_stamp_ns
        ):
            return None
        return PlanValidationResult(
            False,
            'PLAN_SUPERSEDED_BY_PREVIEW',
            (
                'Preview rich plan %s is newer than Execution %s; wait for '
                'execution plan sync before starting'
            )
            % (preview_id, execution_id),
        )

    def _near_field_replan_required_enabled(self, gcfg):
        return (
            self._cfg_bool(gcfg, 'near_field_replan_enabled', False)
            and self._cfg_bool(gcfg, 'near_field_replan_required', True)
        )

    def validate_plan_id_for_execution(self, plan_id, gcfg=None):
        requested_id = plan_id if isinstance(plan_id, str) else ''
        with self._grasp6d_plan_guard():
            current = getattr(self, 'latest_grasp6d_plan', None)
            self._seed_grasp6d_watermark_locked(current)
            if current is None:
                return PlanValidationResult(False, 'PLAN_MISSING', 'no current rich plan')
            if self._grasp6d_watermark_tombstoned:
                return PlanValidationResult(
                    False,
                    'PLAN_REPLAYED',
                    'current rich plan source timestamp is tombstoned',
                )
            current_id = getattr(current, 'plan_id', None)
            if not strict_plan_id_equal(current_id, requested_id):
                return PlanValidationResult(
                    False,
                    'PLAN_REPLACED',
                    'current rich plan id no longer matches execution copy',
            )
            now_sec = _stamp_seconds(rospy.Time.now())
            validity_sec = self._configured_plan_validity(gcfg or {})
            if not self._near_field_replan_required_enabled(gcfg or {}):
                superseded = self._preview_supersedes_execution_locked(
                    requested_id,
                    now_sec,
                    validity_sec,
                )
                if superseded is not None:
                    return superseded
            copied = deepcopy(current)
            result = validate_execution_plan(
                copied,
                now_sec,
                validity_sec,
                enforce_freshness=False,
            )
            if not result.ok:
                self._clear_grasp6d_authority(expected_plan_id=requested_id)
            return result

    def _direct_contact_budget_bindings(self):
        return authority_bindings(rospy.get_param('/grasp_mode/selection', {}),
            self._following_epoch_ns, 0, rospy.get_param('/robot_description', ''),
            rospy.get_param('/grasp', {}))

    def _start_direct_contact_budget(self, plan, gcfg):
        """Called only under the real start/plan locks before active becomes true."""
        self._direct_contact_started_budget = None
        selection = rospy.get_param('/grasp_mode/selection', {})
        if (getattr(plan, 'model_choice', '') != 'unknown_tabletop'
                or _plan_phase(plan) != _CONTACT_EXECUTION_PLAN
                or selection.get('mode') != 'unknown'
                or selection.get('strategy') not in ('direct', 'observe_return')):
            return
        self._direct_contact_started_budget = StartedDirectContactTaskBudget(
            bindings=self._direct_contact_budget_bindings(),
            stamp_ns=rospy.Time.now().to_nsec(), monotonic_now=time.monotonic(),
            budget_sec=gcfg.get('unknown_observe_return_session_timeout_sec'))

    def _validate_bound_plan_locked(self, plan, gcfg):
        budget = getattr(self, '_direct_contact_started_budget', None)
        if budget is not None:
            try:
                budget.validate(bindings=self._direct_contact_budget_bindings(),
                    now_ns=rospy.Time.now().to_nsec(), monotonic_now=time.monotonic(),
                    manual=rospy.get_param('/gui/joint_direct_mode', False))
            except (AttributeError, KeyError, TypeError, ValueError) as exc:
                budget.revoke()
                return PlanValidationResult(False, 'DIRECT_CONTACT_TASK_REVOKED', str(exc))
        if rospy.get_param('/gui/joint_direct_mode', False) is True:
            return PlanValidationResult(False, 'MANUAL_CONTROL_ACTIVE', 'joint sliders own motion')
        if not bool(getattr(self, 'active', False)):
            return PlanValidationResult(
                False,
                'EXECUTION_CANCELLED',
                'grasp execution was stopped',
            )
        if bool(getattr(self, '_execution_authority_revoked', False)):
            return PlanValidationResult(
                False,
                'EXECUTION_AUTHORITY_REVOKED',
                'frozen execution authority was revoked by a hard safety event',
            )
        frozen = getattr(self, '_bound_execution_plan', None)
        frozen_id = str(getattr(self, '_bound_execution_plan_id', '') or '')
        frozen_digest = str(
            getattr(self, '_bound_execution_plan_digest', '') or ''
        )
        if frozen is None or not frozen_id or not frozen_digest:
            return PlanValidationResult(
                False,
                'EXECUTION_PLAN_NOT_FROZEN',
                'no immutable execution plan is bound to this execution',
            )
        supplied_id = str(getattr(plan, 'plan_id', '') or '')
        if not strict_plan_id_equal(supplied_id, frozen_id):
            return PlanValidationResult(
                False,
                'EXECUTION_PLAN_MISMATCH',
                'supplied execution plan does not match the frozen plan_id',
            )
        for candidate in (plan, frozen):
            integrity = validate_execution_plan(
                candidate,
                _stamp_seconds(rospy.Time.now()),
                self._configured_plan_validity(gcfg),
                enforce_freshness=False,
            )
            if not integrity.ok:
                self._execution_authority_revoked = True
                return integrity
        try:
            supplied_digest = self._execution_plan_digest(plan)
            current_frozen_digest = self._execution_plan_digest(frozen)
        except Exception as exc:
            self._execution_authority_revoked = True
            return PlanValidationResult(
                False,
                'EXECUTION_PLAN_INTEGRITY_CHANGED',
                str(exc),
            )
        if (
            supplied_digest != frozen_digest
            or current_frozen_digest != frozen_digest
        ):
            self._execution_authority_revoked = True
            return PlanValidationResult(
                False,
                'EXECUTION_PLAN_INTEGRITY_CHANGED',
                'execution plan content no longer matches its frozen digest',
            )
        try:
            required = gcfg.get('unknown_require_measured_bilateral_contact', False)
            current = rospy.get_param('/grasp/unknown_require_measured_bilateral_contact', False)
            if type(required) is not bool or type(current) is not bool:
                raise ValueError('CONTACT_EVIDENCE_POLICY_INVALID')
            if required != current:
                raise ValueError('CONTACT_EVIDENCE_POLICY_CHANGED')
            contact_evidence = decode_contact_evidence(frozen)
            if required and contact_evidence and contact_evidence['schema_version'] == 3:
                raise ValueError('MEASURED_BILATERAL_CONTACT_REQUIRED')
        except (ValueError, TypeError, KeyError) as exc:
            return PlanValidationResult(False, 'CONTACT_EVIDENCE_POLICY_REJECTED', str(exc))
        height_validation, height_report = validate_contact_height_registration_margin(
            frozen, gcfg,
            rospy.get_param('/grasp_6d/remote/gripper_geometry', {}))
        if height_report:
            self._last_contact_height_margin_report = deepcopy(height_report)
        if not height_validation.ok:
            return height_validation
        return self._bound_target_drift_result(frozen, gcfg)

    def _validate_bound_plan(self, plan, gcfg):
        with self._grasp6d_plan_guard():
            return self._validate_bound_plan_locked(plan, gcfg)

    def _invoke_plan_bound_action(self, plan, gcfg, stage_label, action):
        """Validate and commit one synchronous physical action atomically.

        The service call is the physical commit boundary. Holding the same
        RLock as rich-plan callbacks makes the action/replacement order equal
        to their lock-acquisition order. Planning and settling stay outside.
        """
        del stage_label
        with self._grasp6d_plan_guard():
            validation = self._validate_bound_plan_locked(plan, gcfg or {})
            if not validation.ok:
                return validation, None
            try:
                return validation, action()
            except _MeasuredApertureRejected as exc:
                return PlanValidationResult(False,
                    exc.report.get('code', 'MEASURED_APERTURE_EVIDENCE_INVALID'),
                    exc.report.get('reason', 'measured aperture rejected')), None

    def _plan_geometry_center_xyz(self, plan):
        try:
            point = plan.object_geometry.pose_base.position
            values = (float(point.x), float(point.y), float(point.z))
        except Exception:
            return None
        return values if all(math.isfinite(value) for value in values) else None

    @staticmethod
    def _bound_object_pose_from_plan(plan):
        geometry = deepcopy(plan.object_geometry)
        reference = ObjectPose()
        reference.header = deepcopy(plan.header)
        reference.detected = bool(geometry.valid)
        reference.label = str(geometry.label or '')
        reference.confidence = 1.0
        reference.pose_base.header = deepcopy(plan.header)
        reference.pose_base.pose = deepcopy(geometry.pose_base)
        return reference

    def _target_drift_result(
        self,
        plan,
        gcfg,
        clear_authority_on_fail=True,
    ):
        def fail(code, reason):
            if clear_authority_on_fail:
                self._clear_grasp6d_authority(
                    expected_plan_id=str(getattr(plan, 'plan_id', '') or '')
                )
            return PlanValidationResult(False, code, reason)

        latest_obj = getattr(self, 'latest_obj', None)
        if latest_obj is None:
            if self._target_occlusion_allowed_locked():
                return PlanValidationResult(True)
            return fail('TARGET_LOST', 'live target observation is missing')
        if not bool(getattr(latest_obj, 'detected', False)):
            if self._target_occlusion_allowed_locked():
                return PlanValidationResult(True)
            return fail('TARGET_LOST', 'live target is not detected')
        observation_time = getattr(self, 'latest_obj_time', None)
        if observation_time is None:
            if self._target_occlusion_allowed_locked():
                return PlanValidationResult(True)
            return fail(
                'TARGET_STALE',
                'live target observation timestamp is missing',
            )
        observation_age = (
            _stamp_seconds(rospy.Time.now())
            - _stamp_seconds(observation_time)
        )
        observation_validity = self._configured_target_observation_validity(
            gcfg
        )
        if (
            not math.isfinite(observation_age)
            or observation_age < 0.0
            or observation_age > observation_validity
        ):
            if self._target_occlusion_allowed_locked():
                return PlanValidationResult(True)
            if not self._bound_observation_age_allowed(plan, gcfg, observation_age):
                return fail(
                    'TARGET_STALE',
                    'live target observation age %.3fs is outside [0, %.3f]s'
                    % (observation_age, observation_validity),
                )
        if not self._observed_target_matches_plan(plan, latest_obj, gcfg):
            return fail(
                'TARGET_GEOMETRY_TRACK_INVALID',
                'live target is not associated with the bound geometric track',
            )
        plan_center = self._plan_geometry_center_xyz(plan)
        live_center = self._object_xyz(latest_obj)
        if plan_center is None or live_center is None:
            return fail(
                'OBB_INVALID',
                'plan or live target center is unavailable',
            )
        drift = math.sqrt(
            sum(
                (float(live_center[index]) - float(plan_center[index])) ** 2
                for index in range(3)
            )
        )
        maximum = self._configured_target_max_drift(gcfg)
        if drift > maximum:
            if self._target_occlusion_allowed_locked():
                clipped, clearance_px, margin_px = (
                    self._object_bbox_clipped_at_image_edge(
                        latest_obj,
                        gcfg,
                    )
                )
                if clipped:
                    rospy.logwarn_throttle(
                        1.0,
                        (
                            'Ignoring %.3fm live target-centre drift from a '
                            'close-range bbox with %dpx edge clearance below '
                            '%dpx; preserving the frozen contact plan without '
                            'retargeting'
                        ),
                        drift,
                        clearance_px,
                        margin_px,
                    )
                    return PlanValidationResult(True)
            return fail(
                'TARGET_DRIFT',
                'live target drift %.3fm exceeds %.3fm' % (drift, maximum),
            )
        return PlanValidationResult(True)

    def _bound_observation_age_allowed(self, plan, gcfg, observation_age):
        """Default deny; an explicit observation motion lease may specialize age.

        Even when specialized, the caller continues the original identity,
        explicit geometry and centre-drift checks below the age gate.
        """
        return False

    def _bound_target_drift_result(self, plan, gcfg):
        return self._target_drift_result(
            plan,
            gcfg,
            clear_authority_on_fail=True,
        )

    def _post_lift_visual_verification_result(
        self,
        plan,
        gcfg,
        minimum_source_stamp_ns,
    ):
        enabled = gcfg.get('post_lift_visual_verification_enabled', False)
        if type(enabled) is not bool:
            return PlanValidationResult(
                False,
                'POST_LIFT_VISUAL_CONFIG_INVALID',
                'post-lift visual verification flag must be boolean',
            )
        if not enabled:
            return PlanValidationResult(True, 'NOT_APPLICABLE', '')
        timeout = max(
            0.0,
            self._cfg_float(
                gcfg,
                'post_lift_visual_verification_timeout_sec',
                3.0,
            ),
        )
        poll_sec = max(
            0.02,
            self._cfg_float(
                gcfg,
                'post_lift_visual_verification_poll_sec',
                0.05,
            ),
        )
        minimum_fraction = self._cfg_float(
            gcfg,
            'post_lift_visual_minimum_lift_fraction',
            0.5,
        )
        height_tolerance = self._cfg_float(
            gcfg,
            'post_lift_visual_height_tolerance_m',
            0.005,
        )
        maximum_planar_drift = self._cfg_float(
            gcfg,
            'post_lift_visual_max_planar_drift_m',
            0.040,
        )
        started = time.monotonic()
        while (
            self.active
            and not rospy.is_shutdown()
            and time.monotonic() - started <= timeout
        ):
            with self._grasp6d_plan_guard():
                observed = deepcopy(
                    getattr(self, 'latest_visual_obj', None)
                )
            source_stamp = self._object_source_stamp(observed)
            source_stamp_ns = _stamp_nanoseconds(source_stamp)
            if (
                observed is not None
                and bool(getattr(observed, 'detected', False))
                and source_stamp_ns > int(minimum_source_stamp_ns)
                and self._observed_target_matches_plan(plan, observed, gcfg, after_lift=True)
            ):
                center = self._object_xyz(observed)
                if center is not None:
                    result = evaluate_post_lift_tabletop_observation(
                        plan,
                        center,
                        minimum_fraction,
                        height_tolerance,
                        maximum_planar_drift,
                    )
                    if not result.ok:
                        return result
                    rospy.loginfo(
                        'Post-lift visual observation has no stationary-table '
                        'contradiction: %s',
                        result.reason,
                    )
                    return result
            rospy.sleep(poll_sec)
        return PlanValidationResult(
            False,
            'POST_LIFT_VISUAL_UNAVAILABLE',
            'motion sequence finished but physical grasp remains unverified: no fresh observation associated with the bound geometric track was visible after lift',
        )

    def _target_occlusion_allowed_locked(self):
        if not bool(getattr(self, 'active', False)):
            return False
        if getattr(self, '_bound_execution_plan', None) is None:
            return False
        if not bool(getattr(self, '_bound_target_occlusion_allowed', False)):
            return False
        if bool(getattr(self, '_execution_authority_revoked', False)):
            return False
        latest_obj = getattr(self, 'latest_obj', None)
        return latest_obj is not None and bool(getattr(latest_obj, 'detected', False))

    def _fresh_grasp6d_plan(self, gcfg):
        with self._grasp6d_plan_guard():
            current = getattr(self, 'latest_grasp6d_plan', None)
            plan = deepcopy(current) if current is not None else None
        result = validate_execution_plan(
            plan,
            _stamp_seconds(rospy.Time.now()),
            self._configured_plan_validity(gcfg),
        )
        if not result.ok:
            if plan is not None:
                self._clear_grasp6d_authority(
                    expected_plan_id=str(getattr(plan, 'plan_id', '') or '')
                )
            rospy.logwarn('Rejected rich 6D plan %s: %s', result.code, result.reason)
            return None
        drift = self._bound_target_drift_result(plan, gcfg)
        if not drift.ok:
            self._clear_grasp6d_authority(expected_plan_id=plan.plan_id)
            rospy.logwarn('Rejected rich 6D plan %s: %s', drift.code, drift.reason)
            return None
        return plan

    def _execution_checkpoint(self, plan, gcfg, stage_label):
        validation = self._validate_bound_plan(plan, gcfg)
        if not validation.ok:
            stage = (
                GraspStages.IDLE
                if validation.code == 'EXECUTION_CANCELLED'
                else GraspStages.FAILED
            )
            self.set_state(
                stage,
                '%s: %s before %s'
                % (validation.code, validation.reason, stage_label),
            )
            return False
        return True

    def _mujoco_config_for_plan(self, plan, config):
        return config

    def _simulate_grasp6d_plan_if_required(self, gcfg, gripper_cfg, plan):
        twin_cfg = rospy.get_param('/mujoco_digital_twin', {})
        if not isinstance(twin_cfg, dict):
            self.set_state(
                GraspStages.FAILED,
                'MUJOCO_GATE_CONFIG_INVALID: /mujoco_digital_twin must be a mapping',
            )
            return False
        for key in ('enabled', 'execution_gate_enabled'):
            value = twin_cfg.get(key)
            if type(value) is not bool or value is not True:
                self.set_state(
                    GraspStages.FAILED,
                    (
                        'MUJOCO_GATE_CONFIG_INVALID: '
                        '/mujoco_digital_twin/%s must be the boolean true'
                    )
                    % key,
                )
                return False

        self.set_state(GraspStages.PLAN_PREGRASP, 'MuJoCo digital twin checking 6D plan')
        raw_audit_path = twin_cfg.get(
            'audit_output_path', _MUJOCO_AUDIT_DEFAULT_PATH
        )
        planning_audit_path = rospy.get_param(
            '/grasp_6d/remote/gate_audit_output_path',
            '',
        )
        try:
            audit_path, _planning_audit_path = (
                validate_distinct_audit_output_paths(
                    raw_audit_path,
                    planning_audit_path,
                )
            )
        except AuditPathConflictError as exc:
            self.set_state(
                GraspStages.FAILED,
                'MUJOCO_AUDIT_PATH_CONFLICT: %s' % exc,
            )
            return False
        except (TypeError, ValueError, OSError) as exc:
            self.set_state(
                GraspStages.FAILED,
                'MUJOCO_AUDIT_PATH_INVALID: %s' % exc,
            )
            return False
        audit = _new_mujoco_execution_audit(plan)
        require_lift = mujoco_lift_gate_enabled(plan, twin_cfg)
        audit['lift_gate_enabled'] = require_lift

        def finish(ok, code, reason, score=None, stage=GraspStages.FAILED):
            try:
                reference = _finalize_mujoco_execution_audit(
                    audit,
                    audit_path,
                    ok,
                    code,
                    reason,
                    score=score,
                )
            except Exception as audit_error:
                message = (
                    '%s: %s; MUJOCO_AUDIT_WRITE_FAILED: %s audit_path=%s'
                    % (
                        _bounded_status_code(code),
                        _bounded_status_reason(reason),
                        _bounded_status_reason(audit_error),
                        _bounded_text(str(audit_path), 256),
                    )
                )
                # A passing simulation cannot become motion authority unless
                # its exact request/response association is durably recorded.
                self.set_state(
                    GraspStages.FAILED if ok else stage,
                    message,
                )
                return False

            reference_text = _mujoco_audit_reference_text(reference)
            if ok:
                message = ('MuJoCo simulation passed score=%.3f; %s'
                           % (float(score), reference_text))
                if code == 'MUJOCO_LIFT_DIAGNOSTIC_ONLY':
                    message = '%s: %s; raw_score=%.3f; %s' % (
                        code, reason, float(score), reference_text)
                self.set_state(GraspStages.PLAN_PREGRASP, message)
                return True
            self.set_state(
                stage,
                '%s: %s; %s'
                % (_bounded_status_code(code), _bounded_status_reason(reason), reference_text),
            )
            return False

        require_object = bool(twin_cfg.get('require_object_pose', True))
        object_pose = self._bound_object_pose_from_plan(plan)
        if require_object and (object_pose is None or not bool(getattr(object_pose, 'detected', False))):
            return finish(
                False,
                'OBB_INVALID',
                'MuJoCo simulation blocked: rich plan has no valid object geometry',
            )

        if not bool(twin_cfg.get('send_joint_state_in_request', False)):
            return finish(
                False,
                'WSL_UNAVAILABLE',
                'WSL_UNAVAILABLE: strict MuJoCo gate requires current joint state in every request',
            )
        joint_state = deepcopy(getattr(self, 'latest_joint_state', None))
        if joint_state is None:
            return finish(
                False,
                'WSL_UNAVAILABLE',
                'WSL_UNAVAILABLE: no /joint_states for strict MuJoCo request payload',
            )
        joint_names = list(getattr(joint_state, 'name', ()) or ())
        joint_positions = list(getattr(joint_state, 'position', ()) or ())

        try:
            payload = build_mujoco_payload(
                plan,
                joint_names,
                joint_positions,
                bind_simulated_fixed_close(plan,
                    self._mujoco_config_for_plan(plan, twin_cfg), gripper_cfg),
            )
            _record_mujoco_payload(audit, payload)
            self._simulated_fixed_close_contract = (str(plan.plan_id),
                fixed_close_contract(plan, gripper_cfg))
        except Exception as exc:
            audit['payload']['build_error'] = _exception_audit_record(exc)
            return finish(
                False,
                'WSL_UNAVAILABLE',
                'invalid MuJoCo request payload: %s' % exc,
            )

        request_plan_id = str(getattr(plan, 'plan_id', '') or '')
        payload_plan_id = payload.get('plan_id') if isinstance(payload, dict) else None
        if not strict_plan_id_equal(payload_plan_id, request_plan_id):
            return finish(
                False,
                'PLAN_ID_MISMATCH',
                'MuJoCo payload plan_id does not exactly match the bound rich plan',
            )

        response = None
        request_error = None
        try:
            client = MujocoDigitalTwinClient(
                twin_cfg.get('server_url', 'http://172.23.132.97:8000'),
                timeout_sec=self._cfg_float(twin_cfg, 'timeout_sec', 20.0),
            )
            response = client.simulate_grasp(payload)
        except Exception as exc:
            request_error = exc
            audit['response']['network_error'] = _exception_audit_record(exc)
        else:
            _record_mujoco_response(audit, response)

        post_network = self._validate_bound_plan(plan, gcfg)
        audit['authority_after_network'] = _validation_audit_record(post_network)
        if not post_network.ok:
            stage = (
                GraspStages.IDLE
                if post_network.code == 'EXECUTION_CANCELLED'
                else GraspStages.FAILED
            )
            return finish(
                False,
                post_network.code,
                '%s after MuJoCo network return' % post_network.reason,
                stage=stage,
            )

        if request_error is not None:
            return finish(
                False,
                'WSL_UNAVAILABLE',
                'MuJoCo simulation request failed: %s' % request_error,
            )

        if audit['response'].get('strict_json_serializable') is not True:
            gate = PlanValidationResult(
                False,
                'WSL_UNAVAILABLE',
                'MuJoCo response must be fully strict-JSON serializable',
            )
            audit['gate_validation'] = _validation_audit_record(gate)
            return finish(
                False,
                gate.code,
                gate.reason,
            )

        try:
            gate = validate_mujoco_gate_response(
                response,
                request_plan_id,
                twin_cfg.get('min_score', 80),
                expected_candidate_source=plan.candidate_source,
                expected_candidate_source_lineage=(
                    plan.candidate_source_lineage
                ),
                require_lift_success=require_lift,
            )
        except Exception as exc:
            gate = PlanValidationResult(
                False,
                'WSL_UNAVAILABLE',
                'MuJoCo response validation failed: %s' % exc,
            )
        audit['gate_validation'] = _validation_audit_record(gate)
        if not gate.ok:
            return finish(
                False,
                gate.code,
                gate.reason,
                score=getattr(gate, 'score', None),
            )
        return finish(
            True,
            gate.code or 'MUJOCO_GATE_PASSED',
            gate.reason or 'MuJoCo response exactly matched the bound rich plan and all gates passed',
            score=gate.score,
        )

    @staticmethod
    def _pose_array_item_as_stamped(plan, index):
        pose = PoseStamped()
        pose.header = plan.header
        pose.pose = deepcopy(plan.poses[index])
        return pose

    def _current_tool_pose_base(self):
        tf_buffer = getattr(self, 'tf_buffer', None)
        if tf_buffer is None:
            return None
        base_frame = str(rospy.get_param('/handeye/base_frame', 'base_link'))
        tool_frame = str(rospy.get_param('/handeye/parent_frame', 'tool0'))
        timeout = float(rospy.get_param('/handeye/tf_timeout_sec', 0.2))
        try:
            transform = tf_buffer.lookup_transform(
                base_frame,
                tool_frame,
                rospy.Time(0),
                rospy.Duration(timeout),
            )
        except Exception as exc:
            rospy.logwarn_throttle(2.0, 'Grasp tool TF lookup failed: %s', exc)
            return None
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def _current_camera_pose_base(self):
        tf_buffer = getattr(self, 'tf_buffer', None)
        if tf_buffer is None:
            return None
        base_frame = str(rospy.get_param('/handeye/base_frame', 'base_link'))
        camera_frame = str(
            rospy.get_param(
                '/handeye/camera_frame',
                rospy.get_param('/handeye/child_frame', 'camera_link'),
            )
        )
        timeout = float(rospy.get_param('/handeye/tf_timeout_sec', 0.2))
        try:
            transform = tf_buffer.lookup_transform(
                base_frame,
                camera_frame,
                rospy.Time(0),
                rospy.Duration(timeout),
            )
        except Exception as exc:
            rospy.logwarn_throttle(
                2.0,
                'Grasp camera TF lookup failed: %s',
                exc,
            )
            return None
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def _observation_camera_target_range_result(
        self,
        plan,
        gcfg,
        target_xyz=None,
        observed_target=None,
    ):
        if gcfg.get('observation_acceptance_policy') == 'rgbd_working_volume_v1':
            # The frozen OBB is model evidence; the current ObjectPose supplies
            # image identity and measured target quality, never a fabricated box.
            self._last_observation_camera_range_evidence = None
            with self._grasp6d_plan_guard():
                obj = deepcopy(observed_target if observed_target is not None
                               else getattr(self, 'latest_obj', None))
                frozen = deepcopy(plan)
            if obj is None or not bool(getattr(obj, 'detected', False)):
                return PlanValidationResult(False, 'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                    'a measured target image is required for RGB-D working-volume acceptance')
            source_stamp = self._object_source_stamp(obj)
            source_ns = _stamp_nanoseconds(source_stamp)
            age = _stamp_seconds(rospy.Time.now()) - _stamp_seconds(source_stamp)
            validity = self._configured_target_observation_validity(gcfg)
            if source_ns <= 0 or not math.isfinite(age) or not 0. <= age <= validity:
                return PlanValidationResult(False, 'OBSERVATION_CAMERA_RANGE_STALE',
                    'RGB-D working-volume acceptance requires a fresh source image')
            if not self._observed_target_matches_plan(frozen, obj, gcfg):
                return PlanValidationResult(False, 'OBSERVATION_CAMERA_TARGET_CHANGED',
                    'source image target is not associated with the frozen observation track')
            try:
                confidence = float(getattr(obj, 'confidence', float('nan')))
                threshold = self._cfg_float(gcfg, 'min_object_confidence', .50)
                if not math.isfinite(confidence) or not math.isfinite(threshold) or confidence < threshold:
                    raise ValueError('source image target confidence is insufficient')
                target = self._object_xyz(obj)
                center = self._plan_geometry_center_xyz(frozen)
                if (target is None or center is None
                        or not all(math.isfinite(value) for value in target + center)):
                    raise ValueError('measured target or frozen OBB center is unavailable')
                drift = math.hypot(*(target[i] - center[i] for i in range(3)))
                maximum_drift = self._configured_target_max_drift(gcfg)
                if not math.isfinite(maximum_drift) or drift > maximum_drift:
                    return PlanValidationResult(False, 'TARGET_DRIFT',
                        'live target drift %.3fm exceeds %.3fm' % (drift, maximum_drift))
                camera_cfg = rospy.get_param('/camera', {})
                base = str(rospy.get_param('/handeye/base_frame', 'base_link'))
                camera = str(rospy.get_param('/handeye/camera_frame',
                    rospy.get_param('/handeye/child_frame', 'camera_link')))
                if (not base or not camera or base == camera
                        or camera_cfg.get('frame_id') != camera
                        or rospy.get_param('/perception/projection_frame_convention',
                                           'ros_camera_link') != 'ros_camera_link'):
                    raise ValueError('RGB-D projection and handeye camera frames are inconsistent')
                validate_plan_header_binding(frozen, base_frame=base)
                geometry_pose, geometry_size, _ = validate_rich_geometry(frozen.object_geometry)
                if abs(math.hypot(*geometry_pose[3:]) - 1.) > 1e-6:
                    raise ValueError('frozen OBB quaternion is not unit finite')
                geometry_rotation = quaternion_matrix(geometry_pose[3:])[:3, :3]
                corners = observation_obb_corners(geometry_pose[:3], geometry_rotation, geometry_size)
                intrinsics = [camera_cfg[name] for name in ('fx', 'fy', 'cx', 'cy')]
                limits = effective_observation_view_limits(
                    read_observation_view_parameters(rospy.get_param))
                timeout = float(rospy.get_param('/handeye/tf_timeout_sec', .2))
                if not math.isfinite(timeout) or timeout <= 0.:
                    raise ValueError('camera TF timeout must be finite and positive')
                buffer = getattr(self, 'tf_buffer', None)
                if buffer is None:
                    raise ValueError('source-image camera transform is unavailable')
                # Never substitute latest TF (Time(0)) or stamp it as the image.
                transform = buffer.lookup_transform(base, camera, source_stamp, rospy.Duration(timeout))
                returned_ns = _stamp_nanoseconds(transform.header.stamp)
                quantization_ns = int(math.ceil(float(np.spacing(source_stamp.to_sec())) * 1e9 * .5)) + 1
                if transform.header.frame_id != base or transform.child_frame_id != camera:
                    raise ValueError('source-image camera transform frame mismatch')
                rotation = transform.transform.rotation
                translation = transform.transform.translation
                quaternion = np.asarray([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
                if (not np.all(np.isfinite(quaternion))
                        or abs(float(np.linalg.norm(quaternion)) - 1.) > 1e-6):
                    raise ValueError('source-image camera transform quaternion is not unit finite')
                matrix = quaternion_matrix(quaternion)
                matrix[:3, 3] = [translation.x, translation.y, translation.z]
                evidence = validate_observation_working_volume(corners, matrix, intrinsics,
                    camera_cfg['width'], camera_cfg['height'], source_stamp_ns=source_ns,
                    camera_transform_stamp_ns=returned_ns,
                    camera_transform_stamp_tolerance_ns=quantization_ns, **limits)
                evidence.update(image_source_stamp_ns=source_ns, plan_id=frozen.plan_id,
                    frozen_geometry_source_stamp_ns=_stamp_nanoseconds(frozen.object_geometry.header.stamp),
                    camera_intrinsics_source=camera_cfg.get('intrinsics_source', 'configured_camera_parameters'),
                    camera_intrinsics=list(intrinsics), camera_position_m=matrix[:3, 3].tolist(),
                    target_position_m=list(target), measured_target_drift_m=drift,
                    camera_transform_query_stamp_ns=source_ns)
                self._last_observation_camera_range_evidence = evidence
                return PlanValidationResult(True, reason=(
                    'frozen OBB optical depths [%.4f, %.4f]m and image margin %.1fpx '
                    'fit RGB-D working volume; information quality remains independently required') % (
                    evidence['minimum_depth_m'], evidence['maximum_depth_m'],
                    evidence['minimum_image_edge_distance_px']))
            except ObservationWorkingVolumeError as exc:
                self._last_observation_camera_range_evidence = deepcopy(exc.audit)
                return PlanValidationResult(False, 'OBSERVATION_CAMERA_WORKING_VOLUME_INVALID', str(exc))
            except Exception as exc:
                return PlanValidationResult(False, 'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                    'source-image working-volume evidence unavailable: %s' % exc)
        if not self._cfg_bool(
            gcfg,
            'observation_camera_target_range_check_enabled',
            False,
        ):
            return PlanValidationResult(True)
        minimum = self._cfg_float(
            gcfg,
            'observation_camera_target_min_distance_m',
            0.180,
        )
        maximum = self._cfg_float(
            gcfg,
            'observation_camera_target_max_distance_m',
            0.220,
        )
        if (
            not math.isfinite(minimum)
            or not math.isfinite(maximum)
            or minimum <= 0.0
            or maximum < minimum
        ):
            return PlanValidationResult(
                False,
                'OBSERVATION_CAMERA_RANGE_CONFIG_INVALID',
                'camera-to-target observation range must be finite, positive, '
                'and ordered',
            )
        camera_pose = self._current_camera_pose_base()
        target = (
            self._plan_geometry_center_xyz(plan)
            if target_xyz is None
            else tuple(float(value) for value in target_xyz)
        )
        if camera_pose is None or target is None:
            return PlanValidationResult(
                False,
                'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                'current base-to-camera TF or fresh target centre is unavailable',
            )
        camera = self._pose_position_xyz(camera_pose)
        distance = math.sqrt(
            sum(
                (float(camera[index]) - float(target[index])) ** 2
                for index in range(3)
            )
        )
        if not math.isfinite(distance):
            return PlanValidationResult(
                False,
                'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                'current camera-to-target distance is not finite',
            )
        self._last_observation_camera_range_evidence = {
            'camera_position_m': [float(value) for value in camera],
            'target_position_m': [float(value) for value in target],
            'distance_m': float(distance),
        }
        if distance < minimum or distance > maximum:
            return PlanValidationResult(
                False,
                'OBSERVATION_CAMERA_TARGET_OUT_OF_RANGE',
                (
                    'fresh camera-to-target distance %.4fm is outside the '
                    'inclusive observation interval [%.4f, %.4f]m'
                )
                % (distance, minimum, maximum),
            )
        rospy.loginfo(
            (
                'Fresh camera observation accepted: camera-to-target '
                'distance=%.4fm inside [%.4f, %.4f]m'
            ),
            distance,
            minimum,
            maximum,
        )
        return PlanValidationResult(
            True,
            reason='camera-to-target distance %.4fm is inside observation range'
            % distance,
        )

    def _current_observation_view_reusable(self, plan, gcfg):
        if gcfg.get('observation_acceptance_policy') == 'rgbd_working_volume_v1':
            result = self._observation_camera_target_range_result(plan, gcfg)
            if not result.ok:
                rospy.loginfo('Reached observation view cannot be reused: %s: %s', result.code, result.reason)
            return bool(result.ok)
        if not self._cfg_bool(
            gcfg,
            'observation_camera_target_range_check_enabled',
            False,
        ):
            return True
        with self._grasp6d_plan_guard():
            obj = deepcopy(getattr(self, 'latest_obj', None))
        if obj is None or not bool(getattr(obj, 'detected', False)):
            return False
        target = self._object_xyz(obj)
        if target is None:
            return False
        result = self._observation_camera_target_range_result(
            plan,
            gcfg,
            target_xyz=target,
        )
        if not result.ok:
            rospy.loginfo(
                'Reached observation pose is not reusable: %s: %s',
                result.code,
                result.reason,
            )
        return bool(result.ok)

    def _wait_for_fresh_observation_camera_target_range(
        self,
        plan,
        gcfg,
        minimum_stamp_ns,
    ):
        """Validate the reached camera view before requesting contact plans."""

        working_volume = gcfg.get('observation_acceptance_policy') == 'rgbd_working_volume_v1'
        if not working_volume and not self._cfg_bool(
            gcfg,
            'observation_camera_target_range_check_enabled',
            False,
        ):
            return PlanValidationResult(True)
        timeout = max(
            0.0,
            self._configured_target_observation_validity(gcfg),
        )
        poll_sec = max(
            0.02,
            self._cfg_float(gcfg, 'near_field_replan_poll_sec', 0.05),
        )
        last_result = PlanValidationResult(
            False,
            'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
            'waiting for a target observation captured after reaching the camera view',
        )
        start = time.monotonic()
        while (
            self.active
            and not rospy.is_shutdown()
            and time.monotonic() - start <= timeout
        ):
            with self._grasp6d_plan_guard():
                obj = deepcopy(getattr(self, 'latest_obj', None))
                stamp = deepcopy(getattr(self, 'latest_obj_time', None))
            if obj is None or not bool(getattr(obj, 'detected', False)):
                last_result = PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                    'fresh target is not detected at the reached camera view',
                )
                rospy.sleep(poll_sec)
                continue
            stamp_ns = _stamp_nanoseconds(stamp)
            if stamp_ns < int(minimum_stamp_ns):
                last_result = PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_RANGE_OLD',
                    'target observation predates the reached camera view',
                )
                rospy.sleep(poll_sec)
                continue
            source_stamp = self._object_source_stamp(obj)
            source_stamp_ns = _stamp_nanoseconds(source_stamp)
            if source_stamp_ns < int(minimum_stamp_ns):
                last_result = PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_SOURCE_OLD',
                    'target image timestamp predates the reached camera view',
                )
                rospy.sleep(poll_sec)
                continue
            age = (
                _stamp_seconds(rospy.Time.now())
                - _stamp_seconds(source_stamp)
            )
            if (
                not math.isfinite(age)
                or age < 0.0
                or age > timeout
            ):
                last_result = PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_RANGE_STALE',
                    'target observation age %.3fs is outside [0, %.3f]s'
                    % (age, timeout),
                )
                rospy.sleep(poll_sec)
                continue
            if not self._observed_target_matches_plan(plan, obj, gcfg):
                return PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_TARGET_CHANGED',
                    'fresh target is not associated with the frozen observation track',
                )
            target = self._object_xyz(obj)
            if target is None or not all(
                math.isfinite(value) for value in target
            ):
                return PlanValidationResult(
                    False,
                    'OBSERVATION_CAMERA_RANGE_UNAVAILABLE',
                    'fresh target centre is unavailable at the reached camera view',
                )
            plan_center = self._plan_geometry_center_xyz(plan)
            if plan_center is None:
                return PlanValidationResult(
                    False,
                    'OBB_INVALID',
                    'frozen observation target centre is unavailable',
                )
            drift_m = math.sqrt(
                sum(
                    (float(target[index]) - float(plan_center[index])) ** 2
                    for index in range(3)
                )
            )
            maximum_drift_m = self._configured_target_max_drift(gcfg)
            if drift_m > maximum_drift_m:
                return PlanValidationResult(
                    False,
                    'TARGET_DRIFT',
                    'live target drift %.3fm exceeds %.3fm'
                    % (drift_m, maximum_drift_m),
                )
            result = self._observation_camera_target_range_result(
                plan,
                gcfg,
                target_xyz=target,
                **({'observed_target': obj} if working_volume else {}),
            )
            evidence = getattr(
                self,
                '_last_observation_camera_range_evidence',
                None,
            )
            if isinstance(evidence, dict):
                evidence['source_stamp_ns'] = int(source_stamp_ns if working_volume else stamp_ns)
                # Preserve the existing envelope stamp and expose the actual
                # RGB-D source separately for diagnostic sampling markers.
                evidence['observation_stamp_ns'] = int(stamp_ns)
                evidence['image_source_stamp_ns'] = int(source_stamp_ns)
            return result
        return PlanValidationResult(
            False,
            'OBSERVATION_CAMERA_RANGE_TIMEOUT',
            'no fresh post-arrival target observation within %.3fs; last=%s: %s'
            % (timeout, last_result.code, last_result.reason),
        )

    def _bound_observation_camera_distance(self, plan, gcfg):
        """Recover the selected range from immutable observation geometry.

        The planner can select any distance in the original band. Its nominal
        configuration is a preference, not the selected pose's range. Read the
        same source-time tool-to-camera transform used to construct that pose;
        neither live target drift nor current base-to-camera TF changes it.
        """
        limits = []
        for key, default in (
            ('observation_camera_target_min_distance_m', .180),
            ('observation_camera_target_nominal_distance_m', .200),
            ('observation_camera_target_max_distance_m', .220),
        ):
            raw = gcfg.get(key, default)
            if isinstance(raw, bool):
                raise ValueError('observation distance configuration cannot be boolean')
            value = float(raw)
            if not math.isfinite(value) or value <= 0.:
                raise ValueError('observation distance configuration must be finite and positive')
            limits.append(value)
        minimum, nominal, maximum = limits
        if not minimum <= nominal <= maximum:
            raise ValueError('observation distance configuration must be ordered')
        with self._grasp6d_plan_guard():
            validation = self._validate_bound_plan_locked(plan, gcfg)
            if not validation.ok:
                raise ValueError('%s: %s' % (validation.code, validation.reason))
            frozen = deepcopy(self._bound_execution_plan)
            digest = self._bound_execution_plan_digest
        if _plan_phase(frozen) != _FAR_FIELD_OBSERVATION_PLAN:
            raise ValueError('selected camera distance requires a frozen observation plan')
        base = str(rospy.get_param('/handeye/base_frame', 'base_link'))
        tool = str(rospy.get_param('/handeye/parent_frame', 'tool0'))
        camera = str(rospy.get_param('/handeye/camera_frame',
            rospy.get_param('/handeye/child_frame', 'camera_link')))
        if (not base or tool != 'tool0' or not camera or camera in (base, tool)
                or frozen.header.frame_id != base
                or frozen.object_geometry.header.frame_id != base):
            raise ValueError('frozen observation and handeye frames are inconsistent')
        source_ns = _stamp_nanoseconds(frozen.header.stamp)
        if source_ns <= 0 or source_ns > _stamp_nanoseconds(rospy.Time.now()):
            raise ValueError('frozen observation source is missing or future')
        timeout = float(rospy.get_param('/handeye/tf_timeout_sec', .2))
        if not math.isfinite(timeout) or timeout <= 0.:
            raise ValueError('handeye TF timeout must be finite and positive')
        buffer = getattr(self, 'tf_buffer', None)
        if buffer is None:
            raise ValueError('source-time handeye TF is unavailable')
        try:
            transform = buffer.lookup_transform(
                tool, camera, frozen.header.stamp, rospy.Duration(timeout))
        except Exception as exc:
            raise ValueError('source-time handeye TF is unavailable: %s' % exc) from exc
        # The Python/C++ TF boundary represents query time as double seconds.
        # At current Unix epochs a nanosecond-exact ROS stamp can round by about
        # 120 ns. Admit only that half-ULP plus integer-rounding envelope; this
        # is not an image-age or stale-transform tolerance. Static zero remains
        # supported under the original contract.
        returned_ns = _stamp_nanoseconds(transform.header.stamp)
        quantization_ns = int(math.ceil(float(np.spacing(
            frozen.header.stamp.to_sec())) * 1e9 * .5)) + 1
        if (transform.header.frame_id != tool or transform.child_frame_id != camera
                or (returned_ns != 0 and abs(returned_ns - source_ns) > quantization_ns)):
            raise ValueError('handeye TF frame or source timestamp mismatch')
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        offset = np.array([translation.x, translation.y, translation.z], dtype=float)
        handeye_q = np.array([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
        pose = frozen.poses[0]
        values = validate_finite_pose(pose, 'frozen observation tool0')
        q = np.array(values[3:], dtype=float)
        if (not np.all(np.isfinite(offset)) or not np.all(np.isfinite(handeye_q))
                or not math.isfinite(float(np.dot(handeye_q, handeye_q)))
                or float(np.dot(handeye_q, handeye_q)) <= 1e-18
                or float(np.dot(q, q)) <= 1e-18):
            raise ValueError('observation pose or handeye transform is degenerate')
        planned_camera = np.asarray(values[:3]) + quaternion_matrix(q)[:3, :3].dot(offset)
        target = self._plan_geometry_center_xyz(frozen)
        if target is None:
            raise ValueError('frozen observation target centre is invalid')
        derived = float(np.linalg.norm(planned_camera - np.asarray(target)))
        if (not math.isfinite(derived) or derived < minimum - 1e-9
                or derived > maximum + 1e-9):
            raise ValueError('frozen observation camera range is outside the unchanged configured band')
        # Only absorb arithmetic at an inclusive boundary; no new range is
        # admitted, and the later measured range gate remains unchanged.
        selected = min(maximum, max(minimum, derived))
        return selected, {
            'distance_reference': 'frozen_observation_tool0_and_source_time_handeye',
            'plan_id': frozen.plan_id,
            'frozen_plan_digest': digest,
            'plan_source_stamp_ns': source_ns,
            'handeye_source_stamp_ns': returned_ns,
            'handeye_source_stamp_delta_ns': returned_ns - source_ns if returned_ns else None,
            'handeye_stamp_quantization_bound_ns': quantization_ns,
            'handeye_stamp_comparison': 'static_zero_or_half_double_ulp_plus_integer_rounding',
            'handeye_parent_frame': tool, 'handeye_camera_frame': camera,
            'handeye_translation_m': offset.tolist(),
            'handeye_quaternion_xyzw': handeye_q.tolist(),
            'planned_camera_position_m': planned_camera.tolist(),
            'frozen_target_position_m': list(target),
            'frozen_depth_mad_m': frozen.object_geometry.depth_mad_m,
            'planned_reference': 'frozen_obb_center',
            'derived_camera_target_distance_m': derived,
            'selected_camera_target_distance_m': selected,
            'configured_nominal_camera_target_distance_m': nominal,
            'min_camera_target_distance_m': minimum,
            'max_camera_target_distance_m': maximum,
        }

    def _maybe_execute_observation_camera_retreat(
        self,
        plan,
        gcfg,
        range_result,
        move_pose,
        strict_execute_pose,
    ):
        if gcfg.get('observation_acceptance_policy') == 'rgbd_working_volume_v1':
            # Working-volume failure has no radial correction authority. The
            # caller handles failure or an independently planned new viewpoint.
            return False
        if not self._cfg_bool(
            gcfg,
            'observation_camera_target_retreat_correction_enabled',
            False,
        ):
            return False
        if range_result.code != 'OBSERVATION_CAMERA_TARGET_OUT_OF_RANGE':
            return False
        evidence = getattr(
            self,
            '_last_observation_camera_range_evidence',
            None,
        )
        endpoint = deepcopy(getattr(self, '_last_measured_endpoint_sample', None))
        if not isinstance(evidence, dict) or not isinstance(endpoint, dict):
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_EVIDENCE_INVALID: live range '
                'or measured endpoint evidence is unavailable',
            )
            return None
        try:
            distance = float(evidence['distance_m'])
            minimum = self._cfg_float(
                gcfg,
                'observation_camera_target_min_distance_m',
                0.180,
            )
            maximum = self._cfg_float(
                gcfg,
                'observation_camera_target_max_distance_m',
                0.220,
            )
            endpoint_plan_id = str(endpoint.get('plan_id', '') or '')
            endpoint_phase = str(endpoint.get('plan_phase', '') or '')
            error_vector = endpoint['position_error_vector_m']
            camera_position = evidence['camera_position_m']
            target_position = evidence['target_position_m']
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_EVIDENCE_INVALID: %s' % exc,
            )
            return None
        execution_failure = getattr(
            self,
            '_last_observation_execution_failure',
            None,
        )
        if (
            isinstance(execution_failure, dict)
            and str(execution_failure.get('plan_id', '') or '')
            == str(getattr(plan, 'plan_id', '') or '')
        ):
            self.set_state(
                GraspStages.FAILED,
                (
                    'OBSERVATION_CORRECTION_AFTER_FAILED_EXECUTION_FORBIDDEN: '
                    '%s controller failed and live camera-target distance '
                    '%.4fm remains outside [%.4f, %.4f]m; refusing another '
                    'physical trajectory'
                )
                % (
                    str(execution_failure.get('stage_label', '') or 'observation'),
                    distance,
                    minimum,
                    maximum,
                ),
            )
            return None
        if minimum <= distance <= maximum:
            return False
        if (
            endpoint_plan_id != str(getattr(plan, 'plan_id', '') or '')
            or endpoint_phase != _FAR_FIELD_OBSERVATION_PLAN
        ):
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_EVIDENCE_INVALID: endpoint '
                'sample is not bound to the active far-field plan',
            )
            return None
        current_tool = self._current_tool_pose_base()
        if current_tool is None:
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_EVIDENCE_INVALID: current '
                'tool pose is unavailable',
            )
            return None
        try:
            selected_distance, reference_audit = self._bound_observation_camera_distance(plan, gcfg)
            if current_tool.header.frame_id != plan.header.frame_id:
                raise ValueError('current tool and frozen observation frames differ')
            correction_distance, margin_audit = select_observation_camera_correction_distance(
                selected_distance,
                reference_audit['min_camera_target_distance_m'],
                reference_audit['max_camera_target_distance_m'],
                error_vector,
                endpoint['orientation_error_rad'],
                reference_audit['handeye_translation_m'],
                reference_audit['frozen_depth_mad_m'],
            )
            correction_pose, audit = make_observation_camera_retreat_pose(
                current_tool,
                camera_position,
                target_position,
                correction_distance,
                error_vector,
            )
            audit.update(reference_audit)
            audit.update(margin_audit)
            audit['live_reference'] = ('visible_surface_median'
                if getattr(plan, 'model_choice', '') == 'unknown_tabletop'
                else 'fresh_object_pose_base')
            audit['correction_target_reference'] = audit['live_reference']
            audit['nominal_camera_target_distance_role'] = 'legacy_alias_of_correction_target'
            self._last_observation_camera_correction_audit = deepcopy(audit)
        except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError) as exc:
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_GEOMETRY_INVALID: %s' % exc,
            )
            return None
        rospy.loginfo(
            'Measured observation radial-correction audit: %s',
            json.dumps(audit, sort_keys=True, separators=(',', ':')),
        )
        self.set_state(
            GraspStages.MOVE_PREGRASP,
            'planning one measured camera-range radial correction',
        )
        preflight = move_pose(correction_pose, False)
        if not bool(getattr(preflight, 'success', False)):
            self.set_state(
                GraspStages.FAILED,
                'OBSERVATION_CAMERA_CORRECTION_UNREACHABLE: %s'
                % str(getattr(preflight, 'message', '') or ''),
            )
            return None
        if not self._plan_and_execute_pose(
            GraspStages.MOVE_PREGRASP,
            'single measured camera-range radial correction',
            correction_pose,
            move_pose,
            'single measured camera-range radial correction',
            execution_plan_id=plan.plan_id,
            execution_plan=plan,
            gcfg=gcfg,
            execute_pose=strict_execute_pose,
            allow_post_failure_observation_validation=True,
        ):
            return None
        if not self._validate_measured_observation_envelope(
            plan, gcfg, 'single measured camera-range radial correction',
        ):
            return None
        return True

    def _validate_measured_observation_envelope(self, plan, gcfg, label):
        """Accept an observation only against its frozen, no-contact CAD scene.

        Camera range and the optional tool0 residual record are not collision
        evidence.  This independent endpoint check never substitutes a contact
        pose tolerance, re-centres the far support plane, or commands recovery.
        It also does not certify the already executed trajectory or a future
        tracking-error tube; those require a prospective path-level check.
        """
        evidence = {
            'stage_label': str(label),
            'plan_id': str(getattr(plan, 'plan_id', '') or ''),
            'gripper_model': ANALYTICAL_GRIPPER_MODEL_NAME,
            'required_support_clearance_m': ANALYTICAL_SUPPORT_CLEARANCE_M,
            'ok': False,
        }

        def finish(ok, code, reason):
            evidence.update(ok=bool(ok), code=str(code), reason=str(reason))
            self._last_measured_observation_envelope_sample = deepcopy(evidence)
            rospy.loginfo(
                'Measured observation CAD envelope: %s',
                json.dumps(evidence, sort_keys=True, allow_nan=False),
            )
            if not ok:
                self.set_state(GraspStages.FAILED, '%s: %s' % (code, reason))
            return bool(ok)

        with self._grasp6d_plan_guard():
            validation = self._validate_bound_plan_locked(plan, gcfg or {})
            if not validation.ok:
                return finish(
                    False, 'MEASURED_OBSERVATION_GEOMETRY_INVALID',
                    '%s: %s' % (validation.code, validation.reason),
                )
            frozen = deepcopy(self._bound_execution_plan)
            evidence['frozen_plan_digest'] = self._bound_execution_plan_digest

        # An admitted, frozen scene remains the reference during a long move.
        # Its source is not replaced with a newer near-field estimate and its
        # short *admission* TTL is not incorrectly re-applied after motion.
        # Missing/mutated/tombstoned authority is rejected above; a clock rewind
        # must not make even an otherwise intact frozen source authoritative.
        now_sec = _stamp_seconds(rospy.Time.now())
        geometry = frozen.object_geometry
        geometry_stamp_sec = _stamp_seconds(geometry.header.stamp)
        if (not math.isfinite(now_sec) or now_sec <= 0.0
                or not math.isfinite(geometry_stamp_sec)
                or geometry_stamp_sec <= 0.0 or geometry_stamp_sec > now_sec):
            return finish(
                False, 'MEASURED_OBSERVATION_GEOMETRY_STALE',
                'frozen geometry source time is missing or in the future',
            )
        evidence['geometry_source_stamp_ns'] = _stamp_nanoseconds(
            geometry.header.stamp
        )
        evidence['geometry_age_sec'] = now_sec - geometry_stamp_sec
        actual = self._current_tool_pose_base()
        joints = deepcopy(getattr(self, 'latest_accepted_joint_state', None))
        try:
            # Use the existing strict execution feedback freshness contract;
            # malformed settings cannot silently disable the measured gate.
            robot_cfg = rospy.get_param('/robot', {})
            if str(rospy.get_param('/handeye/parent_frame', 'tool0')) != 'tool0':
                raise ValueError('measured gripper CAD requires the unchanged tool0 frame')
            maximum_age = float(robot_cfg.get(
                'strict_execution_controller_sync_max_feedback_age_sec', 0.5,
            ))
            if not math.isfinite(maximum_age) or maximum_age <= 0.0:
                raise ValueError('strict feedback maximum age must be positive')
            if actual is None or joints is None:
                raise ValueError('measured tool0 and accepted SDK JointState are required')
            if str(joints.header.frame_id or '') != 'sdk_measured':
                raise ValueError('accepted JointState must identify the SDK measured source')
            frame = str(actual.header.frame_id or '')
            if not frame or frame != str(geometry.header.frame_id):
                raise ValueError('measured tool0 and frozen geometry frames differ')
            # Sample now after collecting the state/TF to avoid manufacturing
            # a future timestamp when a callback arrives during the lookup.
            now_sec = _stamp_seconds(rospy.Time.now())
            for source, stamp in (
                ('tool0', actual.header.stamp),
                ('accepted_joint_state', joints.header.stamp),
            ):
                stamp_sec = _stamp_seconds(stamp)
                age = now_sec - stamp_sec
                if (not math.isfinite(stamp_sec) or stamp_sec <= 0.0
                        or not math.isfinite(age) or age < 0.0
                        or age > maximum_age):
                    raise ValueError('%s feedback is missing, stale or future' % source)
                evidence[source + '_stamp_ns'] = _stamp_nanoseconds(stamp)
                evidence[source + '_age_sec'] = age
            names = list(joints.name)
            values = list(joints.position)
            if len(names) != len(values) or len(set(names)) != len(names):
                raise ValueError('JointState names/positions are ambiguous')
            by_name = dict(zip(names, values))
            arm = [float(by_name['Joint%d' % index]) for index in range(1, 7)]
            opening = float(by_name['right_finger'])
            if not all(math.isfinite(value) for value in arm + [opening]):
                raise ValueError('measured arm/gripper positions are non-finite')
            if opening < 0.0 or opening > ANALYTICAL_MAX_INNER_GAP_M:
                raise ValueError('measured gripper opening is outside physical range')
            actual_position = self._pose_position_xyz(actual)
            # quaternion_matrix accepts a zero quaternion as identity. Reject
            # corrupt/degenerate feedback before normalizing or calling it.
            for pose, name in ((actual.pose, 'measured tool0'),
                               (geometry.pose_base, 'frozen OBB')):
                values = validate_finite_pose(pose, name)
                norm_squared = sum(value * value for value in values[3:])
                if not math.isfinite(norm_squared) or norm_squared <= 1e-18:
                    raise ValueError('%s quaternion norm is invalid' % name)
            actual_quaternion = _quaternion_xyzw(actual.pose)
            transform = quaternion_matrix(actual_quaternion)
            transform[:3, 3] = actual_position
            obb_rotation = quaternion_matrix(_quaternion_xyzw(geometry.pose_base))[:3, :3]
            center = geometry.pose_base.position
            normal = geometry.support_normal_base
            size = geometry.size_xyz_m
            gripper = GripperGeometry(
                max_inner_gap_m=ANALYTICAL_MAX_INNER_GAP_M,
                jaw_clearance_each_side_m=ANALYTICAL_JAW_CLEARANCE_EACH_SIDE_M,
                finger_size_xyz_m=ANALYTICAL_FINGER_SIZE_XYZ_M,
                palm_size_xyz_m=ANALYTICAL_PALM_SIZE_XYZ_M,
                support_clearance_m=ANALYTICAL_SUPPORT_CLEARANCE_M,
            )
            result = evaluate_open_gripper_observation_envelope(
                gripper=gripper,
                T_base_tool0=transform,
                opening_width_m=opening,
                support_normal_base=(normal.x, normal.y, normal.z),
                support_offset_m=geometry.support_offset_m,
                obb_center_base=(center.x, center.y, center.z),
                R_base_obb=obb_rotation,
                obb_size_xyz_m=(size.x, size.y, size.z),
                tool_jaw_axis='y',
                tool_finger_length_axis='z',
            )
            evidence.update(
                stamp_sec=now_sec,
                frame_id=frame,
                actual_position_m=list(actual_position),
                actual_quaternion_xyzw=list(actual_quaternion),
                actual_arm_joint_positions_rad=arm,
                measured_opening_width_m=opening,
                tool0_accepted_stamp_delta_sec=(
                    _stamp_seconds(actual.header.stamp)
                    - _stamp_seconds(joints.header.stamp)
                ),
                support_normal_base=[normal.x, normal.y, normal.z],
                support_offset_m=float(geometry.support_offset_m),
                obb_center_base=[center.x, center.y, center.z],
                obb_quaternion_xyzw=list(_quaternion_xyzw(geometry.pose_base)),
                obb_size_xyz_m=[size.x, size.y, size.z],
                minimum_support_clearance_m=float(result.minimum_support_clearance_m),
            )
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            return finish(False, 'MEASURED_OBSERVATION_EVIDENCE_INVALID', str(exc))
        with self._grasp6d_plan_guard():
            validation = self._validate_bound_plan_locked(plan, gcfg or {})
            if not validation.ok:
                return finish(
                    False, 'MEASURED_OBSERVATION_GEOMETRY_INVALID',
                    '%s: %s' % (validation.code, validation.reason),
                )
        return finish(
            result.ok,
            'MEASURED_OBSERVATION_ENVELOPE_OK' if result.ok else result.failure_code,
            'fresh measured no-contact CAD endpoint passed' if result.ok else result.failure_reason,
        )

    @staticmethod
    def _pose_distance(first, second):
        if first is None or second is None:
            return float('inf')
        try:
            a = first.pose.position
            b = second.pose.position
            return math.sqrt(
                (float(a.x) - float(b.x)) ** 2
                + (float(a.y) - float(b.y)) ** 2
                + (float(a.z) - float(b.z)) ** 2
            )
        except Exception:
            return float('inf')

    def _pose_close_enough(self, first, second, tolerance_m):
        return self._pose_distance(first, second) <= max(0.0, float(tolerance_m))

    @staticmethod
    def _pose_orientation_error_rad(first, second):
        if first is None or second is None:
            return float('inf')
        try:
            first_q = _quaternion_xyzw(first.pose)
            second_q = _quaternion_xyzw(second.pose)
        except (AttributeError, TypeError, ValueError):
            return float('inf')
        dot = abs(sum(a * b for a, b in zip(first_q, second_q)))
        return 2.0 * math.acos(max(-1.0, min(1.0, dot)))

    def _measured_endpoint_residual(self, requested):
        actual = self._current_tool_pose_base()
        return (
            actual,
            self._pose_distance(actual, requested),
            self._pose_orientation_error_rad(actual, requested),
        )

    @staticmethod
    def _pose_position_xyz(pose_stamped):
        point = pose_stamped.pose.position
        values = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(value) for value in values):
            raise ValueError('pose position is not finite')
        return values

    def _converge_far_field_observation_endpoint(
        self,
        requested,
        plan,
        gcfg,
        move_pose,
        strict_execute_pose,
    ):
        del move_pose, strict_execute_pose
        if not self._cfg_bool(
            gcfg,
            'measured_endpoint_check_enabled',
            False,
        ):
            return True
        # Far-field observation is a camera-view acquisition stage, not a
        # contact endpoint.  Record the measured tool0 error for near-field
        # uncertainty propagation, but do not reuse the 6 mm contact gate and
        # do not issue another same-pose motion.  The following fresh preview
        # is accepted only when the measured camera-to-target distance is in
        # the configured observation interval.
        return self._record_and_validate_measured_endpoint(
            requested,
            plan,
            gcfg,
            '6D far-field observation',
            required=False,
        )

    def _record_reused_observation_following(self, plan):
        """No motion means no new endpoint error, not a zero endpoint error.

        Keep a separately labelled, fresh local SDK/encoder FK gap for the
        near-field uncertainty budget. This is NOT a commanded-pose residual
        or feedforward correction vector, and does not authorize any motion.
        """
        self._last_measured_endpoint_sample = None
        try:
            if (_plan_phase(plan) != _FAR_FIELD_OBSERVATION_PLAN
                    or str(plan.header.frame_id) != 'base_link'):
                raise ValueError('following evidence requires a base_link observation plan')
            description = rospy.get_param('/robot_description', '')
            cache = self._following_fk_cache
            if cache is None or cache[0] != description:
                cache = (description, SerialUrdfFk(description, ARM_NAMES))
                self._following_fk_cache = cache
            maximum_age = rospy.get_param(
                '/robot/strict_execution_controller_sync_max_feedback_age_sec', .5)
            # Resolve potentially slow XML-RPC/model setup BEFORE capturing
            # evidence. Callbacks already deep-copy messages and never mutate
            # stored entries; copying the entire history under this lock can
            # itself starve new encoder callbacks.
            deadline = time.monotonic() + 2.0
            last = 'no fresh stationary following sample'
            while time.monotonic() < deadline:
                with self._following_evidence_lock:
                    sdk = tuple(self._following_sdk_history)
                    accepted = tuple(self._following_accepted_history)
                    epoch = self._following_epoch_ns
                try:
                    sample = stationary_following_error(
                        cache[1], sdk, accepted,
                        now_sec=_stamp_seconds(rospy.Time.now()),
                        epoch_ns=epoch, maximum_age_sec=maximum_age)
                except ValueError as exc:
                    last = str(exc)
                    if not last.startswith((
                            'missing, stale or future ', 'insufficient stationary ',
                            'missing independent ', 'accepted feedback is not stationary',
                            'SDK target changed in reused observation window')):
                        raise
                else:
                    with self._following_evidence_lock:
                        if epoch != self._following_epoch_ns:
                            raise ValueError('positive-enable epoch changed during evidence collection')
                    completed = _stamp_seconds(rospy.Time.now())
                    if (time.monotonic() < deadline and math.isfinite(completed)
                            and all(0. <= completed - sample[key] * 1e-9 <= maximum_age
                                    for key in ('sdk_stamp_ns', 'accepted_stamp_ns'))):
                        break
                    last = 'following evidence expired during computation'
                remaining = deadline - time.monotonic()
                if remaining > 0.:
                    time.sleep(min(.05, remaining))
            else:
                raise ValueError('stationary sampling deadline: ' + last)
            sample.update(stage_label='reused 6D observation SDK following',
                          plan_id=str(plan.plan_id), plan_phase=_plan_phase(plan))
            # XML-RPC integers are signed 32 bit. Preserve nanosecond evidence
            # losslessly as decimal text at this transport boundary.
            parameter = {key: str(value) if key.endswith('_ns') else value
                         for key, value in sample.items()}
            rospy.set_param('/grasp_6d/runtime_execution_error', parameter)
        except Exception as exc:
            self.set_state(GraspStages.FAILED,
                           'REUSED_OBSERVATION_FOLLOWING_EVIDENCE_INVALID: %s' % exc)
            return False
        rospy.loginfo('Reused observation following evidence (not endpoint arrival): %s',
                      json.dumps(sample, sort_keys=True, allow_nan=False))
        return True

    def _wait_for_measured_endpoint_contract(
        self,
        requested,
        position_tolerance,
        orientation_tolerance_deg,
        reason,
    ):
        """Wait for measured FK, not elapsed time, to satisfy one endpoint.

        The hardware endpoint outer loop can make several bounded corrections
        after a FollowJointTrajectory action reports success.  A generic
        low-delta joint window can occur between those iterations.  Reuse the
        existing motion-settle time/sample budget, but authorize progress only
        after consecutive live tool0 samples satisfy the unchanged Cartesian
        endpoint contract.
        """
        timeout = max(
            0.0,
            float(rospy.get_param('/grasp/motion_settle_timeout_sec', 2.0)),
        )
        sample_period = max(
            0.02,
            float(rospy.get_param('/grasp/motion_settle_sample_sec', 0.05)),
        )
        required = max(
            1,
            int(rospy.get_param('/grasp/motion_settle_required_samples', 3)),
        )
        start = time.monotonic()
        stable_count = 0
        last_position_error = float('inf')
        last_orientation_error_deg = float('inf')

        while self.active and not rospy.is_shutdown():
            _actual, position_error, orientation_error = (
                self._measured_endpoint_residual(requested)
            )
            orientation_error_deg = math.degrees(orientation_error)
            last_position_error = float(position_error)
            last_orientation_error_deg = float(orientation_error_deg)
            sample_is_valid = (
                math.isfinite(position_error)
                and math.isfinite(orientation_error_deg)
            )
            if (
                sample_is_valid
                and position_error <= position_tolerance
                and orientation_error_deg <= orientation_tolerance_deg
            ):
                stable_count += 1
                if stable_count >= required:
                    rospy.loginfo(
                        (
                            'Measured endpoint contract stable after %.2fs for '
                            '%s: residual=%.4fm / %.2fdeg within %.4fm / '
                            '%.2fdeg for %d consecutive sample(s)'
                        ),
                        time.monotonic() - start,
                        reason,
                        position_error,
                        orientation_error_deg,
                        position_tolerance,
                        orientation_tolerance_deg,
                        stable_count,
                    )
                    return (
                        True,
                        float(position_error),
                        float(orientation_error_deg),
                    )
            else:
                stable_count = 0

            elapsed = time.monotonic() - start
            if timeout <= 0.0 or elapsed >= timeout:
                break
            rospy.sleep(min(sample_period, max(0.0, timeout - elapsed)))

        rospy.logwarn(
            (
                'Measured endpoint contract timeout after %.2fs for %s: '
                'last residual=%.4fm / %.2fdeg, required %.4fm / %.2fdeg'
            ),
            time.monotonic() - start,
            reason,
            last_position_error,
            last_orientation_error_deg,
            position_tolerance,
            orientation_tolerance_deg,
        )
        return (
            False,
            last_position_error,
            last_orientation_error_deg,
        )

    def _record_and_validate_measured_endpoint(
        self,
        requested,
        plan,
        gcfg,
        label,
        required,
    ):
        actual, position_error, orientation_error = (
            self._measured_endpoint_residual(requested)
        )
        if (
            not math.isfinite(position_error)
            or not math.isfinite(orientation_error)
        ):
            self.set_state(
                GraspStages.FAILED,
                'MEASURED_ENDPOINT_UNAVAILABLE: %s has no finite tool0 feedback'
                % label,
            )
            return False

        now = rospy.Time.now()
        now_sec = (
            float(now.to_sec())
            if hasattr(now, 'to_sec')
            else float(now.secs)
            + float(getattr(now, 'nsecs', 0)) * 1e-9
        )
        try:
            requested_position = self._pose_position_xyz(requested)
            actual_position = self._pose_position_xyz(actual)
            requested_quaternion = _quaternion_xyzw(requested.pose)
            actual_quaternion = _quaternion_xyzw(actual.pose)
        except (AttributeError, TypeError, ValueError):
            self.set_state(
                GraspStages.FAILED,
                'MEASURED_ENDPOINT_UNAVAILABLE: %s has invalid pose evidence'
                % label,
            )
            return False
        sample = {
            'stamp_sec': now_sec,
            'position_error_m': float(position_error),
            'position_error_vector_m': [
                float(actual_position[index] - requested_position[index])
                for index in range(3)
            ],
            'orientation_error_rad': float(orientation_error),
            'requested_position_m': list(requested_position),
            'actual_position_m': list(actual_position),
            'requested_quaternion_xyzw': list(requested_quaternion),
            'actual_quaternion_xyzw': list(actual_quaternion),
            'stage_label': str(label),
            'plan_id': str(getattr(plan, 'plan_id', '') or ''),
            'plan_phase': _plan_phase(plan),
        }
        self._last_measured_endpoint_sample = deepcopy(sample)
        try:
            rospy.set_param(
                '/grasp_6d/runtime_execution_error',
                sample,
            )
        except Exception as exc:
            self.set_state(
                GraspStages.FAILED,
                'MEASURED_ENDPOINT_PUBLISH_FAILED: %s' % exc,
            )
            return False

        rospy.loginfo(
            (
                'Measured rich-6D endpoint for %s: position_error=%.4fm '
                'orientation_error=%.2fdeg phase=%s'
            ),
            label,
            position_error,
            math.degrees(orientation_error),
            _plan_phase(plan),
        )
        if not bool(required):
            return True

        position_tolerance = max(
            0.0,
            self._cfg_float(
                gcfg,
                'measured_endpoint_position_tolerance_m',
                0.006,
            ),
        )
        orientation_tolerance_deg = max(
            0.0,
            self._cfg_float(
                gcfg,
                'measured_endpoint_orientation_tolerance_deg',
                5.0,
            ),
        )
        if position_error > position_tolerance:
            self.set_state(
                GraspStages.FAILED,
                (
                    'MEASURED_ENDPOINT_POSITION_ERROR: %s tool0 residual '
                    '%.4fm exceeds %.4fm; refusing the next contact motion'
                )
                % (label, position_error, position_tolerance),
            )
            return False
        if math.degrees(orientation_error) > orientation_tolerance_deg:
            self.set_state(
                GraspStages.FAILED,
                (
                    'MEASURED_ENDPOINT_ORIENTATION_ERROR: %s tool0 residual '
                    '%.2fdeg exceeds %.2fdeg; refusing the next contact motion'
                )
                % (
                    label,
                    math.degrees(orientation_error),
                    orientation_tolerance_deg,
                ),
            )
            return False
        return True

    @staticmethod
    def _cfg_float(cfg, key, default):
        try:
            if isinstance(cfg, dict) and key in cfg:
                return float(cfg.get(key))
        except Exception:
            pass
        return float(default)

    @staticmethod
    def _cfg_bool(cfg, key, default):
        value = default
        if isinstance(cfg, dict) and key in cfg:
            value = cfg.get(key)
        if type(value) is bool:
            return value
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return bool(value)
        text = str(value).strip().lower()
        if text in ('1', 'true', 'yes', 'on'):
            return True
        if text in ('0', 'false', 'no', 'off', ''):
            return False
        return bool(default)

    def _object_distance(self, first, second):
        try:
            return self._pose_distance(first.pose_base, second.pose_base)
        except Exception:
            return float('inf')

    def _target_for_approach(self, locked_obj, gcfg):
        latest = getattr(self, 'latest_obj', None)
        if latest is None:
            return deepcopy(locked_obj)
        max_refine = self._cfg_float(gcfg, 'max_locked_target_refine_m', 0.06)
        distance = self._object_distance(locked_obj, latest)
        if distance <= max(0.0, max_refine):
            if distance > 1e-6:
                rospy.loginfo('Grasp refined locked target by %.3f m before approach', distance)
            return deepcopy(latest)
        rospy.logwarn(
            'Grasp kept locked target; latest detection jumped %.3f m > %.3f m',
            distance,
            max_refine,
        )
        return deepcopy(locked_obj)

    def _log_object_pose(self, label, obj):
        try:
            p = obj.pose_base.pose.position
            rospy.loginfo(
                'Grasp %s: xyz=(%.3f, %.3f, %.3f) confidence=%.3f',
                label,
                float(p.x),
                float(p.y),
                float(p.z),
                float(getattr(obj, 'confidence', 1.0) or 0.0),
            )
        except Exception:
            rospy.loginfo('Grasp %s: pose unavailable', label)

    def _wait_for_motion_settle(self, reason='motion'):
        timeout = max(0.0, float(rospy.get_param('/grasp/motion_settle_timeout_sec', 2.0)))
        min_sec = max(0.0, float(rospy.get_param('/grasp/motion_settle_min_sec', 0.8)))
        sample_period = max(0.02, float(rospy.get_param('/grasp/motion_settle_sample_sec', 0.05)))
        epsilon = max(0.0, float(rospy.get_param('/grasp/motion_settle_position_epsilon_rad', 0.0025)))
        required = max(2, int(rospy.get_param('/grasp/motion_settle_required_samples', 3)))
        self._last_motion_settle_sample = None
        if not math.isfinite(timeout) or timeout <= 0.0:
            rospy.logwarn('Grasp motion settle needs a positive timeout for %s', reason)
            return False
        # Use source time for the evidence window and monotonic time only for
        # the deadline. /joint_states may re-publish cached encoder values.
        start = time.monotonic()
        after_ns = _stamp_nanoseconds(rospy.Time.now())
        with self._following_evidence_lock:
            epoch = self._following_epoch_ns
        last_error = 'no post-action accepted feedback window'
        while self.active and time.monotonic() - start < timeout and not rospy.is_shutdown():
            with self._following_evidence_lock:
                if epoch != self._following_epoch_ns:
                    rospy.logwarn('Grasp motion settle epoch changed for %s', reason)
                    return False
                messages = tuple(self._following_accepted_history)
            try:
                report = accepted_stationary_window(messages,
                    now_sec=rospy.Time.now().to_sec(), epoch_ns=epoch,
                    after_ns=after_ns,
                    duration_sec=max(min_sec, sample_period*(required-1)),
                    position_epsilon_rad=epsilon, minimum_samples=required)
            except (TypeError, ValueError, OverflowError) as exc:
                last_error = str(exc)
            else:
                with self._following_evidence_lock:
                    if epoch != self._following_epoch_ns:
                        return False
                # Transport the exact policy that produced this window.  The
                # arrival owner must keep it through its three RGB-D frames;
                # reading current parameters later would not bind this proof.
                report['capture_stationarity_policy'] = dict(
                    version=1,
                    duration_sec=max(min_sec, sample_period*(required-1)),
                    position_epsilon_rad=epsilon,
                    minimum_samples=required,
                )
                self._last_motion_settle_sample = report
                rospy.loginfo('Grasp motion settled after %.2fs for %s: '
                              '%d independent accepted samples, span %.6frad',
                              time.monotonic()-start, reason,
                              report['accepted_sample_count'],
                              max(report['joint_peak_to_peak_rad']))
                return True
            remaining = timeout - (time.monotonic()-start)
            if remaining > 0:
                rospy.sleep(min(sample_period, remaining))

        rospy.logwarn('Grasp motion settle timeout after %.2fs for %s: %s',
                      time.monotonic()-start, reason, last_error)
        return False

    @staticmethod
    def _position_only_execute_globally_enabled():
        return bool(rospy.get_param('/robot/position_only_execute_enabled', False))

    @staticmethod
    def _position_only_execute_allowed(strict_rich_plan=False):
        if bool(strict_rich_plan):
            return False
        return GraspTaskNode._position_only_execute_globally_enabled()

    @staticmethod
    def _orientation_fallback_execute_allowed(strict_rich_plan=False):
        if bool(strict_rich_plan):
            return False
        return bool(rospy.get_param('/grasp/accept_orientation_fallback', False))

    def _command_gripper_position(
        self,
        set_gripper,
        position,
        label,
        wait_sec,
        execution_plan=None,
        gcfg=None,
        skip_if_reached=False,
        reached_tolerance=0.0,
    ):
        already_reached = (
            bool(skip_if_reached)
            and self._gripper_position_reached(
                position,
                reached_tolerance,
            )
        )
        try:
            if execution_plan is not None:
                action = ((lambda: None) if already_reached
                          else lambda: set_gripper(float(position)))
                validation, resp = self._invoke_plan_bound_action(
                    execution_plan,
                    gcfg or {},
                    label,
                    action,
                )
                if not validation.ok:
                    self.set_state(
                        GraspStages.FAILED,
                        '%s: %s before %s'
                        % (validation.code, validation.reason, label),
                    )
                    return False
            else:
                resp = (
                    None
                    if already_reached
                    else set_gripper(float(position))
                )
        except Exception as exc:
            self.set_state(GraspStages.FAILED, '%s failed: %s' % (label, exc))
            return False
        if already_reached:
            rospy.loginfo(
                '%s skipped: gripper feedback already within %.4fm of %.4fm',
                label,
                max(0.0, float(reached_tolerance)),
                float(position),
            )
            return True
        if not bool(getattr(resp, 'success', True)):
            self.set_state(GraspStages.FAILED, '%s failed: %s' % (label, getattr(resp, 'message', '')))
            return False
        delay = max(0.0, float(wait_sec))
        if delay > 0.0:
            rospy.sleep(delay)
        return True

    def _gripper_position_reached(self, target_position, tolerance):
        msg = getattr(self, 'latest_joint_state', None)
        names = list(getattr(msg, 'name', []) or [])
        positions = list(getattr(msg, 'position', []) or [])
        try:
            index = names.index('right_finger')
            actual = float(positions[index])
            target = float(target_position)
            limit = max(0.0, float(tolerance))
        except (ValueError, IndexError, TypeError):
            return False
        return (
            math.isfinite(actual)
            and math.isfinite(target)
            and abs(actual - target) <= limit
        )

    def _close_gripper(
        self,
        gripper_cfg,
        set_gripper,
        close,
        execution_plan=None,
        gcfg=None,
    ):
        if bool(gripper_cfg.get('use_compliant_close', True)):
            if close is None:
                return False, 'compliant close service is unavailable'
            if execution_plan is not None:
                validation, resp = self._invoke_plan_bound_action(
                    execution_plan,
                    gcfg or {},
                    'compliant gripper close',
                    self._guard_measured_aperture_action(execution_plan, gcfg or {}, 2,
                        'compliant gripper close submission', lambda: close(execute=True)),
                )
                if not validation.ok:
                    return (
                        False,
                        '%s: %s' % (validation.code, validation.reason),
                    )
            else:
                resp = close(execute=True)
            return bool(resp.success), getattr(resp, 'message', '')

        try:
            contract = fixed_close_contract(execution_plan, gripper_cfg)
        except ValueError as exc:
            return False, str(exc)
        if execution_plan is not None:
            binding = getattr(self, '_simulated_fixed_close_contract', None)
            if (binding is not None and binding[0] == str(execution_plan.plan_id)
                    and binding[1] != contract):
                return False, 'PLAN_GRIPPER_COMMAND_CHANGED: close differs from simulated command'
            rospy.loginfo('Plan-bound fixed gripper close: plan=%s target=%.6fm settle=%.3fs',
                          execution_plan.plan_id, contract['close_target_inner_gap_m'],
                          contract['close_settle_sec'])
        close_position = contract['close_target_inner_gap_m']
        wait_sec = contract['close_settle_sec']
        close_command = set_gripper
        if (execution_plan is not None
                and getattr(execution_plan, 'model_choice', '') == 'unknown_tabletop'
                and _plan_phase(execution_plan) == _CONTACT_EXECUTION_PLAN):
            # Keep the historical MRO/API. The original command method calls
            # this closure inside its atomic plan-bound action, so the new
            # SDK/FK check still happens immediately before publishing close.
            def close_command(position):
                return self._guard_measured_aperture_action(execution_plan, gcfg or {}, 2,
                    'fixed gripper close submission', lambda: set_gripper(position))()
        ok = self._command_gripper_position(
            close_command,
            close_position,
            'fixed gripper close',
            wait_sec,
            execution_plan=execution_plan,
            gcfg=gcfg,
        )
        return ok, 'fixed gripper close command published' if ok else 'fixed gripper close failed'

    def _joint_positions_tuple(self):
        msg = getattr(self, 'latest_joint_state', None)
        positions = getattr(msg, 'position', None)
        if not positions:
            return None
        try:
            return tuple(float(v) for v in positions)
        except Exception:
            return None

    def _lookup_camera_pose_base(self):
        tf_buffer = getattr(self, 'tf_buffer', None)
        if tf_buffer is None:
            return None
        base_frame = str(rospy.get_param('/handeye/base_frame', 'base_link'))
        camera_frame = str(rospy.get_param('/handeye/camera_frame', rospy.get_param('/camera/frame_id', 'camera_link')))
        timeout = float(rospy.get_param('/handeye/tf_timeout_sec', 0.2))
        try:
            transform = tf_buffer.lookup_transform(
                base_frame,
                camera_frame,
                rospy.Time(0),
                rospy.Duration(timeout),
            )
        except Exception as exc:
            rospy.logwarn_throttle(2.0, 'Grasp camera TF lookup failed: %s', exc)
            return None
        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

if __name__ == '__main__':
    rospy.init_node('grasp_task_node')
    GraspTaskNode()
    rospy.spin()
