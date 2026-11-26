"""Pure two-stage policy helpers for stable Grasp6D candidates.

This module deliberately has no ROS or MoveIt imports.  Callers map their
latest snapshot facts into the immutable inputs below and provide the strict
reachability checker at the expensive boundary.
"""

from dataclasses import dataclass, fields, replace
import math
from types import MappingProxyType
from typing import Optional

import numpy as np

from alicia_flexible_grasp.grasp.grasp6d_stability import StableCandidate


_PHYSICAL_MAX_OPEN_WIDTH_M = 0.050
_PHYSICAL_CONTRACT_MIN_OPEN_WIDTH_M = 0.0495
_PHYSICAL_CONTRACT_MAX_OPEN_WIDTH_M = 0.0505
_MOVEIT_TOP_N_MAX = 24
_SAFETY_STAMP_TOLERANCE_SEC = 1e-9
_SAFETY_POSITION_TOLERANCE_M = 1e-8
_SAFETY_DIRECTION_TOLERANCE = 1e-8
_SAFETY_WIDTH_TOLERANCE_M = 1e-9
_UNIT_NORM_TOLERANCE = 1e-6
_HYSTERESIS_SCORE_EPSILON = 1e-12


def _strict_true(value):
    return isinstance(value, bool) and value is True


def _finite_float(value):
    if isinstance(value, (bool, np.bool_)):
        return None
    try:
        converted = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return converted if math.isfinite(converted) else None


def _validated_count(value, name):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError('{} must be a non-negative integer'.format(name))
    try:
        converted = int(value)
    except (TypeError, ValueError, OverflowError):
        raise ValueError('{} must be a non-negative integer'.format(name))
    if converted != value or converted < 0:
        raise ValueError('{} must be a non-negative integer'.format(name))
    return converted


def _validated_code(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('rejection code must be a non-empty string')
    return value.strip()


def _immutable_vector_evidence(value):
    if value is None or isinstance(value, (str, bytes)):
        return value
    try:
        return tuple(value)
    except TypeError:
        return value


def _valid_integer(value, minimum=0):
    if isinstance(value, (bool, np.bool_)) or not isinstance(
        value, (int, np.integer)
    ):
        return False
    return int(value) >= minimum


def _valid_context_revision(value):
    if isinstance(value, str):
        return bool(value)
    return _valid_integer(value)


def _vector_values(value, size, require_unit=False):
    try:
        converted = tuple(_finite_float(component) for component in value)
    except TypeError:
        return None
    if len(converted) != size or any(item is None for item in converted):
        return None
    if require_unit:
        norm = math.sqrt(math.fsum(item * item for item in converted))
        if not math.isclose(
            norm, 1.0, rel_tol=0.0, abs_tol=_UNIT_NORM_TOLERANCE
        ):
            return None
    return converted


def _vector_close(first, second, tolerance):
    if len(first) != len(second):
        return False
    return all(abs(a - b) <= tolerance for a, b in zip(first, second))


def _quaternion_close(first, second):
    direct = _vector_close(first, second, _SAFETY_DIRECTION_TOLERANCE)
    negated = _vector_close(
        first, tuple(-item for item in second), _SAFETY_DIRECTION_TOLERANCE
    )
    return direct or negated


def _quaternion_multiply_xyzw(first, second):
    x1, y1, z1, w1 = first
    x2, y2, z2, w2 = second
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


@dataclass(frozen=True)
class SafetyGateInput:
    """Only mandatory physical and identity facts for one latest pose."""

    depth_valid: object
    transform_valid: bool
    target_present: bool
    same_target_instance: bool
    target_absolute_distance_m: float
    target_absolute_limit_m: float
    required_open_width_m: float
    physical_open_width_m: float
    geometry_valid: bool
    collision_free: bool
    depth_required: bool = True
    visibility_required: bool = False
    visibility_valid: object = None
    request_id: object = None
    snapshot_stamp_sec: object = None
    target_epoch: object = None
    target_track_id: object = None
    target_label: object = None
    model_choice: object = None
    track_id: object = None
    variant_index: object = None
    center_base_xyz: object = None
    tool0_position_xyz: object = None
    quaternion_xyzw: object = None
    approach_base_xyz: object = None
    snapshot_context_revision: object = None

    def __post_init__(self):
        for name in (
            'center_base_xyz',
            'tool0_position_xyz',
            'quaternion_xyzw',
            'approach_base_xyz',
        ):
            object.__setattr__(
                self, name, _immutable_vector_evidence(getattr(self, name))
            )


@dataclass(frozen=True)
class GateDecision:
    ok: bool
    code: str
    reason: str


def _gate_failure(code, reason):
    return GateDecision(ok=False, code=code, reason=reason)


def mandatory_safety_gate(gate):
    """Fail closed on mandatory facts without applying preference thresholds."""

    if not isinstance(gate, SafetyGateInput):
        return _gate_failure(
            'SAFETY_INPUT_INVALID',
            'safety gate input is missing or has the wrong type',
        )
    if type(gate.depth_required) is not bool:
        return _gate_failure(
            'SAFETY_INPUT_INVALID',
            'depth applicability must be an explicit boolean',
        )
    if type(gate.visibility_required) is not bool:
        return _gate_failure(
            'SAFETY_INPUT_INVALID',
            'visibility applicability must be an explicit boolean',
        )
    if gate.depth_required:
        if not _strict_true(gate.depth_valid):
            return _gate_failure(
                'DEPTH_INVALID',
                'candidate depth is missing, invalid, or outside its domain',
            )
    elif gate.depth_valid is not None:
        return _gate_failure(
            'DEPTH_EVIDENCE_INVALID',
            'depth-not-applicable candidates must not claim depth evidence',
        )
    if not _strict_true(gate.transform_valid):
        return _gate_failure(
            'TRANSFORM_INVALID',
            'candidate coordinates or rigid transform are invalid',
        )
    if not _strict_true(gate.target_present):
        return _gate_failure('TARGET_LOST', 'target is not present')
    if not _strict_true(gate.same_target_instance):
        return _gate_failure(
            'TARGET_INSTANCE_MISMATCH',
            'candidate does not belong to the current target instance',
        )
    if gate.visibility_required and not _strict_true(
        gate.visibility_valid
    ):
        return _gate_failure(
            'CAMERA_TARGET_OUT_OF_VIEW',
            'the exact phase trajectory does not preserve the required target view',
        )

    if (
        not _valid_integer(gate.request_id, minimum=1)
        or (_finite_float(gate.snapshot_stamp_sec) is None)
        or float(gate.snapshot_stamp_sec) <= 0.0
        or not _valid_context_revision(gate.snapshot_context_revision)
    ):
        return _gate_failure(
            'SAFETY_EVIDENCE_STALE',
            'latest safety evidence has invalid request, stamp, or context',
        )
    if (
        not _valid_integer(gate.target_epoch)
        or not isinstance(gate.target_track_id, str)
        or not gate.target_track_id
        or gate.target_track_id != gate.target_track_id.strip()
        or not _valid_integer(gate.track_id)
        or not _valid_integer(gate.variant_index)
    ):
        return _gate_failure(
            'SAFETY_BINDING_MISMATCH',
            'latest safety evidence has invalid candidate identity',
        )
    if (
        _vector_values(gate.center_base_xyz, 3) is None
        or _vector_values(gate.tool0_position_xyz, 3) is None
        or _vector_values(gate.quaternion_xyzw, 4, require_unit=True) is None
        or _vector_values(gate.approach_base_xyz, 3, require_unit=True) is None
    ):
        return _gate_failure(
            'TRANSFORM_INVALID',
            'latest safety evidence has invalid pose or direction vectors',
        )

    absolute_distance = _finite_float(gate.target_absolute_distance_m)
    absolute_limit = _finite_float(gate.target_absolute_limit_m)
    if (
        absolute_distance is None
        or absolute_distance < 0.0
        or absolute_limit is None
        or absolute_limit <= 0.0
    ):
        return _gate_failure(
            'TRANSFORM_INVALID',
            'target distance or absolute sanity limit is invalid',
        )
    if absolute_distance > absolute_limit:
        return _gate_failure(
            'TARGET_ABSOLUTE_DISTANCE',
            'candidate exceeds the absolute target-instance sanity distance',
        )

    required_width = _finite_float(gate.required_open_width_m)
    if required_width is None or required_width <= 0.0:
        return _gate_failure(
            'GRIPPER_WIDTH_INVALID',
            'required physical opening must be finite and positive',
        )
    if required_width > _PHYSICAL_MAX_OPEN_WIDTH_M:
        return _gate_failure(
            'GRIPPER_TOO_NARROW',
            'required opening {:.6f}m exceeds {:.6f}m physical limit'.format(
                required_width, _PHYSICAL_MAX_OPEN_WIDTH_M
            ),
        )
    physical_width = _finite_float(gate.physical_open_width_m)
    if physical_width is None or physical_width <= 0.0:
        return _gate_failure(
            'GRIPPER_CONTRACT_INVALID',
            'physical gripper opening contract must be finite and positive',
        )
    if not (
        _PHYSICAL_CONTRACT_MIN_OPEN_WIDTH_M
        <= physical_width
        <= _PHYSICAL_CONTRACT_MAX_OPEN_WIDTH_M
    ):
        return _gate_failure(
            'GRIPPER_CONTRACT_INVALID',
            'physical gripper opening is outside the fixed contract tolerance',
        )
    if required_width > physical_width:
        return _gate_failure(
            'GRIPPER_TOO_NARROW',
            'required opening {:.6f}m exceeds {:.6f}m physical limit'.format(
                required_width, physical_width
            ),
        )

    if not _strict_true(gate.geometry_valid):
        return _gate_failure(
            'GEOMETRY_INVALID',
            'analytical geometry is missing or physically impossible',
        )
    if not _strict_true(gate.collision_free):
        return _gate_failure(
            'COLLISION',
            'analytical geometry reports a definite collision',
        )
    return GateDecision(ok=True, code='OK', reason='')


class CandidateStageFunnel:
    """Deterministic stage and hard-rejection accounting for one request."""

    def __init__(self, input_count):
        self.input_count = _validated_count(input_count, 'input_count')
        self.remaining_by_stage = {}
        self.entered_by_stage = {}
        self.passed_by_stage = {}
        self.rejected_by_stage = {}
        self.rejection_counts = {}
        self.rejection_counts_by_stage = {}

    def record_stage(
        self,
        stage,
        remaining_count=None,
        *,
        entered=None,
        passed=None,
        rejected=None
    ):
        stage = _validated_code(stage)
        if stage in self.remaining_by_stage:
            raise ValueError('stage {!r} has already been recorded'.format(stage))

        if passed is None:
            if remaining_count is None:
                raise ValueError('passed or remaining_count is required')
            passed_count = _validated_count(remaining_count, 'passed')
        else:
            passed_count = _validated_count(passed, 'passed')
            if remaining_count is not None and (
                _validated_count(remaining_count, 'remaining_count')
                != passed_count
            ):
                raise ValueError('remaining_count must equal passed')

        if entered is None:
            if self.remaining_by_stage:
                entered_count = next(reversed(self.remaining_by_stage.values()))
            else:
                entered_count = self.input_count
        else:
            entered_count = _validated_count(entered, 'entered')

        if rejected is None:
            if passed_count > entered_count:
                raise ValueError('passed cannot exceed entered')
            rejected_count = entered_count - passed_count
        else:
            rejected_count = _validated_count(rejected, 'rejected')
            if passed_count + rejected_count != entered_count:
                raise ValueError('passed plus rejected must equal entered')

        self.remaining_by_stage[stage] = passed_count
        self.entered_by_stage[stage] = entered_count
        self.passed_by_stage[stage] = passed_count
        self.rejected_by_stage[stage] = rejected_count

    def record_rejection(self, code, count=1, stage=None):
        code = _validated_code(code)
        count = _validated_count(count, 'count')
        if count == 0:
            return
        self.rejection_counts[code] = self.rejection_counts.get(code, 0) + count
        if stage is not None:
            stage = _validated_code(stage)
            stage_counts = self.rejection_counts_by_stage.setdefault(stage, {})
            stage_counts[code] = stage_counts.get(code, 0) + count

    def to_dict(self):
        ordered_rejections = {
            code: self.rejection_counts[code]
            for code in sorted(self.rejection_counts)
        }
        denominator = float(self.input_count)
        rejection_ratios = {
            code: (count / denominator if self.input_count else 0.0)
            for code, count in ordered_rejections.items()
        }
        primary_failure = None
        if ordered_rejections:
            primary_failure = min(
                ordered_rejections,
                key=lambda code: (-ordered_rejections[code], code),
            )
        stage_counts = {
            stage: {
                'entered': self.entered_by_stage[stage],
                'passed': self.passed_by_stage[stage],
                'rejected': self.rejected_by_stage[stage],
            }
            for stage in self.remaining_by_stage
        }
        rejection_counts_by_stage = {
            stage: {
                code: counts[code]
                for code in sorted(counts)
            }
            for stage, counts in self.rejection_counts_by_stage.items()
        }
        return {
            'input_count': self.input_count,
            'remaining_by_stage': dict(self.remaining_by_stage),
            'stage_counts': stage_counts,
            'rejection_counts': ordered_rejections,
            'rejection_counts_by_stage': rejection_counts_by_stage,
            'rejection_ratios': rejection_ratios,
            'primary_failure': primary_failure,
            'dominant_hard_failure': primary_failure,
        }


def _required_finite(value, name):
    converted = _finite_float(value)
    if converted is None:
        raise ValueError('{} must be finite'.format(name))
    return converted


@dataclass(frozen=True)
class SoftCandidateFeatures:
    """Preference features; cloud distance may be explicitly unresolved."""

    model_score: Optional[float]
    cloud_distance_m: float
    center_distance_m: float
    downward_approach_cos: float
    visibility_center_cost: float
    support_margin_m: float
    jaw_tilt_cos: float
    geometry_margin_m: float
    joint_path_cost: float
    joint_max_delta_rad: float
    stability_hit_ratio: float
    position_dispersion_m: float
    orientation_dispersion_rad: float
    contact_balance: float = 0.0
    final_approach_lateral_m: float = 0.0

    def __post_init__(self):
        for item in fields(self):
            if item.name in ('cloud_distance_m', 'model_score') and getattr(
                self, item.name
            ) is None:
                continue
            object.__setattr__(
                self,
                item.name,
                _required_finite(getattr(self, item.name), item.name),
            )
        if not 0.0 <= self.contact_balance <= 1.0:
            raise ValueError('contact_balance must be between 0 and 1')


@dataclass(frozen=True)
class SoftScoreWeights:
    """Configurable non-negative weights and positive normalization knees."""

    model_score_weight: float = 1.0
    cloud_distance_weight: float = 0.4
    center_distance_weight: float = 0.8
    downward_approach_weight: float = 0.8
    visibility_center_weight: float = 0.4
    support_margin_weight: float = 0.3
    jaw_tilt_weight: float = 0.3
    geometry_margin_weight: float = 0.6
    joint_path_weight: float = 0.5
    joint_max_delta_weight: float = 0.5
    stability_hit_ratio_weight: float = 0.8
    position_dispersion_weight: float = 0.4
    orientation_dispersion_weight: float = 0.4
    contact_balance_weight: float = 0.3
    final_approach_lateral_weight: float = 1.0
    cloud_distance_knee_m: float = 0.020
    center_distance_knee_m: float = 0.040
    downward_approach_cos_knee: float = 0.75
    visibility_center_cost_knee: float = 0.40
    support_margin_knee_m: float = 0.010
    jaw_tilt_cos_knee: float = 0.90
    geometry_margin_knee_m: float = 0.010
    joint_path_cost_knee: float = 1.0
    joint_max_delta_knee_rad: float = 1.0
    position_dispersion_knee_m: float = 0.010
    orientation_dispersion_knee_rad: float = 0.20
    final_approach_lateral_knee_m: float = 0.010

    def __post_init__(self):
        for item in fields(self):
            value = _required_finite(getattr(self, item.name), item.name)
            if item.name.endswith('_weight'):
                if value < 0.0:
                    raise ValueError('{} must be non-negative'.format(item.name))
            elif value <= 0.0:
                raise ValueError('{} must be positive'.format(item.name))
            object.__setattr__(self, item.name, value)


@dataclass(frozen=True)
class SoftScore:
    total: float
    components: object

    def __post_init__(self):
        total = _required_finite(self.total, 'total')
        try:
            copied = dict(self.components)
        except (TypeError, ValueError):
            raise ValueError('components must be a finite mapping')
        normalized = {}
        for name in sorted(copied):
            if not isinstance(name, str) or not name:
                raise ValueError('component names must be non-empty strings')
            normalized[name] = _required_finite(
                copied[name], 'component {!r}'.format(name)
            )
        if not math.isclose(
            total,
            math.fsum(normalized.values()),
            rel_tol=1e-12,
            abs_tol=1e-12,
        ):
            raise ValueError('total must equal the sum of components')
        object.__setattr__(self, 'total', total)
        object.__setattr__(self, 'components', MappingProxyType(normalized))


def _clamp_unit(value):
    if value <= 0.0:
        return 0.0
    if value >= 1.0:
        return 1.0
    return value


def _normalized_positive(value, knee):
    if value <= 0.0:
        return 0.0
    if value >= knee:
        return 1.0
    return value / knee


def _normalized_cosine_reward(value, preferred_knee):
    if value <= -1.0:
        return 0.0
    if value >= preferred_knee:
        return 1.0
    return (value + 1.0) / (preferred_knee + 1.0)


def soft_candidate_cost(features, weights):
    """Return a finite normalized cost; lower is better.

    Margins, confidence, approach alignment, and stability are represented as
    bounded negative costs.  Distance, visibility, motion, and dispersion are
    bounded positive costs.  No component is a hard rejection.
    """

    if not isinstance(features, SoftCandidateFeatures):
        raise TypeError('features must be SoftCandidateFeatures')
    if not isinstance(weights, SoftScoreWeights):
        raise TypeError('weights must be SoftScoreWeights')

    components = {
        'model_score': (
            0.0
            if features.model_score is None
            else -weights.model_score_weight
            * _clamp_unit(features.model_score)
        ),
        'cloud_distance': (
            weights.cloud_distance_weight
            if features.cloud_distance_m is None
            else weights.cloud_distance_weight
            * _normalized_positive(
                features.cloud_distance_m,
                weights.cloud_distance_knee_m,
            )
        ),
        'center_distance': weights.center_distance_weight
        * _normalized_positive(
            features.center_distance_m, weights.center_distance_knee_m
        ),
        'downward_approach': -weights.downward_approach_weight
        * _normalized_cosine_reward(
            features.downward_approach_cos,
            weights.downward_approach_cos_knee,
        ),
        'visibility_center': weights.visibility_center_weight
        * _normalized_positive(
            features.visibility_center_cost,
            weights.visibility_center_cost_knee,
        ),
        'support_margin': -weights.support_margin_weight
        * _normalized_positive(
            features.support_margin_m, weights.support_margin_knee_m
        ),
        'jaw_tilt': -weights.jaw_tilt_weight
        * _normalized_cosine_reward(
            features.jaw_tilt_cos, weights.jaw_tilt_cos_knee
        ),
        'geometry_margin': -weights.geometry_margin_weight
        * _normalized_positive(
            features.geometry_margin_m, weights.geometry_margin_knee_m
        ),
        'joint_path': weights.joint_path_weight
        * _normalized_positive(
            features.joint_path_cost, weights.joint_path_cost_knee
        ),
        'joint_max_delta': weights.joint_max_delta_weight
        * _normalized_positive(
            features.joint_max_delta_rad,
            weights.joint_max_delta_knee_rad,
        ),
        'stability_hit_ratio': -weights.stability_hit_ratio_weight
        * _clamp_unit(features.stability_hit_ratio),
        'position_dispersion': weights.position_dispersion_weight
        * _normalized_positive(
            features.position_dispersion_m,
            weights.position_dispersion_knee_m,
        ),
        'orientation_dispersion': weights.orientation_dispersion_weight
        * _normalized_positive(
            features.orientation_dispersion_rad,
            weights.orientation_dispersion_knee_rad,
        ),
        'contact_balance': -weights.contact_balance_weight
        * features.contact_balance,
        'final_approach_lateral': weights.final_approach_lateral_weight
        * _normalized_positive(
            features.final_approach_lateral_m,
            weights.final_approach_lateral_knee_m,
        ),
    }
    return SoftScore(total=math.fsum(components.values()), components=components)


def source_neutral_candidate_cost(features, weights):
    """Return common physical cost without cross-source confidence bias."""
    if not isinstance(features, SoftCandidateFeatures):
        raise TypeError('features must be SoftCandidateFeatures')
    return soft_candidate_cost(replace(features, model_score=0.0), weights)


@dataclass(frozen=True)
class MoveItResult:
    """Strict reachability result supplied by the ROS-facing caller."""

    reachable: bool
    joint_path_cost: float
    joint_max_delta_rad: float
    reason: str
    collision_free: object = None
    within_joint_limits: object = None
    ik_valid: object = None
    planning_success: object = None
    failure_code: str = ''
    evidence_code: str = ''


@dataclass(frozen=True)
class MoveItCheckDiagnostic:
    """Bounded diagnostic facts, never a substitute for a strict result."""

    kind: str
    exception_type: str = ''
    message: str = ''
    exception_code: str = ''
    traceback_locations: tuple = ()
    returned_type: str = ''


def _diagnostic_text(value, limit):
    try:
        text = str(value)
    except Exception:
        text = '<unprintable diagnostic>'
    return text[:limit]


def _moveit_exception_diagnostic(exc):
    # Do not retain traceback objects/locals or serialize a candidate/payload.
    locations = []
    trace = exc.__traceback__
    while trace is not None:
        code = trace.tb_frame.f_code
        locations.append((
            _diagnostic_text(code.co_filename, 512),
            _diagnostic_text(code.co_name, 128),
            int(trace.tb_lineno),
        ))
        locations = locations[-8:]
        trace = trace.tb_next
    try:
        exception_code = getattr(exc, 'code', '')
    except Exception:
        exception_code = '<unavailable>'
    return MoveItCheckDiagnostic(
        kind='exception',
        exception_type=_diagnostic_text(
            '%s.%s' % (type(exc).__module__, type(exc).__qualname__), 256),
        message=_diagnostic_text(exc, 2048),
        exception_code=_diagnostic_text(exception_code, 128),
        traceback_locations=tuple(locations),
    )


@dataclass(frozen=True)
class ScoredStableCandidate:
    """One already-stable physical pose variant awaiting strict MoveIt."""

    stable_candidate: StableCandidate
    variant_index: int
    latest_safety: SafetyGateInput
    soft_features: SoftCandidateFeatures
    score_weights: SoftScoreWeights
    evaluation_request_id: object
    evaluation_snapshot_stamp_sec: object
    evaluation_context_revision: object
    moveit_result: object = None
    final_score: object = None
    moveit_check_diagnostic: object = None

    def __post_init__(self):
        if not isinstance(self.stable_candidate, StableCandidate):
            raise TypeError('stable_candidate must be StableCandidate')
        variant_index = _validated_count(self.variant_index, 'variant_index')
        if variant_index not in (0, 1):
            raise ValueError('variant_index must be 0 or 1')
        if not isinstance(self.latest_safety, SafetyGateInput):
            raise TypeError('latest_safety must be SafetyGateInput')
        if not isinstance(self.soft_features, SoftCandidateFeatures):
            raise TypeError('soft_features must be SoftCandidateFeatures')
        if not isinstance(self.score_weights, SoftScoreWeights):
            raise TypeError('score_weights must be SoftScoreWeights')
        if not _valid_integer(self.evaluation_request_id, minimum=1):
            raise ValueError(
                'evaluation_request_id must be a positive integer'
            )
        evaluation_stamp = _finite_float(
            self.evaluation_snapshot_stamp_sec
        )
        if evaluation_stamp is None or evaluation_stamp <= 0.0:
            raise ValueError(
                'evaluation_snapshot_stamp_sec must be finite and positive'
            )
        if not _valid_context_revision(self.evaluation_context_revision):
            raise ValueError(
                'evaluation_context_revision must be an immutable revision'
            )
        if self.moveit_result is not None and not isinstance(
            self.moveit_result, MoveItResult
        ):
            raise TypeError('moveit_result must be MoveItResult or None')
        if self.moveit_check_diagnostic is not None and not isinstance(
            self.moveit_check_diagnostic, MoveItCheckDiagnostic
        ):
            raise TypeError('moveit_check_diagnostic must be MoveItCheckDiagnostic or None')
        final_score = self.final_score
        if final_score is not None:
            final_score = _required_finite(final_score, 'final_score')
            if self.moveit_result is None:
                raise ValueError('final_score requires a moveit_result')
        object.__setattr__(self, 'variant_index', variant_index)
        object.__setattr__(
            self, 'evaluation_request_id', int(self.evaluation_request_id)
        )
        object.__setattr__(
            self, 'evaluation_snapshot_stamp_sec', evaluation_stamp
        )
        object.__setattr__(self, 'final_score', final_score)

    @property
    def track_id(self):
        return self.stable_candidate.track_id

    @property
    def variant_quaternion_xyzw(self):
        direct = tuple(self.stable_candidate.quaternion_xyzw)
        if self.variant_index == 0:
            return direct
        return _quaternion_multiply_xyzw(
            direct, (0.0, 0.0, 1.0, 0.0)
        )

    @property
    def variant_approach_base_xyz(self):
        return tuple(self.stable_candidate.approach_base_xyz)

    @property
    def pre_moveit_score(self):
        return soft_candidate_cost(
            self.soft_features, self.score_weights
        ).total

    @property
    def payload(self):
        return self.stable_candidate.payload


@dataclass(frozen=True)
class BoundedMoveItSelection:
    selected: object
    checked: tuple
    reachable: tuple
    funnel: CandidateStageFunnel
    configured_top_n: int
    shortlist_count: int = 0
    terminated_early: bool = False
    termination_reason: str = ''


# Concise compatibility name for downstream callers.
MoveItSelection = BoundedMoveItSelection


def _clamped_top_n(value):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError('top_n must be an integer')
    try:
        converted = int(value)
    except (TypeError, ValueError, OverflowError):
        raise ValueError('top_n must be an integer')
    if converted != value:
        raise ValueError('top_n must be an integer')
    return min(_MOVEIT_TOP_N_MAX, max(3, converted))


def _safety_binding_gate(candidate):
    stable = candidate.stable_candidate
    safety = candidate.latest_safety
    center = _vector_values(stable.center_base_xyz, 3)
    tool0 = _vector_values(stable.tool0_position_xyz, 3)
    variant_quaternion = _vector_values(
        candidate.variant_quaternion_xyzw, 4, require_unit=True
    )
    variant_approach = _vector_values(
        candidate.variant_approach_base_xyz, 3, require_unit=True
    )
    if (
        center is None
        or tool0 is None
        or variant_quaternion is None
        or variant_approach is None
    ):
        return _gate_failure(
            'TRANSFORM_INVALID',
            'scored stable variant has invalid pose or direction vectors',
        )

    evidence_stamp = _finite_float(safety.snapshot_stamp_sec)
    evaluation_stamp = candidate.evaluation_snapshot_stamp_sec
    stable_stamp = _finite_float(stable.snapshot_stamp_sec)
    if (
        safety.request_id != candidate.evaluation_request_id
        or evidence_stamp is None
        or stable_stamp is None
        or abs(evidence_stamp - evaluation_stamp)
        > _SAFETY_STAMP_TOLERANCE_SEC
        or safety.snapshot_context_revision
        != candidate.evaluation_context_revision
        or candidate.evaluation_request_id < stable.request_id
        or evaluation_stamp + _SAFETY_STAMP_TOLERANCE_SEC < stable_stamp
    ):
        return _gate_failure(
            'SAFETY_EVIDENCE_STALE',
            'safety evidence request, stamp, or context is stale',
        )

    evidence_center = _vector_values(safety.center_base_xyz, 3)
    evidence_tool0 = _vector_values(safety.tool0_position_xyz, 3)
    evidence_quaternion = _vector_values(
        safety.quaternion_xyzw, 4, require_unit=True
    )
    evidence_approach = _vector_values(
        safety.approach_base_xyz, 3, require_unit=True
    )
    stable_width = _finite_float(stable.required_open_width_m)
    evidence_width = _finite_float(safety.required_open_width_m)
    identity_matches = (
        safety.target_epoch == stable.target_epoch
        and safety.target_track_id == stable.target_track_id
        and safety.track_id == stable.track_id
        and safety.variant_index == candidate.variant_index
    )
    pose_matches = (
        evidence_center is not None
        and evidence_tool0 is not None
        and evidence_quaternion is not None
        and evidence_approach is not None
        and _vector_close(
            evidence_center, center, _SAFETY_POSITION_TOLERANCE_M
        )
        and _vector_close(
            evidence_tool0, tool0, _SAFETY_POSITION_TOLERANCE_M
        )
        and _quaternion_close(evidence_quaternion, variant_quaternion)
        and _vector_close(
            evidence_approach,
            variant_approach,
            _SAFETY_DIRECTION_TOLERANCE,
        )
    )
    width_matches = (
        stable_width is not None
        and evidence_width is not None
        and abs(stable_width - evidence_width) <= _SAFETY_WIDTH_TOLERANCE_M
    )
    if not identity_matches or not pose_matches or not width_matches:
        return _gate_failure(
            'SAFETY_BINDING_MISMATCH',
            'safety evidence does not bind to the exact stable pose variant',
        )
    return GateDecision(ok=True, code='OK', reason='')


def _moveit_failure_code(result):
    if result.failure_code:
        return result.failure_code
    if not result.collision_free:
        return 'MOVEIT_COLLISION'
    if not result.within_joint_limits:
        return 'MOVEIT_JOINT_LIMIT'
    if not result.ik_valid:
        return 'MOVEIT_IK_FAILED'
    if not result.planning_success:
        return 'MOVEIT_PLANNING_FAILED'
    return 'MOVEIT_UNREACHABLE'


def _validated_moveit_result(result):
    if not isinstance(result, MoveItResult):
        return None
    hard_states = (
        result.collision_free,
        result.within_joint_limits,
        result.ik_valid,
        result.planning_success,
    )
    if type(result.reachable) is not bool:
        return None
    if not isinstance(result.reason, str):
        return None
    if not isinstance(result.failure_code, str) or not isinstance(
        result.evidence_code, str
    ):
        return None
    joint_path = _finite_float(result.joint_path_cost)
    joint_max_delta = _finite_float(result.joint_max_delta_rad)
    if (
        joint_path is None
        or joint_path < 0.0
        or joint_max_delta is None
        or joint_max_delta < 0.0
    ):
        return None
    failure_code = str(result.failure_code or '')
    evidence_code = str(result.evidence_code or '')
    if all(type(state) is bool for state in hard_states):
        if result.reachable != all(hard_states):
            return None
        derived_code = (
            ''
            if result.reachable
            else _moveit_failure_code(replace(result, failure_code=''))
        )
        if failure_code and failure_code != derived_code:
            return None
        failure_code = derived_code
        if evidence_code:
            return None
    elif all(state is None for state in hard_states):
        allowed_generic_failures = {
            'MOVEIT_UNREACHABLE',
            'MOVEIT_CHECK_ERROR',
            'MOVEIT_TIMEOUT',
            # Local observation qualification can reject an otherwise
            # planned path. These are rejection labels, never IK success or
            # structured collision evidence.
            'OBSERVATION_START_FOLLOWING_SUPPORT_INVALID',
            'OBSERVATION_FOLLOWING_SUPPORT_INVALID',
            'OBSERVATION_REFERENCE_UNAVAILABLE',
            'OBSERVATION_PLANNING_TIMEOUT',
            'OBSERVATION_SEARCH_INCOMPLETE',
        }
        if result.reachable:
            if (
                failure_code not in ('', 'OK')
                or evidence_code != 'STRICT_SERVICE_SUCCESS'
            ):
                return None
            failure_code = ''
        elif (
            failure_code not in allowed_generic_failures
            or evidence_code
        ):
            # Collision/joint-limit/IK labels require explicit structured
            # boolean evidence; diagnostic prose is never sufficient.
            return None
    else:
        return None
    return MoveItResult(
        reachable=result.reachable,
        joint_path_cost=joint_path,
        joint_max_delta_rad=joint_max_delta,
        reason=result.reason,
        collision_free=result.collision_free,
        within_joint_limits=result.within_joint_limits,
        ik_valid=result.ik_valid,
        planning_success=result.planning_success,
        failure_code=failure_code,
        evidence_code=evidence_code,
    )


def moveit_check_accounting(selection):
    """Separate checker invocation from a valid, conclusive check outcome.

    ``checked`` remains the compatibility ledger of attempted candidates.
    A valid service-error/timeout response is still not reachability evidence.
    """
    checked = tuple(getattr(selection, 'checked', ()) or ())
    counts = dict(attempted_count=len(checked), completed_count=0,
                  exception_count=0, invalid_result_count=0,
                  incomplete_result_count=0,
                  unchecked_count=max(0, int(getattr(selection, 'shortlist_count', 0))
                                      - len(checked)))
    incomplete_codes = {
        'MOVEIT_CHECK_ERROR', 'MOVEIT_TIMEOUT',
        'OBSERVATION_REFERENCE_UNAVAILABLE', 'OBSERVATION_PLANNING_TIMEOUT',
        'OBSERVATION_SEARCH_INCOMPLETE',
    }
    for candidate in checked:
        diagnostic = getattr(candidate, 'moveit_check_diagnostic', None)
        if isinstance(diagnostic, MoveItCheckDiagnostic):
            if diagnostic.kind == 'exception':
                counts['exception_count'] += 1
                continue
            if diagnostic.kind == 'invalid_result':
                counts['invalid_result_count'] += 1
                continue
        result = getattr(candidate, 'moveit_result', None)
        validation_input = result
        if isinstance(result, MoveItResult) and result.failure_code == 'MOVEIT_JOINT_DELTA_LIMIT':
            # This post-check limit is produced below, after a valid strict
            # result. Validate its negative result shape without changing it.
            validation_input = replace(result, failure_code='MOVEIT_UNREACHABLE')
        validated = _validated_moveit_result(validation_input)
        if validated is None:
            counts['invalid_result_count'] += 1
        elif validated.failure_code in incomplete_codes:
            counts['incomplete_result_count'] += 1
        else:
            counts['completed_count'] += 1
    return counts


def moveit_check_failure_summary(selection):
    """A bounded first-cause summary for the non-executable terminal."""
    for candidate in tuple(getattr(selection, 'checked', ()) or ()):
        diagnostic = getattr(candidate, 'moveit_check_diagnostic', None)
        if isinstance(diagnostic, MoveItCheckDiagnostic):
            label = diagnostic.exception_type or diagnostic.kind
            if diagnostic.exception_code:
                label += ' [%s]' % diagnostic.exception_code
            return '%s: %s' % (label, diagnostic.message[:320])
        result = getattr(candidate, 'moveit_result', None)
        if isinstance(result, MoveItResult) and result.failure_code in {
                'MOVEIT_CHECK_ERROR', 'MOVEIT_TIMEOUT',
                'OBSERVATION_REFERENCE_UNAVAILABLE', 'OBSERVATION_PLANNING_TIMEOUT',
                'OBSERVATION_SEARCH_INCOMPLETE'}:
            return '%s: %s' % (result.failure_code, _diagnostic_text(result.reason, 320))
    return 'checker did not return a valid conclusive MoveItResult'


def bounded_moveit_select(
    candidates,
    checker,
    top_n=5,
    max_joint_delta_rad=0.0,
    ranking_key=None,
    exhaustive=False,
    first_reachable_by_rank=False,
    continue_checking=None,
    continuation_stop_reason='MOVEIT_CHECK_BUDGET_EXHAUSTED',
    cancellation_exceptions=(),
):
    """Strictly check ranked, latest-hard-safe variants.

    ``top_n`` keeps the normal bounded preflight behavior.  Contact planning
    may request ``exhaustive=True`` because every input is already a bounded,
    deduplicated, stable and hard-safe variant; silently discarding the tail
    there can turn an unchecked candidate into a false "all unreachable"
    result.

    ``first_reachable_by_rank`` is for phases whose supplied ``ranking_key``
    is itself the final selection policy.  Candidates are strictly checked in
    that order and the first reachable result is therefore the exact optimum;
    checking any lower-ranked tail cannot change the decision.  This mode is
    deliberately incompatible with exhaustive checking and with the default
    post-MoveIt score selection.

    ``continue_checking`` is an optional fail-closed continuation gate checked
    immediately before each expensive MoveIt evaluation.  Returning ``False``
    leaves the unchecked tail explicitly unclassified while preserving every
    strict result already obtained.  This lets a caller reserve bounded
    downstream validity time without weakening any per-candidate gate.

    ``cancellation_exceptions`` names the caller's ownership-cancellation
    types. They propagate to that owner instead of becoming candidate errors;
    no cancellation is inferred from exception messages.
    """

    if not callable(checker):
        raise TypeError('checker must be callable')
    if (not isinstance(cancellation_exceptions, tuple)
            or any(not isinstance(kind, type) or not issubclass(kind, Exception)
                   for kind in cancellation_exceptions)):
        raise TypeError('cancellation_exceptions must be a tuple of Exception types')
    if ranking_key is not None and not callable(ranking_key):
        raise TypeError('ranking_key must be callable or None')
    if type(exhaustive) is not bool:
        raise TypeError('exhaustive must be a bool')
    if type(first_reachable_by_rank) is not bool:
        raise TypeError('first_reachable_by_rank must be a bool')
    if continue_checking is not None and not callable(continue_checking):
        raise TypeError('continue_checking must be callable or None')
    if not isinstance(continuation_stop_reason, str):
        raise TypeError('continuation_stop_reason must be a string')
    continuation_stop_reason = continuation_stop_reason.strip()
    if continue_checking is not None and not continuation_stop_reason:
        raise ValueError(
            'continuation_stop_reason must be non-empty when '
            'continue_checking is configured'
        )
    if first_reachable_by_rank and ranking_key is None:
        raise ValueError(
            'first_reachable_by_rank requires an explicit ranking_key'
        )
    if first_reachable_by_rank and exhaustive:
        raise ValueError(
            'first_reachable_by_rank is incompatible with exhaustive'
        )
    configured_top_n = _clamped_top_n(top_n)
    max_joint_delta = _finite_float(max_joint_delta_rad)
    if max_joint_delta is None or max_joint_delta < 0.0:
        raise ValueError('max_joint_delta_rad must be finite and non-negative')
    batch = tuple(candidates)
    if not all(isinstance(item, ScoredStableCandidate) for item in batch):
        raise TypeError('candidates must contain ScoredStableCandidate values')

    funnel = CandidateStageFunnel(input_count=len(batch))
    funnel.record_stage(
        'stable', entered=len(batch), passed=len(batch), rejected=0
    )

    hard_safe = []
    for candidate in batch:
        decision = mandatory_safety_gate(candidate.latest_safety)
        if decision.ok:
            decision = _safety_binding_gate(candidate)
        if decision.ok:
            hard_safe.append(candidate)
        else:
            funnel.record_rejection(
                decision.code, stage='hard_recheck'
            )
    funnel.record_stage(
        'hard_recheck',
        entered=len(batch),
        passed=len(hard_safe),
        rejected=len(batch) - len(hard_safe),
    )

    if ranking_key is None:
        ranking_key = lambda item: (
            item.pre_moveit_score,
            item.track_id,
            item.variant_index,
        )
    ranked = sorted(hard_safe, key=ranking_key)
    funnel.record_stage(
        'soft_ranked',
        entered=len(hard_safe),
        passed=len(ranked),
        rejected=0,
    )
    shortlist = tuple(ranked if exhaustive else ranked[:configured_top_n])
    funnel.record_stage(
        'moveit_shortlist',
        entered=len(ranked),
        passed=len(shortlist),
        rejected=len(ranked) - len(shortlist),
    )

    checked = []
    reachable = []
    continuation_stopped = False
    for candidate in shortlist:
        if continue_checking is not None:
            continue_decision = continue_checking()
            if type(continue_decision) is not bool:
                raise TypeError(
                    'continue_checking must return a bool'
                )
            if not continue_decision:
                continuation_stopped = True
                break
        try:
            raw_result = checker(candidate)
        except cancellation_exceptions:
            raise
        except Exception as exc:
            funnel.record_rejection(
                'MOVEIT_CHECK_ERROR', stage='moveit_reachable'
            )
            checked.append(replace(candidate, moveit_result=None, final_score=None,
                moveit_check_diagnostic=_moveit_exception_diagnostic(exc)))
            continue
        result = _validated_moveit_result(raw_result)
        if result is None:
            funnel.record_rejection(
                'MOVEIT_RESULT_INVALID', stage='moveit_reachable'
            )
            checked.append(replace(candidate, moveit_result=None, final_score=None,
                moveit_check_diagnostic=MoveItCheckDiagnostic(
                    kind='invalid_result',
                    message='checker returned a result outside the MoveItResult contract',
                    returned_type=_diagnostic_text('%s.%s' % (
                        type(raw_result).__module__, type(raw_result).__qualname__), 256))))
            continue
        evaluated = replace(candidate, moveit_result=result, moveit_check_diagnostic=None)
        checked.append(evaluated)
        if not result.reachable:
            funnel.record_rejection(
                _moveit_failure_code(result),
                stage='moveit_reachable',
            )
            continue
        if max_joint_delta > 0.0 and result.joint_max_delta_rad > max_joint_delta:
            limited_result = MoveItResult(
                reachable=False,
                joint_path_cost=result.joint_path_cost,
                joint_max_delta_rad=result.joint_max_delta_rad,
                reason=(
                    'joint_max_delta %.3frad exceeds configured limit %.3frad; %s'
                    % (result.joint_max_delta_rad, max_joint_delta, result.reason)
                ),
                failure_code='MOVEIT_JOINT_DELTA_LIMIT',
            )
            checked[-1] = replace(candidate, moveit_result=limited_result,
                                 moveit_check_diagnostic=None)
            funnel.record_rejection(
                _moveit_failure_code(limited_result),
                stage='moveit_reachable',
            )
            continue
        final_score = soft_candidate_cost(
            replace(
                candidate.soft_features,
                joint_path_cost=result.joint_path_cost,
                joint_max_delta_rad=result.joint_max_delta_rad,
            ),
            candidate.score_weights,
        ).total
        evaluated = replace(evaluated, final_score=final_score)
        checked[-1] = evaluated
        reachable.append(evaluated)
        if first_reachable_by_rank:
            break

    funnel.record_stage(
        'moveit_checked',
        entered=len(checked),
        passed=len(checked),
        rejected=0,
    )
    funnel.record_stage(
        'moveit_reachable',
        entered=len(checked),
        passed=len(reachable),
        rejected=len(checked) - len(reachable),
    )
    selected = None
    if reachable:
        selected = min(
            reachable,
            key=lambda item: (
                item.final_score,
                item.track_id,
                item.variant_index,
            ),
        )
    funnel.record_stage(
        'selected',
        entered=len(reachable),
        passed=1 if selected is not None else 0,
        rejected=len(reachable) - (1 if selected is not None else 0),
    )
    return BoundedMoveItSelection(
        selected=selected,
        checked=tuple(checked),
        reachable=tuple(reachable),
        funnel=funnel,
        configured_top_n=configured_top_n,
        shortlist_count=len(shortlist),
        terminated_early=bool(
            continuation_stopped
            or (
                first_reachable_by_rank
                and len(checked) < len(shortlist)
            )
        ),
        termination_reason=(
            continuation_stop_reason
            if continuation_stopped
            else (
                'FIRST_REACHABLE_BY_AUTHORITATIVE_RANK'
                if (
                    first_reachable_by_rank
                    and len(checked) < len(shortlist)
                )
                else ''
            )
        ),
    )


def _nonnegative_finite(value, name):
    converted = _finite_float(value)
    if converted is None or converted < 0.0:
        raise ValueError('{} must be finite and non-negative'.format(name))
    return converted


def _positive_integer(value, name):
    if isinstance(value, (bool, np.bool_)) or not isinstance(
        value, (int, np.integer)
    ):
        raise ValueError('{} must be a positive integer'.format(name))
    converted = int(value)
    if converted <= 0:
        raise ValueError('{} must be a positive integer'.format(name))
    return converted


def _execution_signature(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('execution signature must be a non-empty string')
    return value.strip()


def _execution_plan_id(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError('execution plan_id must be a non-empty string')
    return value.strip()


def _robot_active(value):
    if type(value) is not bool:
        raise ValueError('robot_active must be a bool')
    return value


@dataclass(frozen=True)
class PromotionDecision:
    """One pure lifecycle decision; it never carries a ROS message."""

    promote: bool
    code: str
    reason: str
    invalidate: bool = False

    def __post_init__(self):
        if type(self.promote) is not bool or type(self.invalidate) is not bool:
            raise ValueError('promotion flags must be bool values')
        if not isinstance(self.code, str) or not self.code:
            raise ValueError('promotion code must be a non-empty string')
        if not isinstance(self.reason, str):
            raise ValueError('promotion reason must be a string')


class ExecutionPlanController:
    """Pure Preview-to-Execution promotion policy.

    Lower scores are better.  The controller stores only immutable scalar
    lifecycle facts; ROS messages remain owned by the node publication layer.
    A positive decision is provisional until ``commit_execution`` is called
    after both execution-authority topics have been published successfully.
    """

    def __init__(
        self,
        replan_cooldown_sec=1.0,
        selection_hysteresis_ratio=0.12,
        candidate_consecutive_invalidations=2,
        replan_position_delta_m=0.012,
        replan_orientation_delta_deg=12.0,
        replan_target_drift_m=0.025,
    ):
        self.replan_cooldown_sec = _nonnegative_finite(
            replan_cooldown_sec, 'replan_cooldown_sec'
        )
        self.selection_hysteresis_ratio = _nonnegative_finite(
            selection_hysteresis_ratio, 'selection_hysteresis_ratio'
        )
        self.candidate_consecutive_invalidations = _positive_integer(
            candidate_consecutive_invalidations,
            'candidate_consecutive_invalidations',
        )
        self.replan_position_delta_m = _nonnegative_finite(
            replan_position_delta_m, 'replan_position_delta_m'
        )
        self.replan_orientation_delta_deg = _nonnegative_finite(
            replan_orientation_delta_deg,
            'replan_orientation_delta_deg',
        )
        self.replan_target_drift_m = _nonnegative_finite(
            replan_target_drift_m, 'replan_target_drift_m'
        )
        self.execution_plan_id = None
        self.execution_signature = None
        self.execution_score = None
        self.last_promotion_sec = None
        self.invalid_streak = 0
        self.explicit_replan_requested = False
        self._drift_replan_requested = False

    @staticmethod
    def _decision(promote, code, reason, invalidate=False):
        return PromotionDecision(
            promote=promote,
            code=code,
            reason=reason,
            invalidate=invalidate,
        )

    @property
    def has_execution(self):
        return self.execution_plan_id is not None

    @property
    def replacement_authorized(self):
        return bool(
            self.explicit_replan_requested
            or self._drift_replan_requested
            or self.invalid_streak
            >= self.candidate_consecutive_invalidations
        )

    def observe_preview(self, signature, score, now_sec, robot_active):
        signature = _execution_signature(signature)
        score = _required_finite(score, 'score')
        now_sec = _nonnegative_finite(now_sec, 'now_sec')
        robot_active = _robot_active(robot_active)
        if robot_active:
            return self._decision(
                False,
                'EXECUTION_FROZEN',
                'robot execution is active',
            )
        if not self.has_execution:
            return self._decision(
                True,
                'PROMOTE_INITIAL',
                'no valid execution plan exists',
            )

        if (
            signature == self.execution_signature
            and not self.explicit_replan_requested
            and not self._drift_replan_requested
        ):
            self.invalid_streak = 0
        if not self.replacement_authorized:
            return self._decision(
                False,
                'EXECUTION_HELD',
                'a valid execution plan already exists',
            )

        elapsed = now_sec - self.last_promotion_sec
        if elapsed < self.replan_cooldown_sec:
            return self._decision(
                False,
                'REPLAN_COOLDOWN',
                'execution-plan promotion cooldown has not elapsed',
            )

        if self.explicit_replan_requested:
            return self._decision(
                True,
                'PROMOTE_REPLAN',
                'explicit execution replan requested',
            )

        required_improvement = self.selection_hysteresis_ratio * max(
            abs(self.execution_score), _HYSTERESIS_SCORE_EPSILON
        )
        required_score = self.execution_score - required_improvement
        if score > required_score:
            return self._decision(
                False,
                'REPLAN_HYSTERESIS',
                'preview score does not improve enough to replace execution',
            )
        return self._decision(
            True,
            'PROMOTE_REPLAN',
            'authorized preview satisfies cooldown and hysteresis',
        )

    def observe_invalid(self, now_sec, robot_active=False):
        _nonnegative_finite(now_sec, 'now_sec')
        robot_active = _robot_active(robot_active)
        if not self.has_execution:
            return self._decision(
                False,
                'NO_EXECUTION',
                'no execution plan exists to invalidate',
            )
        self.invalid_streak += 1
        invalidated = (
            self.invalid_streak
            >= self.candidate_consecutive_invalidations
        )
        if robot_active:
            return self._decision(
                False,
                'EXECUTION_FROZEN',
                'robot execution is active',
                invalidate=invalidated,
            )
        if invalidated:
            return self._decision(
                False,
                'EXECUTION_INVALIDATED',
                'execution candidate failed consecutively',
                invalidate=True,
            )
        return self._decision(
            False,
            'EXECUTION_INVALID_PENDING',
            'execution candidate has not reached the invalidation threshold',
        )

    def observe_drift(
        self,
        *,
        position_delta_m=0.0,
        orientation_delta_deg=0.0,
        target_drift_m=0.0,
        now_sec,
        robot_active=False
    ):
        position_delta_m = _nonnegative_finite(
            position_delta_m, 'position_delta_m'
        )
        orientation_delta_deg = _nonnegative_finite(
            orientation_delta_deg, 'orientation_delta_deg'
        )
        target_drift_m = _nonnegative_finite(
            target_drift_m, 'target_drift_m'
        )
        _nonnegative_finite(now_sec, 'now_sec')
        robot_active = _robot_active(robot_active)
        if not self.has_execution:
            return self._decision(
                False,
                'NO_EXECUTION',
                'no execution plan exists to compare for drift',
            )
        exceeded = bool(
            position_delta_m > self.replan_position_delta_m
            or orientation_delta_deg > self.replan_orientation_delta_deg
            or target_drift_m > self.replan_target_drift_m
        )
        if not exceeded:
            self._drift_replan_requested = False
            return self._decision(
                False,
                'DRIFT_WITHIN_LIMIT',
                'preview and target drift remain within replan thresholds',
            )
        self.invalid_streak = max(
            self.invalid_streak,
            self.candidate_consecutive_invalidations,
        )
        self._drift_replan_requested = True
        if robot_active:
            return self._decision(
                False,
                'EXECUTION_FROZEN',
                'robot execution is active',
                invalidate=True,
            )
        return self._decision(
            False,
            'EXECUTION_DRIFTED',
            'preview or target drift exceeded a replan threshold',
            invalidate=True,
        )

    def request_replan(self, robot_active):
        robot_active = _robot_active(robot_active)
        if robot_active:
            return self._decision(
                False,
                'EXECUTION_FROZEN',
                'robot execution is active',
            )
        self.explicit_replan_requested = True
        return self._decision(
            False,
            'REPLAN_REQUESTED',
            'explicit execution replan requested',
        )

    def commit_execution(self, plan_id, signature, score, now_sec):
        plan_id = _execution_plan_id(plan_id)
        signature = _execution_signature(signature)
        score = _required_finite(score, 'score')
        now_sec = _nonnegative_finite(now_sec, 'now_sec')
        self.execution_plan_id = plan_id
        self.execution_signature = signature
        self.execution_score = score
        self.last_promotion_sec = now_sec
        self.invalid_streak = 0
        self.explicit_replan_requested = False
        self._drift_replan_requested = False

    def clear_execution(self):
        self.execution_plan_id = None
        self.execution_signature = None
        self.execution_score = None
        self.invalid_streak = 0
        self.explicit_replan_requested = False
        self._drift_replan_requested = False
