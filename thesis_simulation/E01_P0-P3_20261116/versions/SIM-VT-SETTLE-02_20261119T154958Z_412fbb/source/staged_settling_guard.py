"""Offline contract checker for a hypothetical settling sample stream.

No simulator, controller, device, file restore, or motion authorization is
implemented here. Source-pinned production checks remain independent. Test
fixtures cannot be evaluated without the explicit allow_test_fixture switch.
"""
from dataclasses import dataclass
from math import atan2, hypot, isfinite, pi
import re
from typing import Optional, Tuple

DT_S = .002
STILL_INTERVALS = 100                 # 0.200 s on the original clock
LINEAR_LIMIT_M_S = .00125
ANGULAR_LIMIT_RAD_S = .03030029084417448  # parent frozen value, reported as 0.03030
HISTORICAL_CENTER_LIMIT_M = .00025    # record only; not used as a new bound
EXPECTED_PAIR = frozenset(("target_obb", "carton_work_support_geom"))
BOUND_NAMES = frozenset((
    "horizontal_m", "down_m", "up_m", "orientation_rad", "support_clearance_m",
    "support_penetration_m", "first_support_step", "window_position_diameter_m",
    "force_up_min_n",
))


def _sha(value):
    return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{64}", value) is not None


def _real(value):
    try:
        return type(value) in (float, int) and isfinite(value)
    except OverflowError:
        return False


def _vec(value, length):
    return isinstance(value, tuple) and len(value) == length and all(_real(x) for x in value)


def _norm(vector):
    return hypot(*vector)


@dataclass(frozen=True)
class Policy:
    mode: str                        # VERIFIED_BOUND_INPUTS or TEST_FIXTURE
    model_sha256: str
    scene_sha256: str
    fixture_sha256: str
    initial_state_sha256: str
    horizontal_m: float
    down_m: float
    up_m: float
    orientation_rad: float
    support_clearance_m: float
    support_penetration_m: float
    first_support_step: int
    window_position_diameter_m: float
    force_up_min_n: float
    bound_sources: Tuple[Tuple[str, str], ...]  # review provenance, not a signature
    max_steps: int = 500             # inherited ceiling only


@dataclass(frozen=True)
class Contact:
    geom1: str
    geom2: str
    distance_m: float
    efc_address: int
    solver_contact_constraint: bool  # actual type/address evidence from trusted owner
    normal_force_n: float
    normal_up_dot: float             # world projection, support towards target
    position_inside_support_region: bool


@dataclass(frozen=True)
class Sample:
    run_id: str
    step: int
    t_s: float
    position_m: Tuple[float, ...]
    orientation_wxyz: Tuple[float, ...]
    linear_m_s: Tuple[float, ...]
    angular_rad_s: Tuple[float, ...]
    footprint_clearance_m: float     # signed minimum margin of full projected target
    contacts: Tuple[Contact, ...]    # must account for all contacts on exact support pair
    collision_clear: bool            # unchanged original classifier, not inferred here
    robot_guards_clear: bool         # unchanged independent controls, limits, watchdogs
    reference_unchanged: bool
    finite_and_numerically_normal: bool
    state_sha256: str                # source evidence identity, not computed here


@dataclass(frozen=True)
class Result:
    phase: str
    reason: str
    step: Optional[int] = None
    horizontal_m: Optional[float] = None
    vertical_m: Optional[float] = None  # signed, z-up; negative is downward
    angle_rad: Optional[float] = None
    center_displacement_m: Optional[float] = None
    historical_limit_exceeded: Optional[bool] = None
    window_s: float = 0.
    window_position_diameter_m: float = 0.
    support_up_n: float = 0.
    support_penetration_m: float = 0.
    terminal_state_sha256: Optional[str] = None


def _policy_reason(policy, allow_fixture):
    if not isinstance(policy, Policy) or not (
        policy.mode == "VERIFIED_BOUND_INPUTS" or (
            allow_fixture is True and policy.mode == "TEST_FIXTURE"
        )
    ):
        return "STAGED_POLICY_UNAVAILABLE"
    if not all(_sha(getattr(policy, k)) for k in (
        "model_sha256", "scene_sha256", "fixture_sha256", "initial_state_sha256"
    )):
        return "STAGED_POLICY_SOURCE_IDENTITY_INVALID"
    if (not isinstance(policy.bound_sources, tuple)
            or len(policy.bound_sources) != len(BOUND_NAMES)
            or any(not isinstance(item, tuple) or len(item) != 2
                   or not isinstance(item[0], str) or not _sha(item[1])
                   for item in policy.bound_sources)
            or {x[0] for x in policy.bound_sources} != BOUND_NAMES):
        return "STAGED_POLICY_BOUND_PROVENANCE_MISSING"
    for name in BOUND_NAMES - {"first_support_step"}:
        value = getattr(policy, name)
        if not _real(value) or value < 0:
            return "STAGED_POLICY_BOUND_INVALID"
    if (not 0 < policy.orientation_rad <= pi
            or type(policy.max_steps) is not int or not 0 < policy.max_steps <= 500
            or type(policy.first_support_step) is not int
            or not 0 < policy.first_support_step <= policy.max_steps):
        return "STAGED_POLICY_BOUND_INVALID"
    return None


def _distance(a, b):
    return _norm(tuple(x - y for x, y in zip(a, b)))


def _angle(q, r):
    # Short-arc distance on unit quaternions. q and -q denote the same pose.
    if sum(x * y for x, y in zip(q, r)) < 0:
        q = tuple(-x for x in q)
    return 4 * atan2(_distance(q, r), _norm(tuple(x + y for x, y in zip(q, r))))


def _valid_sample(s):
    return (
        isinstance(s, Sample) and type(s.step) is int and s.step >= 0
        and all(_real(x) for x in (s.t_s, s.footprint_clearance_m))
        and _vec(s.position_m, 3) and _vec(s.orientation_wxyz, 4)
        and _vec(s.linear_m_s, 3) and _vec(s.angular_rad_s, 3)
        and 1. - 1e-10 <= _norm(s.orientation_wxyz) <= 1. + 1e-10
        and all(type(getattr(s, k)) is bool for k in (
            "collision_clear", "robot_guards_clear", "reference_unchanged",
            "finite_and_numerically_normal"))
        and isinstance(s.contacts, tuple) and _sha(s.state_sha256)
    )


class Checker:
    """Only follows an independently identified, contiguous source from step zero."""

    def __init__(self, policy, *, source_model_sha256, source_scene_sha256,
                 source_fixture_sha256, source_run_id, allow_test_fixture=False):
        reason = _policy_reason(policy, allow_test_fixture)
        if reason is None and (source_model_sha256, source_scene_sha256, source_fixture_sha256) != (
            policy.model_sha256, policy.scene_sha256, policy.fixture_sha256
        ):
            reason = "STAGED_SOURCE_IDENTITY_MISMATCH"
        if reason is None and (not isinstance(source_run_id, str) or not source_run_id.strip()):
            reason = "STAGED_SOURCE_IDENTITY_MISMATCH"
        self.run_id = source_run_id
        self.policy = policy
        self.result = Result("BLOCKED" if reason else "PREPARATION_SETTLING",
                             reason or "WAITING_FOR_BASELINE")
        self.baseline = None
        self.previous_step = None
        self.had_support = False
        self.window = []
        self.diameter = 0.

    def _fail(self, reason, **evidence):
        self.result = Result("BLOCKED", reason, **evidence)
        return self.result

    def observe(self, s):
        if self.result.phase in ("BLOCKED", "STATIONARY_QUALIFIED"):
            return self.result
        if not _valid_sample(s):
            return self._fail("INVALID_OR_NONFINITE_SAMPLE")
        if s.run_id != self.run_id:
            return self._fail("STAGED_SAMPLE_RUN_ID_MISMATCH", step=s.step)
        if (s.step != (0 if self.previous_step is None else self.previous_step + 1)
                or abs(s.t_s - s.step * DT_S) > 1e-12):
            return self._fail("INVALID_OR_DISCONTINUOUS_CLOCK", step=s.step)
        self.previous_step = s.step
        if self.baseline is None:
            if s.state_sha256 != self.policy.initial_state_sha256 or s.contacts:
                return self._fail("STAGED_INITIAL_STATE_IDENTITY_OR_CONTACT_MISMATCH", step=s.step)
            self.baseline = s
        b = self.baseline
        p = self.policy
        displacement = tuple(x - y for x, y in zip(s.position_m, b.position_m))
        horizontal = hypot(*displacement[:2])
        vertical = displacement[2]
        angle = _angle(s.orientation_wxyz, b.orientation_wxyz)
        center = _norm(displacement)
        if not all(isfinite(v) for v in (horizontal, vertical, angle, center)):
            return self._fail("NUMERICAL_STATE_FAILURE", step=s.step)
        evidence = dict(step=s.step, horizontal_m=horizontal, vertical_m=vertical,
                        angle_rad=angle, center_displacement_m=center,
                        historical_limit_exceeded=center > HISTORICAL_CENTER_LIMIT_M)
        if not s.finite_and_numerically_normal:
            return self._fail("NUMERICAL_STATE_FAILURE", **evidence)
        if not s.robot_guards_clear or not s.reference_unchanged:
            return self._fail("ORIGINAL_ROBOT_GUARD_OR_REFERENCE_FAILURE", **evidence)
        if not s.collision_clear:
            return self._fail("FORBIDDEN_COLLISION", **evidence)
        if s.footprint_clearance_m < p.support_clearance_m:
            return self._fail("OUTSIDE_FINITE_SUPPORT_REGION", **evidence)
        if horizontal > p.horizontal_m:
            return self._fail("HORIZONTAL_DRIFT", **evidence)
        if not -p.down_m <= vertical <= p.up_m:
            return self._fail("VERTICAL_BOUND", **evidence)
        if angle > p.orientation_rad:
            return self._fail("ORIENTATION_BOUND", **evidence)
        if s.step > p.max_steps:
            return self._fail("STEP_BUDGET_EXHAUSTED", **evidence)

        support_up = depth = 0.
        visited_constraints = set()
        for c in s.contacts:
            if (not isinstance(c, Contact) or not isinstance(c.geom1, str)
                    or not isinstance(c.geom2, str)
                    or frozenset((c.geom1, c.geom2)) != EXPECTED_PAIR
                    or not all(_real(x) for x in (c.distance_m, c.normal_force_n, c.normal_up_dot))
                    or not -1 <= c.normal_up_dot <= 1 or c.normal_force_n < 0
                    or type(c.efc_address) is not int
                    or type(c.solver_contact_constraint) is not bool
                    or type(c.position_inside_support_region) is not bool):
                return self._fail("INVALID_SUPPORT_PAIR_OR_EVIDENCE", **evidence)
            if not c.position_inside_support_region:
                return self._fail("CONTACT_OUTSIDE_SUPPORT_REGION", **evidence)
            depth = max(depth, -c.distance_m)
            if c.efc_address >= 0 and c.solver_contact_constraint and c.distance_m <= 0.:
                if c.efc_address in visited_constraints:
                    return self._fail("DUPLICATE_SUPPORT_CONSTRAINT_EVIDENCE", **evidence)
                visited_constraints.add(c.efc_address)
                support_up += c.normal_force_n * c.normal_up_dot
        if not isfinite(support_up):
            return self._fail("NUMERICAL_SUPPORT_FORCE_FAILURE", **evidence)
        evidence.update(support_up_n=support_up, support_penetration_m=depth)
        if depth > p.support_penetration_m:
            return self._fail("EXCESS_SUPPORT_PENETRATION", **evidence)
        supported = support_up > p.force_up_min_n
        if not supported and self.had_support:
            return self._fail("SUPPORT_LOST_AFTER_ESTABLISHMENT", **evidence)
        if not supported and s.contacts:
            return self._fail("NO_SOLVED_UPWARD_SUPPORT", **evidence)
        if not supported and s.step >= p.first_support_step:
            return self._fail("SUPPORT_NOT_ESTABLISHED_BY_DEADLINE", **evidence)

        self.had_support |= supported
        slow = supported and _norm(s.linear_m_s) <= LINEAR_LIMIT_M_S and (
            _norm(s.angular_rad_s) <= ANGULAR_LIMIT_RAD_S
        )
        if slow:
            self.diameter = max([self.diameter] + [
                _distance(s.position_m, other.position_m) for other in self.window
            ])
            if self.diameter > p.window_position_diameter_m:
                self.window = []
                # Preserve the measured failed diameter in the trace; a new
                # candidate window can start only at the next genuine sample.
                self.result = Result("PREPARATION_SETTLING", "STABLE_WINDOW_DRIFT",
                                     window_position_diameter_m=self.diameter, **evidence)
                self.diameter = 0.
                return self.result
            self.window.append(s)
            intervals = s.step - self.window[0].step
            phase = ("STATIONARY_QUALIFIED" if intervals >= STILL_INTERVALS
                     else "STATIONARY_QUALIFICATION")
            self.result = Result(phase, "WINDOW_COMPLETE" if intervals >= STILL_INTERVALS
                                 else "WINDOW_INCOMPLETE", window_s=intervals * DT_S,
                                 window_position_diameter_m=self.diameter,
                                 terminal_state_sha256=s.state_sha256 if intervals >= STILL_INTERVALS
                                 else None, **evidence)
        else:
            self.window = []
            self.diameter = 0.
            self.result = Result("PREPARATION_SETTLING", "SPEED_ABOVE_LIMIT" if supported
                                 else "WAITING_FOR_SUPPORT", **evidence)
        if s.step == p.max_steps and self.result.phase != "STATIONARY_QUALIFIED":
            return self._fail("STEP_BUDGET_EXHAUSTED", window_s=self.result.window_s,
                              window_position_diameter_m=self.result.window_position_diameter_m,
                              **evidence)
        return self.result

    def screen_restore_candidate(self, *, source_run_id, source_step, state_sha256, model_sha256,
                                 scene_sha256, fixture_sha256):
        """Identity screen only. No restore, contact acceptance, FCL or permit."""
        if self.result.phase != "STATIONARY_QUALIFIED":
            return "RESTORE_SOURCE_NOT_QUALIFIED"
        if (source_run_id != self.run_id or type(source_step) is not int or self.result.step != source_step
                or self.result.terminal_state_sha256 != state_sha256
                or (model_sha256, scene_sha256, fixture_sha256) != (
                    self.policy.model_sha256, self.policy.scene_sha256, self.policy.fixture_sha256
                )):
            return "RESTORE_SOURCE_IDENTITY_MISMATCH"
        return "OFFLINE_IDENTITY_ONLY_REQUIRES_ORIGINAL_RUNTIME_REVALIDATION"
