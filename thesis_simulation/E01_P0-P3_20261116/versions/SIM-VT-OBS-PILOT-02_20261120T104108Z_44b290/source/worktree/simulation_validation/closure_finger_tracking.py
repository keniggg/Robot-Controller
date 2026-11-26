"""Opt-in physical-phase error measurement; never contact or task authority."""
from collections import Counter
import math

STRICT = 'strict'
POLICY = 'dynamic_closure_measurement_v1'
LIMIT_M = .001
DYNAMIC_PHASES = ('COMPLIANT_CLOSE', 'HOLDING')


def validate_scope(args):
    policy = getattr(args, 'closure_finger_tracking_policy', STRICT)
    if policy not in (STRICT, POLICY):
        raise ValueError('unknown closure finger tracking policy')
    if policy == STRICT:
        return policy
    if not (getattr(args, 'closure_phase_study', False) is True
            and getattr(args, 'closure_phase_qualification', None)
            and getattr(args, 'virtual_execution', False) is True
            and getattr(args, 'task_clock', None) == 'physics'
            and type(getattr(args, 'rounds', None)) is int and args.rounds == 1
            and getattr(args, 'qualify_stability', False) is True
            and getattr(args, 'production_graph_config', None)
            and not getattr(args, 'audit_only', False)
            and not getattr(args, 'initial_checkpoint', None)
            and not getattr(args, 'trajectory_component', None)
            and not getattr(args, 'motion_stage', None)
            and not getattr(args, 'main_motion_speed_component', None)):
        raise ValueError('finger error measurement requires one qualified isolated physical-time closure task')
    return policy


class Tracking:
    """Record the unchanged predicate for every physical measurement row."""
    def __init__(self, *, timestep_sec, limit_m=LIMIT_M):
        if (type(timestep_sec) not in (int, float) or not math.isfinite(timestep_sec)
                or not 0. < timestep_sec <= .02 or limit_m != LIMIT_M):
            raise ValueError('original finite physical step and exact 1mm criterion required')
        self.dt = float(timestep_sec)
        self.samples = 0
        self.closing_samples = 0
        self.crossings = 0
        self.deferred_crossings = 0
        self.phase_counts = Counter()
        self.first_crossing = None
        self.peak = None
        self.last = None

    @property
    def strict_passed(self):
        return self.crossings == 0

    def observe(self, *, step, simulation_time_sec, phase, error_m):
        if type(step) is not int or step != self.samples + 1:
            raise ValueError('contiguous actual physical measurement steps required')
        if (type(simulation_time_sec) not in (int, float)
                or not math.isfinite(simulation_time_sec)
                or not math.isclose(simulation_time_sec, step * self.dt, rel_tol=1e-9, abs_tol=1e-8)
                or type(error_m) not in (int, float) or not math.isfinite(error_m) or error_m < 0.
                or not isinstance(phase, str) or not phase):
            raise ValueError('finite original physical finger error/time/phase required')
        dynamic = phase in DYNAMIC_PHASES
        exceeded = error_m > LIMIT_M
        row = dict(physical_step=step, simulation_time_sec=simulation_time_sec, phase=phase,
            error_m=error_m, original_limit_m=LIMIT_M, strict_predicate_exceeded=exceeded,
            measurement_only=dynamic, applied_finger_stop=bool(exceeded and not dynamic))
        self.samples += 1
        self.closing_samples += int(dynamic)
        self.phase_counts[phase] += 1
        self.crossings += int(exceeded)
        self.deferred_crossings += int(exceeded and dynamic)
        if exceeded and self.first_crossing is None:
            self.first_crossing = dict(row)
        if self.peak is None or error_m > self.peak['error_m']:
            self.peak = dict(row)
        self.last = row
        return dict(row)

    def report(self, *, physical_steps, world_checked_steps, world_closing_steps):
        counters = (physical_steps, world_checked_steps, world_closing_steps)
        if any(type(v) is not int or v < 0 for v in counters):
            raise ValueError('actual owner/world integer counts required')
        complete = (self.samples > 0 and self.samples == physical_steps == world_checked_steps
            and self.closing_samples == world_closing_steps)
        counterfactual = False if self.crossings else True if complete else None
        return dict(kind='independent_dynamic_closure_finger_error_measurement', policy=POLICY,
            original_limit_m=LIMIT_M, measurement_only_phases=list(DYNAMIC_PHASES),
            checked_steps=self.samples, closing_steps=self.closing_samples,
            actual_physical_steps=physical_steps, world_checked_steps=world_checked_steps,
            world_closing_steps=world_closing_steps,
            complete_physical_row_coverage=self.samples == physical_steps,
            world_count_agreement=(self.samples == world_checked_steps
                and self.closing_samples == world_closing_steps),
            phase_counts=dict(self.phase_counts), first_crossing=self.first_crossing,
            peak_error_sample=self.peak, last_sample=self.last,
            strict_exceeding_steps=self.crossings,
            measurement_only_exceeding_steps=self.deferred_crossings,
            observed_finger_predicate_passed=self.strict_passed,
            counterfactual_strict_finger_predicate_passed=counterfactual,
            counterfactual_finger_failure_code=None if self.strict_passed else 'FINGER_TRACKING_ERROR',
            stability_qualification_eligible=bool(complete and self.strict_passed),
            contact_verified=False, endpoint_issued=False, simulation_phase_success=None,
            hardware_connected=False, full_task_success=None, lift_tested=False)
