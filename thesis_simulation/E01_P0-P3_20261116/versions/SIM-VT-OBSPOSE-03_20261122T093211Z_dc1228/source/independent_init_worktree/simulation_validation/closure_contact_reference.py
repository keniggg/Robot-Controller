"""Finite source-following prediction for the separate no-lift phase.

The original pure contact-path arithmetic consumes actual prediction feedback.
It does not authenticate SDK feedback or supply a production motion lease.
Each physical sample still uses the existing ctrl-only rollout and checks.
"""
from copy import deepcopy
import math

POLICY = 'source_following_contact_closure_v1'
LEGACY = 'joint_target'
ORDER = ('opening', 'pregrasp', 'approach_reference_hold', 'approach',
         'grasp_reference_hold', 'grasp', 'support_preparation', 'closing')
HOLDS = ('approach_reference_hold', 'grasp_reference_hold')
CONTACTS = ('approach', 'grasp')


def integer(value, minimum=1):
    if type(value) is not int or value < minimum:
        raise ValueError('finite integral physical sample count required')
    return value


class Horizon:
    def __init__(self, nominal, maximum_contact_samples):
        from .closure_horizon import derive
        self.dt = float(nominal['timestep_sec'])
        original = nominal['segments']
        if nominal != derive(self.dt, [r['duration_sec'] for r in original[:4]], original[-1]['steps']):
            raise ValueError('unchanged nominal source-retimed horizon required')
        self.nominal = deepcopy(nominal)
        self.maximum_contact_samples = integer(maximum_contact_samples)
        self.rows = []
        source = {r['name']:r for r in original}
        for name in ORDER:
            limit = (math.ceil(2. / self.dt) if name in HOLDS else
                     None if name in CONTACTS else source[name]['steps'])
            self.rows.append(dict(name=name, limit_steps=limit, completed_steps=0))
        self.index = -1

    def bind(self, name, count, evidence):
        if name not in CONTACTS or not 1 <= integer(count) <= self.maximum_contact_samples:
            raise ValueError('contact reference exceeds original finite sample bound')
        row = self.rows[ORDER.index(name)]
        if row['limit_steps'] is not None or self.index >= ORDER.index(name):
            raise ValueError('contact reference already bound or executing')
        if not isinstance(evidence, dict) or not {'nominal', 'command', 'stable_capture', 'path_checks'} <= set(evidence):
            raise ValueError('original checked contact reference evidence required')
        if evidence['path_checks'].get('failure') is not None or evidence['path_checks'].get('dynamic_state_mutated') is not False:
            raise ValueError('contact reference checks failed')
        row.update(limit_steps=count, reference=deepcopy(evidence))

    def before(self, phase):
        if phase not in ORDER:
            raise ValueError('unplanned physical phase')
        index = ORDER.index(phase)
        if index != self.index:
            if index != self.index+1:
                raise ValueError('physical phases skipped or reversed')
            if self.index >= 0:
                previous = self.rows[self.index]
                if (previous['completed_steps'] < 1 or
                    (previous['name'] not in HOLDS and previous['completed_steps'] != previous['limit_steps'])):
                    raise ValueError('previous physical segment incomplete')
            self.index = index
        row = self.rows[index]
        if row['limit_steps'] is None or row['completed_steps'] >= row['limit_steps']:
            raise ValueError('no remaining declared physical samples')

    def consumed(self, phase):
        if self.index != ORDER.index(phase):
            raise ValueError('physical sample owner differs')
        self.rows[self.index]['completed_steps'] += 1

    def report(self):
        return dict(policy=POLICY, timestep_sec=self.dt, nominal_horizon=deepcopy(self.nominal),
                    maximum_contact_samples=self.maximum_contact_samples,
                    stationary_wait_limit_sec=2., segments=deepcopy(self.rows),
                    total_steps=sum(r['limit_steps'] or 0 for r in self.rows),
                    completed_steps=sum(r['completed_steps'] for r in self.rows))


def validate(horizon, *, actual_steps, simulation_time_sec, close_samples,
             maximum_contact_samples, check_references=True):
    """Reconstruct counts and verify the two original checked path records."""
    if horizon.get('policy') != POLICY or horizon.get('stationary_wait_limit_sec') != 2.:
        raise ValueError('source contact horizon policy differs')
    if horizon.get('maximum_contact_samples') != integer(maximum_contact_samples):
        raise ValueError('original source contact sample bound differs')
    counter = Horizon(horizon['nominal_horizon'], maximum_contact_samples)
    rows = horizon['segments']
    if [r.get('name') for r in rows] != list(ORDER):
        raise ValueError('ordered complete contact phases required')
    for row in rows:
        name = row['name'];count = integer(row['completed_steps'])
        if name in CONTACTS:
            counter.bind(name, row['limit_steps'], row['reference'])
            evidence = row['reference']
            capture = evidence['stable_capture']
            sampler = capture['original_bounded_sampler']
            if (sampler.get('passed') is not True or
                sampler.get('original_function_code_reused') is not True or
                sampler.get('original_stationary_guard_unchanged') is not True or
                sampler.get('simulation_wait_sec', float('inf')) > 2.+1e-9):
                raise ValueError('original actual stationary feedback required')
            if evidence['source_derivation'].get('nominal_times_and_derivatives_preserved') is not True:
                raise ValueError('source contact derivation timing changed')
            if check_references:
                from .evidence import checked_path
                for ref in (evidence['nominal'], evidence['command'], evidence['path_checks']['trace']):
                    checked_path(ref)
        counter.before(name)
        expected = counter.rows[counter.index]
        if row['limit_steps'] != expected['limit_steps'] or count > expected['limit_steps']:
            raise ValueError('physical count exceeds bound')
        if name not in HOLDS and count != expected['limit_steps']:
            raise ValueError('physical segment is incomplete')
        expected['completed_steps'] = count
    if horizon != counter.report():
        raise ValueError('horizon summary does not reconstruct')
    if (integer(actual_steps) != horizon['completed_steps'] or
        any(rows[ORDER.index(n)]['completed_steps'] != integer(close_samples)
            for n in ('support_preparation', 'closing'))):
        raise ValueError('actual closure samples differ')
    if (type(simulation_time_sec) not in (int, float) or not math.isfinite(simulation_time_sec) or
        not math.isclose(simulation_time_sec, actual_steps*horizon['timestep_sec'], rel_tol=1e-9, abs_tol=1e-8)):
        raise ValueError('actual source clock differs from step count')
    return True


def rollout_class():
    from .a_twin_evaluator import _Rollout, PredictionStop
    from .evidence import write_new

    class SourceContactRollout(_Rollout):
        def prepare_closure_horizon(self, waypoints):
            prepared = super().prepare_closure_horizon(waypoints)
            self.contact_counter = Horizon(self.simulation_horizon, self.engine.MAX_DYNAMIC_LIFT_SAMPLES)
            (self.output/'simulation_horizon.json').rename(self.output/'nominal_joint_target_horizon.json')
            self.simulation_horizon = self.contact_counter.report()
            return prepared

        def segment(self, final, seconds, phase, allow_finger=False):
            if phase not in CONTACTS:
                return super().segment(final, seconds, phase, allow_finger=allow_finger)
            if allow_finger:
                raise PredictionStop('MUJOCO_CONTACT_FAILED', 'contact before closure is forbidden')
            def prepared(commands, evidence):
                self.contact_counter.bind(phase, len(commands), evidence)
                self.simulation_horizon = self.contact_counter.report()
            index = self.engine.TRAJECTORY_NAMES.index(phase)
            return self.contact_reference_diagnostic(phase, self.p['trajectory'][index],
                                                     final[:6], on_prepared=prepared)

        def advance(self, targets, phase, *, allow_finger=False):
            self.contact_counter.before(phase)
            before = self.steps
            try:
                return super().advance(targets, phase, allow_finger=allow_finger)
            finally:
                # The rejecting final sample is still a real physical step.
                if self.steps == before+1:
                    self.contact_counter.consumed(phase)
                    self.simulation_horizon['segments'][self.contact_counter.index]['completed_steps'] += 1
                    self.simulation_horizon['completed_steps'] += 1

        def close(self):
            super().close()
            if hasattr(self, 'contact_counter'):
                write_new(self.output/'simulation_horizon.json', self.simulation_horizon)
    return SourceContactRollout
