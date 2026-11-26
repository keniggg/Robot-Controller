"""Finite closure step budget derived from the actual source-retimed path.

This policy applies only to the explicitly selected independent closure phase.
It changes neither trajectory timing nor the original prediction wall deadline.
"""
import math

POLICY = 'source_retimed_closure_step_budget_v1'
SEGMENTS = ('opening', 'pregrasp', 'approach', 'grasp', 'support_preparation', 'closing')


def positive(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.:
        raise ValueError('positive finite trajectory timing required')
    return float(value)


def derive(timestep, durations, close_samples):
    dt = positive(timestep)
    if len(durations) != 4 or type(close_samples) is not int or close_samples < 1:
        raise ValueError('opening, three arm segments and finite closure samples required')
    rows = [dict(name=name, duration_sec=positive(duration),
                 steps=math.ceil(positive(duration)/dt))
            for name, duration in zip(SEGMENTS[:4], durations)]
    rows += [dict(name=name, duration_sec=close_samples*dt, steps=close_samples)
             for name in SEGMENTS[4:]]
    total = sum(row['steps'] for row in rows)
    seconds = total*dt
    if not math.isfinite(seconds) or total >= 2**53:
        raise ValueError('trajectory step budget cannot be represented exactly')
    return dict(policy=POLICY, timestep_sec=dt, segments=rows, total_steps=total,
                required_simulation_time_sec=seconds)


def validate(horizon, *, actual_steps, simulation_time_sec, close_samples):
    """Bind a successful trace to every planned segment, including rounding."""
    rows = horizon['segments']
    if [row['name'] for row in rows] != list(SEGMENTS):
        raise ValueError('complete ordered closure horizon required')
    expected = derive(horizon['timestep_sec'], [row['duration_sec'] for row in rows[:4]], close_samples)
    if horizon != expected:
        raise ValueError('closure horizon differs from source segment step counts')
    if type(actual_steps) is not int or actual_steps != expected['total_steps']:
        raise ValueError('physical steps differ from derived closure horizon')
    elapsed = positive(simulation_time_sec)
    if not math.isclose(elapsed, expected['required_simulation_time_sec'], rel_tol=1e-9, abs_tol=1e-8):
        raise ValueError('simulation clock differs from actual physical step budget')
    return True
