"""Fail-closed swept clearance for piecewise affine joint-coordinate paths."""

import math
from dataclasses import dataclass
from time import monotonic

import numpy as np


@dataclass(frozen=True)
class PairGap:
    """Independent lower bound and optional explicit penetration evidence."""

    clearance_lower_m: float
    penetration_m: float = 0.0
    evidence: str = ""


@dataclass(frozen=True)
class PairMotion:
    name: str
    translation_bound_per_coordinate: tuple


def swept_check(knots, pairs, measure, *, margin_m, numerical_allowance_m,
                max_depth, max_queries, timeout_s, clock=monotonic):
    """Cover [0,1] for every segment with a lower bound at every subinterval.

    For a pair with midpoint lower bound d and shape-motion weights w, every
    clearance in that interval is at least d - w·abs(q_b-q_a)/2. Each term
    bounds the Hausdorff motion of one of the shapes. Pointwise measurements
    are used for rejection evidence or to anchor that inequality.
    """
    earliest = clock()
    queries = 0
    safe_intervals = 0
    greatest_motion = 0.0
    minimum_clearance = None
    trace = []
    proof = []

    def finish(status, reason, witness=None):
        return {
            "status": status, "reason": reason, "witness": witness,
            "minimum_collision_clearance": minimum_clearance if status == "PASS" else None,
            "collision_uncertainty_margin": margin_m,
            "numerical_allowance_m": numerical_allowance_m,
            "maximum_pair_motion_bound_m": greatest_motion,
            "query_count": queries, "certified_interval_count": safe_intervals,
            "sample_trace": trace, "interval_proof": proof,
        }

    if (not pairs or len({p.name for p in pairs}) != len(pairs)
            or len(knots) < 2 or not all(math.isfinite(t) and np.isfinite(q).all() for t, q in knots)
            or any(b[0] <= a[0] for a, b in zip(knots, knots[1:]))
            or not all(math.isfinite(v) and v > 0 for v in (margin_m, numerical_allowance_m, timeout_s))
            or max_queries < 1 or max_depth < 0):
        return finish("INVALID", "COLLISION_DATA_MISSING_OR_INVALID")
    weights = np.asarray([p.translation_bound_per_coordinate for p in pairs], dtype=float)
    if (weights.shape != (len(pairs), len(knots[0][1]))
            or not np.isfinite(weights).all() or (weights < 0).any()
            or any(q.shape != knots[0][1].shape for _, q in knots)):
        return finish("INVALID", "COLLISION_DATA_MISSING_OR_INVALID")

    def deadline():
        return queries >= max_queries or clock() - earliest >= timeout_s

    def observe(t, q):
        nonlocal queries
        if deadline():
            return finish("BLOCKED", "PATH_TIMEOUT"), None
        result = measure(q)
        queries += 1
        if clock() - earliest >= timeout_s:
            return finish("BLOCKED", "PATH_TIMEOUT"), None
        if result is None or len(result) != len(pairs):
            return finish("BLOCKED", "COLLISION_DATA_MISSING"), None
        if not all(isinstance(item, PairGap) and math.isfinite(item.clearance_lower_m)
                   and math.isfinite(item.penetration_m) and item.penetration_m >= 0 for item in result):
            return finish("BLOCKED", "COLLISION_DATA_MISSING"), None
        values = np.asarray([item.clearance_lower_m for item in result])
        limiting = int(np.argmin(values))
        trace.append({"time_s": t, "pointwise_lower_m": float(values[limiting]),
                      "limiting_pair": pairs[limiting].name})
        return None, (values, result)

    def reject_collision(t, gaps, label):
        for k, item in enumerate(gaps):
            if item.penetration_m > numerical_allowance_m:
                return finish("COLLISION", label, {
                    "time_s": t, "pair": pairs[k].name,
                    "penetration_m": item.penetration_m, "evidence": item.evidence,
                })
        return None

    for i, (t, q) in enumerate(knots):
        failure, observation = observe(t, q)
        if failure:
            return failure
        _, gaps = observation
        label = "START_COLLISION" if i == 0 else "END_COLLISION" if i == len(knots) - 1 else "KNOT_COLLISION"
        rejection = reject_collision(t, gaps, label)
        if rejection:
            return rejection

    pending = [(a[0], a[1], b[0], b[1], 0) for a, b in reversed(list(zip(knots, knots[1:])))]
    unresolved = None
    while pending:
        ta, qa, tb, qb, depth = pending.pop()
        t, q = (ta + tb) / 2, (qa + qb) / 2
        failure, observation = observe(t, q)
        if failure:
            return failure
        values, gaps = observation
        rejection = reject_collision(t, gaps, "INTERIOR_COLLISION")
        if rejection:
            return rejection
        motion = weights @ (np.abs(qb - qa) / 2)
        greatest_motion = max(greatest_motion, float(np.max(motion)))
        lower_bounds = values - motion - numerical_allowance_m
        limiting = int(np.argmin(lower_bounds))
        lower = float(lower_bounds[limiting])
        if lower > margin_m:
            safe_intervals += 1
            minimum_clearance = lower if minimum_clearance is None else min(minimum_clearance, lower)
            proof.append({"start_s": ta, "end_s": tb, "depth": depth,
                          "minimum_clearance_lower_m": lower, "limiting_pair": pairs[limiting].name,
                          "max_pair_motion_bound_m": float(np.max(motion))})
        elif depth >= max_depth or (t == ta or t == tb) or float(np.max(motion)) == 0.0:
            if unresolved is None:
                unresolved = {
                    "time_s": t, "interval_s": [ta, tb], "pair": pairs[limiting].name,
                    "pointwise_lower_m": float(values[limiting]), "interval_lower_m": lower,
                    "subdivision_depth": depth,
                }
        else:
            pending.extend(((t, q, tb, qb, depth + 1), (ta, qa, t, q, depth + 1)))

    if unresolved:
        return finish("BLOCKED", "CLEARANCE_NOT_PROVEN", unresolved)
    return finish("PASS", "SWEPT_LOWER_BOUND_ABOVE_MARGIN")
