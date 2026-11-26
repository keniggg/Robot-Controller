"""Explicit analytic sphere fixtures for an independent swept-method check."""

import numpy as np

from .swept import PairGap, PairMotion, swept_check


def fixture_cases():
    return {
        "clear_path": ([-1., .7, 0., 0.], [1., .7, 0., 0.], .001, 1024, False),
        "start_collision": ([0., 0., 0., 0.], [1., 0., 0., 0.], .001, 1024, False),
        "end_collision": ([1., 0., 0., 0.], [0., 0., 0., 0.], .001, 1024, False),
        "middle_penetration": ([-1., 0., 0., 0.], [1., 0., 0., 0.], .001, 1024, False),
        "offcenter_penetration": ([-1., 0., -.5, 0.], [1., 0., -.5, 0.], .001, 1024, False),
        "self_collision": ([-1., 0., 1., 0.], [1., 0., -1., 0.], .001, 1024, False),
        "near_graze": ([-1., .2502, 0., 0.], [1., .2502, 0., 0.], .001, 1024, False),
        "path_budget_timeout": ([-1., .3, 0., 0.], [1., .3, 0., 0.], .001, 2, False),
        "missing_collision_data": ([-1., .3, 0., 0.], [1., .3, 0., 0.], .001, 1024, True),
    }


def fixture_result(name, *, include_dense_reference=False):
    start, end, margin, limit, missing = fixture_cases()[name]
    q0, q1 = np.array(start), np.array(end)
    radius_sum = .25

    def signed(q):
        return float(np.linalg.norm(q[:2] - q[2:]) - radius_sum)

    def measure(q):
        if missing:
            return None
        gap = signed(q)
        return [PairGap(gap, max(0.0, -gap), "exact_analytic_sphere_overlap")]

    pair_names = {"self_collision": "moving_link_1~moving_link_2"}
    result = swept_check(
        [(0., q0), (1., q1)], [PairMotion(pair_names.get(name, "moving_link~fixture_sphere"), (1., 1., 1., 1.))],
        measure, margin_m=margin, numerical_allowance_m=1e-7,
        max_depth=10, max_queries=limit, timeout_s=15.0,
    )
    receipt = {
        "kind": "software_fixture", "result": result, "radius_sum_m": radius_sum,
        "path": [{"time_s": t, "coordinates": q.tolist()} for t, q in ((0., q0), (1., q1))],
        "endpoint_signed_clearance_m": [signed(q0), signed(q1)],
    }
    if include_dense_reference:
        receipt["dense_reference"] = [
            {"time_s": float(u), "signed_clearance_m": signed(q0 * (1 - u) + q1 * u)}
            for u in np.linspace(0., 1., 201)
        ]
    return receipt
