"""Portable evidence audit for 06G. No simulator, control, or executor imports.

State math is on the exact binary64 values. The seal-level CLI is read-only.
"""
import argparse
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
REAL = struct.Struct("<108d")
SUBSTITUTE = "SOFTWARE_SUBSTITUTE"


def digest(value):
    return hashlib.sha256(value).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode("ascii")


def strict_pairs(items):
    obj = {}
    for key, value in items:
        if key in obj:
            raise ValueError("duplicate JSON key " + key)
        obj[key] = value
    return obj


def decode_json(raw):
    return json.loads(raw, object_pairs_hook=strict_pairs, parse_constant=bad_constant)


def bad_constant(value):
    raise ValueError("nonfinite JSON constant " + value)


def read_json(path):
    return decode_json(path.read_bytes())


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def numbers(values, n):
    return (type(values) in (tuple, list) and len(values) == n and
            all(type(value) in (int, float) and math.isfinite(value) for value in values))


def inside(vector, bounds):
    return len(bounds) == len(vector) and all(
        numbers(pair, 2) and pair[0] <= value <= pair[1]
        for value, pair in zip(vector, bounds)
    )


def p_squared(x, freeze):
    # Published 06F membership is reference-fibered: row 0 replaces yaw only.
    center = list(freeze["center"])
    center[0] = freeze["reference"][0]
    scale, p = freeze["scale_D"], freeze["P"]
    require(numbers(x, 24) and numbers(center, 24) and numbers(scale, 24)
            and all(v > 0 for v in scale) and len(p) == 24
            and all(numbers(row, 24) for row in p), "ellipsoid_input")
    z = [(Fraction(value) - Fraction(origin)) / Fraction(unit)
         for value, origin, unit in zip(x, center, scale)]
    return sum(z[i] * sum(Fraction(p[i][j]) * z[j] for j in range(24))
               for i in range(24))


def check_successor(freeze, pre, post):
    """An exact state and enclosure check. Does not claim where bytes came from."""
    out = {"errors": [], "passed": False}
    try:
        require(len(pre) == len(post) == REAL.size, "state_size_108")
        before, after = REAL.unpack(pre), REAL.unpack(post)
        require(numbers(before, 108) and numbers(after, 108), "state_finite")
        require(pre == bytes.fromhex(freeze["initial_hex"])
                and digest(pre) == freeze["identities"]["initial_state_hash"], "pre_state_identity")
        require(pre[:8] == struct.pack("<d", 0.) and post[:8] == struct.pack("<d", .002), "time_0_to_2ms")
        reference = freeze["reference"]
        require(numbers(reference, 8) and reference[-2:] == [-.02499, .02499], "frozen_reference")
        require(pre[25*8:33*8] == post[25*8:33*8] == struct.pack("<8d", *reference), "row0_eight_ctrl")
        # Everything beyond CTRL is an exogenous field for this 108-scalar fixture.
        require(pre[33*8:] == post[33*8:], "exogenous_state_changed")
        pre2 = p_squared(before[1:25], freeze)
        post2 = p_squared(after[1:25], freeze)
        safe_r = Fraction(1, 32)
        enclosure_bound = Fraction(freeze["p_norm_upper"])
        require(0 < enclosure_bound < safe_r, "frozen_radius")
        require(0 <= pre2 <= safe_r**2, "pre_outside_terminal")
        require(0 <= post2 <= enclosure_bound**2, "post_outside_successor")
        require(inside(after[1:9], freeze["q1_enclosure"]), "row0_q_enclosure")
        require(inside(after[9:17], freeze["v1_enclosure"]), "row0_v_enclosure")
        warm_expect = freeze["warm1"]
        require(numbers(warm_expect, 8), "warm_center_source")
        out.update(q_actual=list(after[1:9]), v_actual=list(after[9:17]),
                   ctrl=list(after[25:33]), warmstart=list(after[17:25]),
                   warm_delta_vs_archived_center=[a-b for a,b in zip(after[17:25], warm_expect)],
                   q_minus_reference=[q-r for q,r in zip(after[1:9], reference)],
                   signed_finger_offset_vs_command_m=[q-r for q,r in zip(after[7:9], reference[-2:])],
                   signed_finger_displacement_vs_pre_m=[q-p for q,p in zip(after[7:9], before[7:9])],
                   sim_time_pre_s=before[0], sim_time_post_s=after[0],
                   pre_p_squared=float(pre2), post_p_squared=float(post2),
                   post_p_norm=math.sqrt(float(post2)), successor_upper=float(enclosure_bound),
                   terminal_radius=float(safe_r), pre_state_sha256=digest(pre), post_state_sha256=digest(post),
                   warm_test="Eight components included in exact 24D quadratic form; archived warm center is descriptive.",
                   passed=True)
    except (ValueError, KeyError, IndexError, TypeError, OverflowError, ZeroDivisionError, struct.error) as exc:
        out["errors"].append(str(exc))
    return out


def fcl_report(record, state_hash, freeze, original=False):
    require(record["state_sha256"] == state_hash, "fcl_wrong_state")
    pairs = record["pairs"]
    expected = {(r["i"],r["j"]): r for r in freeze["pairs"]}
    require(len(expected) == len(freeze["pairs"]) == len(pairs) == 85, "fcl_count")
    seen = set()
    for row in pairs:
        key = row["i"],row["j"]
        require(all(type(n) is int for n in key) and key in expected and key not in seen, "fcl_pair_roster")
        seen.add(key)
        require((row["a"],row["b"]) == (expected[key]["a"], expected[key]["b"]), "fcl_pair_names")
        require(type(row["distance_m"]) in (int,float) and math.isfinite(row["distance_m"])
                and row["distance_m"] > 0 and row["collision"] is False, "fcl_collision_or_invalid_distance")
        if original:
            require(struct.pack("<d", row["distance_m"]) == struct.pack("<d", expected[key]["distance_m"]),
                    "pre_fcl_frozen_distance")
    minimum = min(pairs, key=lambda row: row["distance_m"])
    return {"pair_count": len(seen), "minimum_m": minimum["distance_m"], "closest": [minimum["a"], minimum["b"]]}


