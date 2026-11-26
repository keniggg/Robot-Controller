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


def verify_log(raw):
    lines = raw.splitlines()
    require(lines and raw.endswith(b"\n"), "journal_incomplete")
    previous = "0" * 64
    last_time = None
    events = []
    for index, line in enumerate(lines):
        event = decode_json(line)
        record = dict(event)
        stored_hash = record.pop("sha256")
        require(type(record["seq"]) is int and record["seq"] == index
                and record["previous_sha256"] == previous and digest(canonical(record)) == stored_hash,
                "journal_chain")
        stamp = record["monotonic_ns"]
        require(type(stamp) is int and stamp >= 0 and (last_time is None or stamp >= last_time),
                "monotonic_order")
        events.append(record)
        previous, last_time = stored_hash, stamp
    ordered = ["SOURCE_LOADED","STATE_108_VERIFIED","CTRL_READ","ROW0_VERIFIED","FINGERS_VERIFIED",
               "QUEUE_EMPTY","SINGLE_OWNER","FP_PRE_VERIFIED","TIME_ZERO",
               "PRE_SAVED","PRE_FCL","PRE_REREAD_EQUAL","PRE_LOCKED","CONSUMED","BUDGET_RESERVED",
               "STEP_ENTER","STEP_RETURN","STOP_LATCHED","POST_SAVED","POST_FCL","AUDIT_PASS","EXIT"]
    names = [record["event"] for record in events]
    require(all(names.count(name) == 1 for name in ordered), "missing_duplicate_events")
    require([names.index(name) for name in ordered] == sorted(names.index(name) for name in ordered)
            and names == ordered, "event_order")
    return {record["event"]: record for record in events}


def synthetic_signature(key_path, ticket):
    # The included key can attest only a TEST ticket; never promote evidence to native.
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    pub = Ed25519PublicKey.from_public_bytes(bytes.fromhex(key_path.read_text().strip()))
    pub.verify(bytes.fromhex(ticket["signature_hex"]), canonical(ticket["claims"]))


# Separate trust boundary. Source freeze is pinned by the independent parent audit.
# Native claims need a reviewed external policy. No native issuer/witness is shipped.
REQUIRED_FILES = {"pre.bin","post.bin","pre_fcl.json","post_fcl.json","fp_pre.json","fp_post.json",
                  "CONSUMED.json","ticket.json","events.jsonl","PRE_LOCK.json","successor.json"}


def independent_metric_audit(freeze, raw):
    # Independent form via pairwise polarization. Does not invoke the runtime quadratic evaluator.
    source = struct.unpack("<108d", raw)
    state = [Fraction.from_float(v) for v in source[1:25]]
    centers = list(map(Fraction,freeze["center"]))
    centers[0] = Fraction(freeze["reference"][0])
    z = [(v-c) / Fraction(d) for v,c,d in zip(state,centers,freeze["scale_D"])]
    matrix = freeze["P"]
    diagonal = [Fraction(matrix[i][i]) for i in range(24)]
    value = Fraction(0)
    for i in range(24):
        for j in range(i+1,24):
            weight = (Fraction(matrix[i][j]) + Fraction(matrix[j][i])) / 2
            diagonal[i] -= weight
            diagonal[j] -= weight
            value += weight * (z[i]+z[j])**2
    return value + sum(diag * offset**2 for diag,offset in zip(diagonal,z))


def verify_solver_observation(row, state, post):
    """Bind cached solver outputs to their actual evaluation phase and post-integrator state."""
    values = REAL.unpack(state)
    require(row["state_hex"] == state.hex() and row["state_sha256"] == digest(state)
            and row["sim_time"] == values[0], "solver_state_binding")
    for name, field in (("qpos",slice(1,9)),("qvel",slice(9,17)),("warmstart",slice(17,25)),
                        ("ctrl",slice(25,33)),("generalized_applied_force",slice(33,41))):
        require(numbers(row[name],8) and struct.pack("<8d",*row[name]) == struct.pack("<8d",*values[field]),
                "solver_vector:" + name)
    wrenches = row["cartesian_applied_wrench"]
    require(len(wrenches) == 11 and all(numbers(r,6) for r in wrenches)
            and struct.pack("<66d",*(v for r in wrenches for v in r)) == state[41*8:107*8]
            and all(v == 0.0 for v in values[33:107]), "unbound_or_applied_force")
    require(row["equality_id"] == 0 and row["equality_name"] == "A_urdf_finger_mimic"
            and row["equality_active"] is True and values[107] == 1.0, "equality_model")
    warn = row["warning_counts_and_lastinfo"]
    require(len(warn) == 8 and all(len(w) == 2 and type(w[0]) is int and type(w[1]) is int
            and w[0] == 0 for w in warn), "solver_warning")
    require(row["faulted"] is False and row["stop_latched"] is post
            and type(row["native_entry_count"]) is int and type(row["native_return_count"]) is int
            and row["native_entry_count"] == row["native_return_count"] == int(post), "solver_native_counter")
    if post:
        require(row["solver_outputs_phase"] == "last_mj_step_solver_evaluation_at_source_step_0"
                and row["solver_evaluated_at_s"] == 0.0 and row["ncon"] == 0 and row["nefc"] == 1,
                "solver_last_edge_contact_constraints")
    else:
        require(row["solver_outputs_phase"] == "not_evaluated" and row["solver_evaluated_at_s"] is None
                and row["ncon"] is None and row["nefc"] is None, "invented_prestep_dynamics")
    return True


def verify_native_witness(policy, path, final, trial, freeze_hash, key):
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    require(policy["domain"] == "06G_INDEPENDENT_OBSERVER_POLICY"
            and policy["freeze_sha256"] == freeze_hash, "external_policy")
    packet = read_json(path)
    witness = packet["claims"]
    require(witness["domain"] == "06G_NATIVE_CALL_OBSERVATION" and witness["trial_id"] == trial
            and witness["final_sha256"] == digest(final)
            and witness["freeze_sha256"] == freeze_hash and witness["calls_entered"] == 1
            and witness["calls_returned"] == 1 and witness["process_exited"] is True
            and witness["observer_separate_process"] is True, "independent_native_witness")
    require(key != policy["observer_public_key_hex"], "separate_observer_key")
    Ed25519PublicKey.from_public_bytes(bytes.fromhex(policy["observer_public_key_hex"])).verify(
        bytes.fromhex(packet["signature_hex"]),canonical(witness))


def inspect_trial(trial_dir, freeze_path, trusted_freeze_sha, native_policy=None, native_witness=None):
    """Classify software fixtures and actual native evidence in distinct domains."""
    try:
        return verified_trial(Path(trial_dir),Path(freeze_path),trusted_freeze_sha,native_policy,native_witness)
    except Exception as exc:
        # Malformed or unsigned evidence is an observable rejection, including invalid signatures.
        return {"passed":False,"status":"BLOCKED","errors":[type(exc).__name__ + ": " + str(exc)],
                "native_first_step_verified":False, "dynamic_braking_verified":False}


def verified_trial(trial, freeze_path, trusted_freeze_sha, native_policy, native_witness):
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    frozen_bytes = freeze_path.read_bytes()
    require(digest(frozen_bytes) == trusted_freeze_sha, "trust_anchor_freeze")
    freeze = decode_json(frozen_bytes)
    require(freeze["radius"] == 1/32 and freeze["leaves"] == 32 and freeze["unresolved"] == 0
            and freeze["case_counts"] == [247,493,986], "frozen_theorem")
    final_raw = (trial/"final.json").read_bytes()
    final = decode_json(final_raw)
    require(final["status"] == "COMPLETED" and final["trial_id"] == trial.name, "wrong_incomplete_trial")
    inventory = final["files"]
    require(isinstance(inventory,dict) and REQUIRED_FILES <= set(inventory), "missing_artifact_digest")
    by_name = {}
    for name, requested_hash in inventory.items():
        require(isinstance(name,str) and Path(name).name == name and name not in {".","..","final.json"}
                and not (trial/name).is_symlink() and (trial/name).is_file(), "unsafe_artifact_name")
        by_name[name] = (trial/name).read_bytes()
        require(digest(by_name[name]) == requested_hash, "artifact_digest:" + name)
    require({p.name for p in trial.iterdir()} == set(inventory) | {"final.json"}, "unexpected_unsealed_artifacts")
    state = check_successor(freeze,by_name["pre.bin"],by_name["post.bin"])
    require(state["passed"], "state:" + ",".join(state["errors"]))
    pre_metric = independent_metric_audit(freeze, by_name["pre.bin"])
    post_metric = independent_metric_audit(freeze, by_name["post.bin"])
    require(0 <= pre_metric <= Fraction(1,1024) and
            0 <= post_metric <= Fraction(freeze["p_norm_upper"])**2 and
            float(pre_metric) == state["pre_p_squared"] and float(post_metric) == state["post_p_squared"],
            "independent_polarization_metric")
    for field in ("pre_state_sha256","post_state_sha256"):
        require(final[field] == state[field], field)
    require(final["identities"] == freeze["identities"], "final_identity")
    require(type(final["call_entries"]) is int and type(final["call_returns"]) is int
            and final["call_entries"] == final["call_returns"] == 1, "call_budget")
    require(type(final["backend_call_entries"]) is int and type(final["backend_call_returns"]) is int
            and final["backend_call_entries"] == final["backend_call_returns"] == 1, "backend_call_budget")
    require(final["queue_depth"] == 0 and final["stop_latched"] is True and final["owner_ok"] is True
            and final["dispatches"] == 0 and final["closure_curve_frozen"] is True
            and final["rearm_enabled"] is False and final["reference_index"] == 0
            and final["reference"] == freeze["reference"], "stop_reference_queue")
    fcls = {}
    for prefix in ("pre","post"):
        fcls[prefix] = fcl_report(decode_json(by_name[prefix+"_fcl.json"]),state[prefix+"_state_sha256"],
                                  freeze,original=prefix=="pre")
        require(fcls[prefix]["minimum_m"] >= freeze["local_clearance_lower_m"], "clearance_below_certificate")
        require(decode_json(by_name["fp_"+prefix+".json"]) == freeze["float_env"], prefix+"_fp_abi")
    lograw = by_name["events.jsonl"]
    require(digest(lograw) == final["events_sha256"], "events_sha256")
    ev = verify_log(lograw)
    require(all(item["trial_id"] == trial.name and item["mode"] == final["mode"] for item in ev.values()),
            "journal_origin")
    require(decode_json(by_name["PRE_LOCK.json"]) == {"mode":final["mode"],"state_sha256":state["pre_state_sha256"],
            "reference_index":0}, "lock_binding")
    require(ev["BUDGET_RESERVED"]["remaining"] == 0 and ev["STEP_ENTER"]["sequence"] == 1 and
            ev["STEP_ENTER"]["state_sha256"] == state["pre_state_sha256"] and ev["STEP_RETURN"]["sequence"] == 1 and
            ev["STOP_LATCHED"]["queue_depth"] == 0, "step_or_lock_event")
    require(ev["STEP_ENTER"]["monotonic_ns"] <= ev["STEP_RETURN"]["call_return_ns"] <=
            ev["STOP_LATCHED"]["actual_latch_ns"] <= ev["STOP_LATCHED"]["monotonic_ns"], "stop_clock_order")
    for phase in ("PRE_FCL","POST_FCL"):
        require(ev[phase]["pairs"] == 85 and ev[phase]["collisions"] == 0, "fcl_event")
    require(decode_json(by_name["successor.json"]) == state, "successor_receipt")
    for field, key in (("PRE_LOCKED","pre"),("PRE_FCL","pre"),("POST_SAVED","post"),("POST_FCL","post")):
        require(ev[field]["state_sha256"] == state[key+"_state_sha256"],"event_state:"+field)
    consume = decode_json(by_name["CONSUMED.json"])
    ticket = decode_json(by_name["ticket.json"])
    claims = ticket["claims"]
    require(ev["CONSUMED"]["receipt_sha256"] == digest(by_name["CONSUMED.json"]), "consume_evidence")
    require(consume["spent"] is True and consume["trial_id"] == final["trial_id"] == claims["trial_id"]
            and final["mode"] == consume["mode"] and consume["pre_state_sha256"] == state["pre_state_sha256"]
            and consume["identities"] == claims["identities"] == freeze["identities"], "ticket_scope")
    for record in (claims,consume):
        require(type(record["step_count"]) is int and record["step_count"] == 1 and record["step_size"] == .002
                and type(record["reference_index"]) is int and record["reference_index"] == 0,
                "ticket_budget")
    require(claims["issued_at_ns"] <= consume["consumed_utc_ns"] < claims["expires_at_ns"], "expiry_at_consume")
    require(claims["nonce"] == consume["receipt_nonce"] and len(claims["nonce"]) == 32
            and all(c in "0123456789abcdef" for c in claims["nonce"]), "nonce")
    require(ev["PRE_LOCKED"]["monotonic_ns"] <= consume["monotonic_ns"] <= ev["CONSUMED"]["monotonic_ns"],
            "consumption_order")
    require(claims["bundle_hash"] == consume["bundle_hash"], "receipt_bundle_hash")
    # Verify durable tombstones from both namespaces independently of final.json.
    ledger = trial.parent.parent
    marker = read_json(ledger/"EDGE_ATTEMPTED.json")
    nonce = read_json(ledger/"by_nonce"/claims["nonce"])
    require(marker == {"trial_id":trial.name, "mode":final["mode"], "automatic_retry":False}
            and nonce == {"trial_id":trial.name,"ticket_sha256":consume["ticket_sha256"]}, "durable_tombstones")
    require(consume["ticket_sha256"] == digest(canonical(ticket)), "ticket_digest")
    if final["mode"] == SUBSTITUTE:
        require(final["native_mj_step_calls"] == 0 and "test_authority_public.hex" in inventory,
                "substitute_native_count_or_key")
        require(claims["domain"] == "SIM-VT-ROBUST-06G/TEST_ONLY/v1", "test_domain")
        code_paths = ["one_shot_executor/transaction.py","one_shot_executor/release.py","one_shot_executor/substitute.py",
                      "authorization/ticket.py","crash_protection/ledger.py","post_step_audit/check.py","source_inputs/freeze.json"]
        bundle_hash = digest(canonical({name:digest((ROOT/name).read_bytes()) for name in code_paths}))
        require(claims["bundle_hash"] == bundle_hash, "test_bundle_source")
        synthetic_signature(trial/"test_authority_public.hex",ticket)
        native_verified, witnessed, status = False, False, "SOFTWARE_SUBSTITUTE_AUDIT_PASS"
    elif final["mode"] == "NATIVE":
        require(final["native_mj_step_calls"] == 1 and native_policy is not None, "native_issuer_trust_absent")
        for is_post, prefix in ((False,"pre"),(True,"post")):
            name = prefix+"_native_diagnostics.json"
            require(name in by_name, "native_solver_diagnostics_absent")
            verify_solver_observation(decode_json(by_name[name]),by_name[prefix+".bin"],is_post)
        marker = (ledger/"NATIVE_EDGE_RESERVED").read_bytes()
        expected_marker = (consume["ticket_sha256"]+"\n"+state["pre_state_sha256"]+"\n"+str(consume["pid"])+"\n").encode("ascii")
        require(marker == expected_marker, "native_irrevocable_reservation")
        require(Path(native_policy).resolve().parent != trial.resolve(), "external_trust_anchor_required")
        policy = read_json(Path(native_policy))
        require(policy["freeze_sha256"] == trusted_freeze_sha and claims["domain"] ==
                policy["native_ticket_domain"] == "SIM-VT-ROBUST-06G/NATIVE/v1" and claims["bundle_hash"] ==
                policy["executor_bundle_sha256"], "native_executable_or_signature_domain")
        key = policy["authority_public_key_hex"]
        Ed25519PublicKey.from_public_bytes(bytes.fromhex(key)).verify(bytes.fromhex(ticket["signature_hex"]),
                                                                     canonical(claims))
        native_verified, witnessed, status = True, False, "NATIVE_RECORDER_AUDIT_PASS"
        if native_witness is not None:
            verify_native_witness(policy, Path(native_witness), final_raw, trial.name, trusted_freeze_sha, key)
            witnessed, status = True, "WITNESSED_NATIVE_FIRST_STEP_AUDIT_PASS"
    else:
        raise ValueError("unknown_evidence_class")
    return dict(passed=True,status=status,trial_id=trial.name,mode=final["mode"],
                errors=[],native_first_step_verified=native_verified, measured_native_calls=final["native_mj_step_calls"],
                independent_native_event_witness=witnessed,
                simulated_calls=int(final["mode"]==SUBSTITUTE),dynamic_braking_verified=False,
                state=state,pre_fcl=fcls["pre"],post_fcl=fcls["post"],journal_event_count=len(lograw.splitlines()),
                freeze_sha256=trusted_freeze_sha,final_receipt_sha256=digest(final_raw),
                frozen_reference=final["reference"],stop_latched=True,hold_dwell_receipt_in_one_step=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Read-only signed ticket, state, geometry and transaction audit.")
    parser.add_argument("trial", type=Path)
    parser.add_argument("--freeze",type=Path,default=ROOT/"source_inputs/freeze.json")
    parser.add_argument("--freeze-sha256",required=True,help="Expected digest from an independent inventory")
    parser.add_argument("--native-trust-policy",type=Path)
    parser.add_argument("--independent-native-attestation",type=Path)
    args = parser.parse_args()
    result=inspect_trial(args.trial,args.freeze,args.freeze_sha256,args.native_trust_policy,args.independent_native_attestation)
    print(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
    sys.exit(0 if result["passed"] else 2)
