"""A purely software exercise of archived owner/finite-HOLD algorithms.

Regular samples are synthetic held feedback. No simulator or transport is imported.
The two old acceptance windows run on a generated model clock, not on host time.
"""
import csv
import hashlib
import json
from pathlib import Path
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
FROZEN = Path(__file__).resolve().parent / "frozen"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(freeze, case="normal", last_tick=201):
    sources = json.loads((FROZEN / "sources.json").read_bytes())
    for name, identity in sources.items():
        if digest(FROZEN / name) != identity["sha256"]:
            raise ValueError("Unverified STOP/HOLD source " + name)
    # No executable callbacks, physics imports or hardware writers in the selected methods.
    if str(FROZEN) not in sys.path:
        sys.path.insert(0, str(FROZEN))
    from stop_owner import EightAxisOwner, Policy, Clock
    from stop_owner_adapter import ReferenceSchedule
    from finite_hold import DiagnosticHold

    p = json.loads((FROZEN / "policy.json").read_bytes())
    local = json.loads((FROZEN / "local_safe_domain.json").read_bytes())
    ids = freeze["identities"]
    if (digest(FROZEN / "stop_owner.py") != ids["stop_owner_hash"] or
            digest(FROZEN / "local_safe_domain.json") != ids["local_domain_hash"]):
        raise ValueError("STOP source or geometry domain mismatch")
    schedule = ReferenceSchedule.from_frozen_path(FROZEN / "bench_path.npz", ids["bench_path_hash"])
    row = tuple(freeze["reference"])
    if schedule.at(0) != row:
        raise ValueError("STOP row mismatch")
    stride = p["dt_ns"]
    # Synthetic stop is frozen immediately after the mock first edge at source step 1.
    # Here both clocks are generated signals, and elapsed model time is relative to this freeze.
    def at(tick, wall_offset=0):
        return Clock(1+tick, (1+tick)*stride, 1_000_000+(1+tick)*stride+wall_offset)
    identity = dict(model_hash=ids["model_hash"], scene_hash=ids["scene_hash"],
                    path_hash=ids["bench_path_hash"], source_state_hash=ids["initial_state_hash"],
                    trial_id="SYNTHETIC-HOLD-" + uuid.uuid4().hex)
    limits = tuple(zip(local["lower"],local["upper"]))
    policy = Policy(p["arm_speed_rad_s"][0], p["finger_speed_m_s"][0], p["relative_slider_speed_m_s"],
                    p["dwell_ns"], p["ack_timeout_ns"], p["feedback_timeout_ns"],
                    p["maximum_drift_by_axis"][0], p["maximum_drift_by_axis"][-1], sources["policy.json"]["sha256"])
    owner = EightAxisOwner(identity, schedule, at(0), policy=policy,
                           authorization={"scope":"software_dry_run", "trial_id":identity["trial_id"],
                                          "path_hash":schedule.path_hash})
    token = owner.lease()
    owner.request_stop("STOP", "all", at(0), identity)
    owner.accept_stop("STOP", at(0), identity, wall_reader=lambda:at(0).wall_ns)
    old_write = owner.advance(token, at(0), identity)
    q0 = tuple(freeze["q1"])
    owner.observe(at(0), identity, q=q0, dq=[0.]*8, reference_echo=row)
    guard = DiagnosticHold(p, identity, 1, q0, limits)
    result = "INCOMPLETE"
    trace = []
    for tick in range(1, last_tick+1):
        q, dq, echo = list(q0), [0.]*8, list(row)
        if case == "arm_moves" and tick >= 99:
            dq[0] = .011
        elif case == "finger_moves" and tick >= 99:
            dq[6] = .00026
        elif case == "extra_close" and tick == 105:
            echo[6] += .00001
        elif case == "stale_echo" and tick == 105:
            echo[0] += .0001
        elif case == "drift" and 120 <= tick:
            q[7] += .00006
        elif case == "small_drift" and tick >= 102:
            q[7] += .0000001
        elif case == "exogenous" and tick == 103:
            q[3] = limits[3][1]+.1
        elif case == "coupling" and tick == 103:
            q[6] += .00051
        clock = at(tick, p["feedback_timeout_ns"]+1 if case=="time_gap" and tick==104 else 0)
        source_step = clock.step-1 if case=="lagged_frame" and tick==104 else clock.step
        if case == "missing" and tick == 104:
            continue
        if case == "repeat_stop" and tick == 32:
            owner.request_stop("DUPLICATE_STOP", "fingers", clock, identity)
        event = owner.observe(clock, identity, q=q, dq=dq, reference_echo=echo)
        state24 = q + dq + list(freeze["warm1"])
        valid_geometry = all(a <= x <= b for x,(a,b) in zip(q,limits)) and case!="missing_geometry"
        result = guard.sample(clock.step,state24,event,identity,frame_step=source_step,
                              current_step=clock.step,fcl_valid=valid_geometry)
        trace.append(dict(tick_since_freeze=tick, step=clock.step, model_elapsed_ns=tick*stride,
                          owner=event["state"], monitor=result, stop_latched=event["stop_latched"],
                          arm_reference_cursor=event["arm_index"], finger_reference_cursor=event["finger_index"],
                          max_arm_drift_rad=max(guard.peak_drift[:6]),max_finger_drift_m=max(guard.peak_drift[6:])))
        if result == "BLOCKED":
            break
    end = None
    if result == "DIAGNOSTIC_ALL_SETTLED":
        end = owner.end_hold(at(last_tick),identity)
        if end["event"]!="hold_end":
            result = "BLOCKED"
    latest = owner.events[-1]
    if latest["stop_latched"] is not True or owner.lease() is not None:
        result = "BLOCKED"
    def offset_ns(step):
        return None if step is None else (step-1)*stride
    return dict(mode="SOFTWARE_SUBSTITUTE", trial_type="synthetic_feedback_no_integration",
                diagnostic_state=result, owner_fault=next((r.get("reason") for r in owner.events if r["event"]=="fault"),None),
                diagnostic_fault=guard.fault, reference8=list(row),
                no_automatic_resume=owner.lease() is None, old_reference_fenced=old_write["event"]=="stale_reference",
                old_finger_and_arm_cursor=all(r["arm_index"]==r["finger_index"]==r["reference_index"]==0 for r in owner.events),
                echo_stayed_frozen=all(tuple(r["q_reference8"])==row for r in owner.events),
                final_hold_closed=end is not None and end["event"]=="hold_end",
                freeze_source_step=1, freeze_sim_time_s=.002,
                dwell_arm_elapsed_ns=offset_ns(guard.arm_dwell), dwell_finger_elapsed_ns=offset_ns(guard.finger_dwell),
                hold_start_elapsed_ns=offset_ns(guard.start),hold_end_elapsed_ns=offset_ns(guard.end),
                maximum_hold_drift_by_axis=guard.peak_drift, real_dynamic_stopping_evidence=False,
                callbacks_to_physics=0, stop_policy_sha256=sources["policy.json"]["sha256"], trace=trace)


if __name__ == "__main__":
    freeze = json.loads((ROOT/"source_inputs/freeze.json").read_bytes())
    print(json.dumps(replay(freeze), allow_nan=False))
