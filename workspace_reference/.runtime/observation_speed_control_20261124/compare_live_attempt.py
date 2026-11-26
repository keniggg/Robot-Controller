"""Compare the sealed reduced-speed run with the previous observation run."""
from collections import defaultdict
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sys
from bisect import bisect_right

import rosbag
from trace_quiesce_readonly import words

record, baseline_record, output = map(Path, sys.argv[1:])
previous = baseline_record.parent.parent / "maintenance/pregrasp_quiesce_live_20261125/observation_settle_audit/observation_settle.json"
previous_audit = json.loads(previous.read_text())
attempt = json.loads((record / "current_pair_attempt.json").read_text())
summary = json.loads((record / "result_summary.json").read_text())
closed = json.loads((record / "recorder_outcome.json").read_text())
trace_outcome = json.loads((record / "quiesce_trace_outcome.json").read_text())
assert summary["state"] == "complete" and closed["bag_closed"] and trace_outcome["writer_closed"]
assert attempt["speed"]["value_rad_s"] == .03
selection = attempt.get("selection") or {}
minimum = selection.get("stamp_ns", 0)
arm = "/alicia_controller/follow_joint_trajectory"
hand = "/hand_controller/follow_joint_trajectory"
goals, feedback, raw, events, results, settle, proof = [], [], [], [], [], [], []
topics = [prefix + "/" + name for prefix in (arm, hand) for name in ("goal", "result")]
topics += ["/grasp/task_event", "/alicia_d/accepted_joint_states", "/alicia_d/sdk_diagnostics", "/rosout_agg"]
with rosbag.Bag(str(record / "keyframes.bag"), "r") as bag:
    for topic, message, timestamp in bag.read_messages(topics=topics):
        if timestamp.to_nsec() < minimum:
            continue
        if topic.endswith("/goal"):
            trajectory = message.goal.trajectory
            points = trajectory.points
            peaks = [max(map(abs, axis)) for axis in zip(*(p.velocities for p in points))] if points else []
            goals.append(dict(kind="arm" if topic.startswith(arm) else "hand", goal_id=message.goal_id.id,
                ns=timestamp.to_nsec(), duration_sec=points[-1].time_from_start.to_sec() if points else None,
                count=len(points), joint_names=list(trajectory.joint_names), knot_velocity_rad_s=peaks,
                start=list(points[0].positions) if points else [], end=list(points[-1].positions) if points else []))
        elif topic.endswith("/result"):
            results.append(dict(kind="arm" if topic.startswith(arm) else "hand", goal_id=message.status.goal_id.id,
                ns=message.header.stamp.to_nsec(), status=message.status.status, error=message.result.error_code))
        elif topic == "/grasp/task_event":
            row = json.loads(message.data)
            if row.get("selection") == selection:
                events.append({k: row[k] for k in ("event_seq", "stamp_ns", "state", "active",
                    "success", "view_index", "bound_plan_id", "message")})
        elif topic == "/alicia_d/accepted_joint_states" and message.header.frame_id == "sdk_measured":
            feedback.append((message.header.stamp.to_nsec(), words(message.position)))
        elif topic == "/alicia_d/sdk_diagnostics" and message.header.frame_id == "sdk_serial_rx":
            for state in message.status:
                f = {pair.key: pair.value for pair in state.values if pair.key in ("command_function_hex", "payload_hex")}
                if f.get("command_function_hex") == "06 00" and "payload_hex" in f:
                    payload = bytes.fromhex(f["payload_hex"][:35])
                    if len(payload) == 12:
                        raw.append((message.header.stamp.to_nsec(),
                                    [int.from_bytes(payload[i:i+2], "little") for i in range(0, 12, 2)]))
        elif topic == "/rosout_agg":
            if message.name == "/grasp_task_node" and any(
                    term in message.msg for term in ("Grasp motion settle timeout", "Grasp motion settled after")):
                settle.append(dict(ns=message.header.stamp.to_nsec(), message=message.msg))
            elif message.name == "/motion_gateway" and any(
                    term in message.msg for term in ("Strict collinear timing refinement", "PHYSICAL_QUIESCE")):
                proof.append(dict(ns=message.header.stamp.to_nsec(), message=message.msg[:1200]))

trace = defaultdict(list)
with (record / "quiesce_trace.jsonl").open() as file:
    for row in map(json.loads, file):
        trace[row["kind"]].append(row)
assert {k: len(v) for k, v in trace.items()} == trace_outcome["count"]
hardware = {r["phase"] for r in trace["hardware"]}
driver = {r["phase"] for r in trace["driver"]}
arm_goals = [g for g in goals if g["kind"] == "arm"]
far_field = any("far-field observation plan" in e["message"] for e in events)
first_arm_result = next((r for r in results if arm_goals and r["goal_id"] == arm_goals[0]["goal_id"]), None)
arrival = None
if far_field and first_arm_result and first_arm_result["status"] == 3:
    start = first_arm_result["ns"]
    following_move = next((g["ns"] for g in goals if g["ns"] > start), start + 10_100_000_000)
    last = next((s for s in settle if start <= s["ns"] < following_move and "6D pregrasp" in s["message"]), None)
    if last:
        stop = last["ns"]
        accepted = [(t, q) for t, q in feedback if start <= t <= stop]
        sent = [r["words"] for r in trace["transmitted"] if start <= r["stamp_ns"] <= stop]
        raw.sort()
        times = [t for t, _ in raw]
        agree = 0
        for ts, values in accepted:
            i = bisect_right(times, ts) - 1
            if i >= 0 and ts - times[i] <= 5_000_000 and raw[i][1] == values:
                agree += 1
        last_window = [q for t, q in accepted if t >= stop - 800_000_000]

        def span(vec):
            return [max(q) - min(q) for q in zip(*vec)] if vec else []

        arrival = dict(start_ns=start, end_ns=stop, source=last["message"],
            action_result_to_settle_log_sec=(stop-start)*1e-9, sdk_samples=len(sent), sdk_spans_counts=span(sent),
            measured_samples=len(accepted), sdk_raw_readback_matches=agree,
            measured_spans_counts=span([q for _, q in accepted]), last_0p8_sec_spans_counts=span(last_window))

transition = []
seen = set()
for row in sorted(trace["driver"] + trace["hardware"], key=lambda x: x["stamp_ns"]):
    key = (row["kind"], row["binding_id"], row["request_sequence"], row["code"])
    if row["code"] != "REFERENCE_QUIESCENT_MAP_RETAINED" or key in seen:
        continue
    transition.append({k: row[k] for k in ("kind", "stamp_ns", "binding_id", "phase", "sequence",
            "request_sequence", "goal_id", "sdk_words")})
    seen.add(key)

baseline_goal = None
with rosbag.Bag(str(baseline_record / "keyframes.bag"), "r") as bag:
    for _, message, _ in bag.read_messages(topics=[arm + "/goal"]):
        baseline_goal = message.goal.trajectory
        break
geometry = None
if arm_goals and baseline_goal is not None:
    first = arm_goals[0]
    geometry = dict(initial_joint_max_difference_deg=math.degrees(max(
        abs(a-b) for a,b in zip(first["start"], baseline_goal.points[0].positions))),
        final_joint_max_difference_deg=math.degrees(max(
        abs(a-b) for a,b in zip(first["end"], baseline_goal.points[-1].positions))))

result = dict(record=str(record), result=summary["result"], reason=summary["failure_reason"],
    configured_speed_rad_s=attempt["speed"]["value_rad_s"], far_field_observation=far_field,
    exact_task_events=events, action_goals=goals, action_results=results, settle_logs=settle,
    timing_and_quiesce_logs=proof, observation_arrival=arrival, baseline_geometry_comparison=geometry,
    baseline_j5_peak_to_peak_deg=previous_audit["joint_spans_counts"][4] * 360/4096,
    baseline_obs_trajectory_duration_sec=previous_audit["action_goals"][0]["duration_sec"],
    mapped_records=len(trace["mapped"]), driver_phases=sorted(driver), hardware_phases=sorted(hardware),
    quiesce_transitions=transition, trace_outcome=trace_outcome,
    elapsed_sec=(attempt["finished_ns"]-attempt["started_ns"])*1e-9,
    local_record_time=datetime.fromisoformat(summary["started_at"]).astimezone(
        timezone(timedelta(hours=-8), "PST")).isoformat(),
    manual_restored=(attempt.get("manual_return") or {}).get("outcome") == "restored_manual")
with output.open("x") as out:
    json.dump(result, out, indent=2, ensure_ascii=False)
    out.write("\n")
quick={k: result[k] for k in ("result", "reason", "far_field_observation", "observation_arrival",
                            "baseline_geometry_comparison","manual_restored","mapped_records","local_record_time")}
quick["reason"] = quick["reason"].split("{", 1)[0][:220]
quick["goals"] = [{k: g[k] for k in ("kind", "goal_id", "duration_sec","knot_velocity_rad_s")} for g in goals]
quick["results"] = results
quick["settle_logs"] = settle
print(json.dumps(quick, ensure_ascii=False))
