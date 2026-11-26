"""Reproduce the observation-arrival diagnosis from sealed recordings only."""
from bisect import bisect_right
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

import rosbag
from alicia_flexible_grasp.robot.stationary_following import accepted_stationary_window
from trace_quiesce_readonly import words

record, output = map(Path, sys.argv[1:3])
stage = Path(__file__).resolve().parent
session = json.loads((stage / "output.json").read_text())
mount_evidence = Path(session["output"])
reload = json.loads((mount_evidence / "RELOAD_COMPLETED.json").read_text())
attempt = json.loads((record / "current_pair_attempt.json").read_text())
summary = json.loads((record / "result_summary.json").read_text())
trace_receipt = json.loads((record / "quiesce_trace_outcome.json").read_text())
assert summary["state"] == "complete" and attempt["manual_return"]["passed"]
assert trace_receipt["writer_closed"] and not trace_receipt["dropped"]
trace = defaultdict(list)
with (record / "quiesce_trace.jsonl").open() as data:
    for line in data:
        row = json.loads(line)
        trace[row["kind"]].append(row)
assert Counter({k: len(v) for k, v in trace.items()}) == trace_receipt["count"]
assert len(trace["result"]) == 1
result = trace["result"][0]
arrived = result["stamp_ns"]

# Source of these parameters: live readback after this attempt, corroborated
# by the bound launch YAML and original timeout diagnostic.
epsilon = .0025
duration = .8
minimum_samples = 3
task, goals, hand_results, settle_failures = [], [], [], []
accepted, raw = [], []
oldest = attempt["selection"]["stamp_ns"]
motion_topics = ["/" + who + "/follow_joint_trajectory/" + action
                 for who in ("alicia_controller", "hand_controller") for action in ("goal", "result")]
topics = motion_topics + ["/grasp/task_event", "/rosout_agg", "/alicia_d/accepted_joint_states",
                          "/alicia_d/sdk_diagnostics"]
with rosbag.Bag(str(record / "keyframes.bag"), "r") as bag:
    for topic, msg, recorded in bag.read_messages(topics=topics):
        if recorded.to_nsec() < oldest:
            continue
        if topic == "/grasp/task_event":
            event = json.loads(msg.data)
            if event["selection"] != attempt["selection"]:
                continue
            task.append({k: event[k] for k in ("task_run_id", "event_seq", "stamp_ns", "state",
                        "active", "view_index", "bound_plan_id", "message")})
        elif topic.endswith("/goal"):
            goals.append(dict(topic=topic, goal_id=msg.goal_id.id, recorded_ns=recorded.to_nsec(),
                              duration_sec=msg.goal.trajectory.points[-1].time_from_start.to_sec()))
        elif topic == "/hand_controller/follow_joint_trajectory/result":
            hand_results.append(dict(goal_id=msg.status.goal_id.id, status=msg.status.status,
                                     error_code=msg.result.error_code))
        elif topic == "/rosout_agg":
            if (msg.name == "/grasp_task_node" and "settle timeout" in msg.msg
                    and "for 6D pregrasp" in msg.msg):
                settle_failures.append(dict(stamp_ns=msg.header.stamp.to_nsec(), message=msg.msg))
        elif topic == "/alicia_d/accepted_joint_states":
            accepted.append(msg)
        elif topic == "/alicia_d/sdk_diagnostics":
            if msg.header.frame_id != "sdk_serial_rx":
                continue
            for status in msg.status:
                values = {item.key: item.value for item in status.values
                          if item.key in ("command_function_hex", "payload_hex")}
                if values.get("command_function_hex") != "06 00" or "payload_hex" not in values:
                    continue
                payload = bytes.fromhex(values["payload_hex"][:35])
                if len(payload) == 12:
                    raw.append((msg.header.stamp.to_nsec(),
                                [int.from_bytes(payload[i:i+2], "little") for i in range(0, 12, 2)]))

assert len(settle_failures) == 1
end = settle_failures[0]["stamp_ns"]
measured = [row for row in trace["measured"] if arrived <= row["stamp_ns"] <= end]
sent = [row for row in trace["transmitted"] if arrived <= row["stamp_ns"] <= end]


def joint_spans(rows):
    return [max(col) - min(col) for col in zip(*(row["words"] for row in rows))]


before = [row for row in trace["transmitted"] if arrived - 7_000_000_000 <= row["stamp_ns"] < arrived]
j5_target = [row["words"][4] for row in before]


def reversals(seq):
    diffs = [b-a for a, b in zip(seq, seq[1:]) if a != b]
    return sum(a*b < 0 for a, b in zip(diffs, diffs[1:]))


raw.sort()
raw_stamps = [t for t, _ in raw]
bag_measured = [msg for msg in accepted if arrived <= msg.header.stamp.to_nsec() <= end]
trace_by_stamp = {row["stamp_ns"]: row for row in measured}
matches = []
for msg in bag_measured:
    stamp = msg.header.stamp.to_nsec()
    i = bisect_right(raw_stamps, stamp)-1
    if i < 0 or not 0 <= stamp-raw[i][0] <= 5_000_000:
        continue
    if stamp in trace_by_stamp and raw[i][1] == words(msg.position) == trace_by_stamp[stamp]["words"]:
        matches.append((stamp, raw[i][0]))

replay = Counter()
for i, msg in enumerate(bag_measured, start=1):
    now = msg.header.stamp.to_nsec() * 1e-9 + .001
    try:
        accepted_stationary_window(tuple(bag_measured[max(0, i-128):i]), now_sec=now,
            epoch_ns=reload["epoch_ns"], after_ns=arrived, duration_sec=duration,
            position_epsilon_rad=epsilon, minimum_samples=minimum_samples)
    except ValueError as exc:
        replay[str(exc)] += 1
    else:
        replay["passed"] += 1

late = [row for row in measured if row["stamp_ns"] >= end-800_000_000]
j5 = [r["words"][4] for r in measured]
payload = dict(record=str(record), result=summary["result"], episode=result["goal_id"],
               task_events=task, settle_diagnostic=settle_failures[0], arm_result=result,
               action_goals=goals, hand_results=hand_results,
               start_to_stop_diagnostic_sec=(end-arrived)*1e-9,
               measured_rows=len(measured), sdk_rows=len(sent),
               accepted_and_raw_agree=len(matches), accepted_bag_rows=len(bag_measured),
               raw_to_accepted_max_ns=max((s-r for s,r in matches), default=None),
               counts_per_degree=4096/360, joint_spans_counts=joint_spans(measured),
               transmitted_spans_counts=joint_spans(sent),
               prearrive_j5_reversal_count=reversals(j5_target),
               postarrive_j5_measured_reversal_count=reversals(j5),
               final_0p8_sec_joint_spans_counts=joint_spans(late),
               last_0p8_j5_counts=[r["words"][4] for r in late],
               settle_replay_sample_ends=dict(replay), settle_epsilon_rad=epsilon, settle_duration_sec=duration,
               trace_counts=trace_receipt["count"], mapped_records=len(trace["mapped"]),
               reference_phases={k: sorted({row["phase"] for row in trace[k]})
                                 for k in ("driver", "hardware")},
               manual_return="restored_manual")
with output.open("x") as f:
    json.dump(payload, f, ensure_ascii=False, indent=2)
    f.write("\n")

print(json.dumps({key: value for key, value in payload.items() if key != "task_events"},
                 ensure_ascii=False))
