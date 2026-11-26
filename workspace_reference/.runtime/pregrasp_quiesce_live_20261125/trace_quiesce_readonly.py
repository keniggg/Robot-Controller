"""Passive recording of the pregrasp reference transition."""
from collections import Counter
import json
import math
from queue import Empty, Full, Queue
from threading import Event, Thread
import time


def position_word(radians):
    if not math.isfinite(radians):
        return None
    degrees = max(-180., min(180., radians * 180. / math.pi))
    return min(4095, math.floor((degrees + 180.) / 360. * 4096. + .5))


def words(values):
    return [position_word(value) for value in values[:6]]


def fields(kind, msg):
    if kind == "mapped":
        return dict(sequence=msg.sequence, binding_id=msg.binding_id, epoch_ns=msg.epoch_ns,
                    goal_token_present=bool(msg.goal_token), wire_positions_rad=list(msg.wire_positions_rad),
                    wire_words=words(msg.wire_positions_rad))
    if kind in ("driver", "hardware"):
        return dict(phase=msg.phase, code=msg.code, sequence=msg.last_command_sequence,
                    request_sequence=msg.request_sequence, binding_id=msg.binding_id, epoch_ns=msg.epoch_ns,
                    goal_id=msg.action_goal_id, goal_terminal=msg.goal_terminal,
                    sdk_stamp_ns=msg.sdk_stamp_ns, sdk_words=list(msg.sdk_counts),
                    fresh=msg.evidence_valid, stationary=msg.stationary,
                    pending_complete=msg.pending_complete, output_gated=msg.output_gated)
    if kind in ("transmitted", "measured"):
        return dict(frame_id=msg.header.frame_id, names=list(msg.name), words=words(msg.position))
    if kind == "controller":
        return dict(names=list(msg.joint_names), desired_rad=list(msg.desired.positions),
                    actual_rad=list(msg.actual.positions))
    if kind == "result":
        return dict(goal_id=msg.status.goal_id.id, status=msg.status.status,
                    error_code=msg.result.error_code)
    raise ValueError(kind)


class MotionTrace:
    def __init__(self, directory):
        self.directory = directory
        self.subs = []
        self.queue = Queue(maxsize=4096)
        self.stopping = Event()
        self.started = Event()
        self.count = Counter()
        self.dropped = Counter()
        self.unexpected = Counter()
        self.error = None
        self.writer = None

    def record(self, kind, msg, caller):
        if msg._connection_header.get("callerid") != caller:
            self.unexpected[kind] += 1
            return
        try:
            self.queue.put_nowait((time.monotonic_ns(), kind, msg))
        except Full:
            self.dropped[kind] += 1

    def write(self):
        try:
            with (self.directory / "quiesce_trace.jsonl").open("x", buffering=131072) as out:
                self.started.set()
                while not self.stopping.is_set() or not self.queue.empty():
                    try:
                        mono_ns, kind, msg = self.queue.get(timeout=.1)
                    except Empty:
                        continue
                    row = dict(kind=kind, receive_mono_ns=mono_ns, stamp_ns=msg.header.stamp.to_nsec())
                    row.update(fields(kind, msg))
                    out.write(json.dumps(row, separators=(",", ":")) + "\n")
                    self.count[kind] += 1
        except Exception as exc:
            self.error = repr(exc)
            self.started.set()

    def start(self, rospy):
        from alicia_d_driver.msg import PhysicalReferenceCommand, PhysicalReferenceState
        from control_msgs.msg import FollowJointTrajectoryActionResult, JointTrajectoryControllerState
        from sensor_msgs.msg import JointState
        driver = "/alicia_d_driver_node"
        hw = "/bessica_d_hw_interface"
        bindings = (
            ("mapped", "/alicia_d/physical_reference_command", PhysicalReferenceCommand, hw),
            ("driver", "/alicia_d/physical_reference_state", PhysicalReferenceState, driver),
            ("hardware", hw + "/physical_reference_state", PhysicalReferenceState, hw),
            ("transmitted", "/alicia_d/sdk_command", JointState, driver),
            ("measured", "/alicia_d/accepted_joint_states", JointState, driver),
            ("controller", "/alicia_controller/state", JointTrajectoryControllerState, hw),
            ("result", "/alicia_controller/follow_joint_trajectory/result", FollowJointTrajectoryActionResult, hw),
        )
        self.writer = Thread(target=self.write, name="quiesce-trace-writer", daemon=True)
        self.writer.start()
        if not self.started.wait(3.) or self.error:
            raise RuntimeError("quiesce trace cannot open: " + str(self.error))
        import rosgraph
        master = rosgraph.Master(rospy.get_name())
        pubs = dict(master.getSystemState()[0])
        for kind, topic, msg_type, caller in bindings:
            if pubs.get(topic) != [caller]:
                raise RuntimeError("quiesce trace topic owner mismatch: " + topic)
            sub = rospy.Subscriber(topic, msg_type, lambda m, k=kind, c=caller: self.record(k, m, c),
                                   queue_size=200, tcp_nodelay=True)
            self.subs.append(sub)
        until = time.monotonic() + 5.
        while time.monotonic() < until and not rospy.is_shutdown():
            if (all(s.get_num_connections() for s in self.subs)
                    and all(self.count[k] for k in ("driver", "hardware", "controller", "measured"))):
                info = dict(ready_mono_ns=time.monotonic_ns(), topics=[
                    dict(kind=k, topic=t, writer=c) for k, t, _, c in bindings])
                with (self.directory / "quiesce_trace_ready.json").open("x") as out:
                    json.dump(info, out, indent=2)
                print("QUIESCE_TRACE_READY", self.directory, flush=True)
                return
            time.sleep(.05)
        raise RuntimeError("quiesce trace subscriptions not confirmed")

    def close(self):
        for sub in self.subs:
            sub.unregister()
        if self.writer is None:
            return
        self.stopping.set()
        self.writer.join(8.)
        with (self.directory / "quiesce_trace_outcome.json").open("x") as out:
            json.dump(dict(count=dict(self.count), dropped=dict(self.dropped),
                           foreign_source=dict(self.unexpected), writer_closed=not self.writer.is_alive(),
                           writer_error=self.error), out, indent=2)
