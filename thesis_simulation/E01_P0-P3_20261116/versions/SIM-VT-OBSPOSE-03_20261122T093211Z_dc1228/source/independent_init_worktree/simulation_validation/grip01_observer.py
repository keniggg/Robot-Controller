"""The r27 simulation-only sampler and feature-only, 100 Hz shadow consumer."""
import argparse
import ast
from collections import Counter, deque
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import time

import numpy as np


E02A = "SIM-E02-A_20261118T074737Z_40d724"
E02B = "SIM-E02-B_20261118T082354Z_1ba6ab"
E03A = "SIM-E03-A_20261118T094311Z_fcba0b"
E04A = "SIM-E04-A_20261118T101611Z_abd829"
MODEL = "8bde742a3ac455140d1aa447b3d757b80fe2740b010fa316bb5083207275f940"
R0 = "R0_quality"
DT = .002
CADENCE = 5
FINGER_BODY = {"Link7": "left", "Link8": "right"}
FEATURES = ("left", "right", "valid_left", "valid_right", "missing", "expired", "age_s")
PACKET_FIELDS = {
    "source_step", "source_time_s", "source_tick", "delivery_step", "delivery_time_s",
    "source_monotonic_ns", "delivery_monotonic_ns",
    "left", "right", "valid_left", "valid_right",
}
ROBOT_FIELDS = {
    "step", "time_s", "joint_position", "joint_velocity", "actual_cad_aperture_m",
    "coordinate_opening_m", "written_reference", "commanded_gap_m", "joint_limits_ok",
    "command_limits_ok",
}
SAMPLE_SEMANTICS = (
    "Whole data record sampled after original mj_step, same-step mj_forward and original per-step guards. "
    "Force is newly recomputed forward constraint force for the post-integration qpos/qvel "
    "and the same applied position reference. It is not an average over the preceding interval."
)


def require(condition, why):
    if not condition:
        raise ValueError(why)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for part in iter(lambda: handle.read(1 << 20), b""):
            digest.update(part)
    return digest.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def lines(path):
    with Path(path).open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def emit(stream, obj):
    stream.write(json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")


def save(path, payload):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def extract_verified_definitions(path, selected):
    """Load the sealed function definitions verbatim without importing training-only Torch."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    body = []
    names = set()
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in selected:
            body.append(node)
            names.add(node.name)
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in selected:
                require(isinstance(node.value, (ast.Tuple, ast.Constant)), "Nonliteral selected constant")
                body.append(node)
                names.add(name)
    require(names == selected, "Frozen definition set changed: " + str(path))
    env = {"np": np, "math": math, "json": json, "hashlib": hashlib}
    exec(compile(ast.Module(body=body, type_ignores=[]), str(path), "exec"), env)
    return env


class FrozenDefinitions:
    """Verify sources, protocols, and the prior hold-out fold before any advice."""
    def __init__(self, versions):
        self.base = Path(versions).resolve(strict=True)
        self.receipts = {}
        self.inventory = {}
        self.sensor_path = self.file(E02A, "scripts/build_observations.py")
        sensor_cfg_path = self.file(E02A, "configs/abstract_tactile_v1.json")
        self.sensor_cfg = read(sensor_cfg_path)
        self.sensor = extract_verified_definitions(self.sensor_path, {
            "finite", "need", "quality", "descriptor", "physical_forces", "sample", "SIDES",
        })
        self.force_cutoff = read(self.file(E02B, "models/SIM_E02_B/carton_proxy/physics_config.json")
                                 )["engineering_guards"]["normal_force_positive_n"]
        self.file(E02B, "scripts/physics_fov_checked.py")
        self.r0 = extract_verified_definitions(self.file(E03A, "scripts/train_replay.py"), {
            "FEATURES", "STATES", "require", "sha", "line", "valid_rows", "rule", "reason", "publish_trial",
        })
        self.project = extract_verified_definitions(self.file(E03A, "scripts/prepare_e03a_data.py"), {
            "FEATURES", "require", "project",
        })["project"]
        train_path = self.file(E03A, "configs/training_protocol.json")
        self.train = read(train_path)
        self.train_digest = sha(train_path)
        self.expiry = self.train["quality"]["tactile_max_age_s"]
        checkpoint_path = self.file(E03A, "models/fold_0/R0.json")
        checkpoint = read(checkpoint_path)
        require(checkpoint["config_sha256"] == self.train_digest and checkpoint["split_sha256"] ==
                sha(self.file(E03A, "configs/split_manifest.json")), "Frozen R0 checkpoint provenance mismatch")
        self.params = checkpoint["selected"][R0]
        self.model_tag = "fold_0/" + R0 + "/" + sha(checkpoint_path)[:16]
        self.hold = self.params["audit_hold_ticks"]
        self.thresholds = self.params["threshold_left_right_relative"]
        self.ratio = self.params["release_to_entry_ratio"]
        # A bounded suffix implements the original hysteresis exactly only
        # under this pinned checkpoint, where entry and release thresholds
        # are both zero, so last valid contact is independent of earlier rows.
        require(self.thresholds == [0., 0.] and type(self.hold) is int and 0 <= self.hold <= 10,
                "Bounded-suffix R0 requires the sealed zero-entry-threshold fold")
        self.advice_path = self.file(E04A, "scripts/shadow_controller.py")
        advice_cfg = self.file(E04A, "configs/control_decision_protocol.json")
        self.advice_cfg = read(advice_cfg)
        self.advice_digest = sha(advice_cfg)
        name = "grip01_frozen_shadow_controller"
        spec = importlib.util.spec_from_file_location(name, str(self.advice_path))
        self.advice = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.advice)
        sc = self.sensor_cfg
        require(sc["physics_dt_s"] == DT and sc["sample_every_steps"] == CADENCE
                and sc["max_sample_age_s"] == self.expiry
                and self.advice_cfg["timing"]["tactile_max_source_age_s"] == self.expiry
                and self.advice_cfg["timing"]["decision_tick_s"] == DT * CADENCE
                and tuple(self.r0["FEATURES"]) == FEATURES, "Frozen timing or feature schema disagreed")

    def file(self, version, rel):
        folder = self.base / version
        if version not in self.inventory:
            idx = folder / "SHA256SUMS"
            self.receipts[str(idx)] = sha(idx)
            self.inventory[version] = {name: digest for digest, name in
                                       (item.split("  ", 1) for item in idx.read_text().splitlines() if item)}
        file = (folder / rel).resolve(strict=True)
        require(folder in file.parents, "Frozen observer input escaped its archive")
        actual = sha(file)
        require(self.inventory[version].get(rel) == actual, "Sealed source identity mismatch: " + str(file))
        self.receipts[str(file)] = actual
        return file

    def controller(self):
        return self.advice.ShadowController(self.advice_cfg, self.advice_digest)

    def infer(self, x):
        return self.r0["rule"](x, self.thresholds, self.ratio, self.hold, self.expiry, True)


def numeric(v):
    return type(v) in (float, int) and math.isfinite(v)


def vector(measurement, key):
    values = measurement[key]
    require(type(values) is list and len(values) == 8 and all(map(numeric, values)),
            "Invalid original public feedback vector: " + key)
    return [float(v) for v in values]


def check_clock(step, stamp, previous, prior_stamp):
    require(type(step) is int and step == previous + 1 and numeric(stamp) and
            stamp > prior_stamp and abs(stamp - step * DT) < 1e-7, "Unexpected native step or time")


def pose_public(m, step, stamp, joint_ranges, command_ranges):
    q, v, ctrl = (vector(m, key) for key in ("joint_qpos", "joint_qvel", "ctrl"))
    gap = m["aperture_m"]
    require(numeric(gap), "No native model aperture")
    return {
        "step": step, "time_s": stamp, "joint_position": q, "joint_velocity": v,
        "actual_cad_aperture_m": gap, "coordinate_opening_m": q[-1] - q[-2],
        "written_reference": ctrl, "commanded_gap_m": ctrl[-1] - ctrl[-2],
        "joint_limits_ok": all(lo - 1e-9 <= p <= hi + 1e-9 for p, (lo, hi) in zip(q, joint_ranges)),
        "command_limits_ok": all(lo - 1e-9 <= p <= hi + 1e-9 for p, (lo, hi) in zip(ctrl, command_ranges)),
    }


class SensorProducer:
    """This simulator-side boundary alone may inspect raw force and pair identities."""
    def __init__(self, sources, run_id, policy):
        self.sources, self.run_id = sources, run_id
        self.delay = policy.get("delay_steps", 0)
        self.drop = frozenset(policy.get("drop_source_ticks", ()))
        require(type(self.delay) is int and self.delay in (0, 15) and
                all(type(t) is int and 1 <= t <= 800 for t in self.drop),
                "Only declared 0/15-step delay or pre-frozen positive drop indices are permitted")
        self.pending = deque()
        self.condition = sources.sensor_cfg["conditions"]["nominal"]

    def acquire(self, step, stamp, contacts, acquisition_ns):
        require(type(contacts) is list, "Missing guarded MuJoCo contact batch")
        forces = {"left": 0., "right": 0.}
        for row in contacts:
            pair = {row["body1"], row["body2"]}
            matched = next((body for body in FINGER_BODY if pair == {"diagnostic_target", body}), None)
            require(type(row["target_finger"]) is bool and row["target_finger"] == (matched is not None),
                    "Unexpected native finger pair qualification")
            if matched is None:
                continue
            f, distance = row["normal_force_n"], row["distance_m"]
            require(numeric(f) and numeric(distance), "Invalid native force/distance")
            if f > self.sources.force_cutoff and distance <= 0.:
                forces[FINGER_BODY[matched]] += f
        # A single source row is evaluated with the unchanged E02-A response
        # and descriptor. Its slot zero is local indexing only, not physical t=0.
        source = dict(run_id=self.run_id, trial_id=self.run_id, timestamp_sim=stamp,
                      left_contact_force_gt=forces["left"], right_contact_force_gt=forces["right"])
        _, delivered = self.sources.sensor["sample"]([source], self.sources.sensor_cfg, self.condition)
        require(len(delivered) == 1, "Sealed E02-A sample unavailable")
        obs = delivered[0]["tactile_observation"]
        require(obs["source_type"] == "abstract_simulation" and obs["valid_mask"] == [True, True],
                "Frozen observation descriptor changed")
        source_tick = step // CADENCE
        dropped = source_tick in self.drop
        packet = dict(source_step=step, source_time_s=stamp, source_tick=source_tick,
                      source_monotonic_ns=acquisition_ns, left=obs["virtual_tactile_left"],
                      right=obs["virtual_tactile_right"], valid_left=True, valid_right=True)
        if not dropped:
            self.pending.append((step + self.delay, packet))
        return {**packet, "scheduled_delivery_step": None if dropped else step + self.delay,
                "attempt_status": "dropped_assumed" if dropped else "scheduled"}

    def deliver(self, step, stamp):
        delivered = []
        while self.pending and self.pending[0][0] <= step:
            due, packet = self.pending.popleft()
            require(due == step, "A scheduled delivery missed its observed source tick")
            delivered.append({**packet, "delivery_step": step, "delivery_time_s": stamp,
                              "delivery_monotonic_ns": time.monotonic_ns()})
        return delivered


def sealed_projection(bundle, clocks, delivered):
    attempted = {step: {"physics_step": step, "timestamp_sim": t} for step, t in clocks}
    sources = [(p["source_tick"], p["source_step"], p["source_time_s"], p["delivery_step"],
                p["delivery_time_s"], (p["left"], p["right"])) for p in delivered]
    return bundle.project(attempted, sources, bundle.expiry)


def make_advice_packet(bundle, run_id, public, estimate, origin, delivery):
    keys = bundle.advice.CONTACT - {"source_time_s", "delivery_time_s"}
    tactile = {k: estimate[k] for k in sorted(keys)}
    tactile.update(source_time_s=origin, delivery_time_s=delivery)
    t = public["time_s"]
    robot = dict(valid=public["command_limits_ok"], joint_limits_ok=public["joint_limits_ok"],
                 opening_m=public["coordinate_opening_m"], commanded_gap_m=public["commanded_gap_m"],
                 source_time_s=t, delivery_time_s=t)
    return dict(timestamp_sim=t, source_group_id=run_id, estimator_id=R0,
                controller_mode="SHADOW_EVALUATE", contact=tactile, robot=robot,
                visual=dict(observation_valid=False, target_localization_valid=False,
                            source_time_s=None, delivery_time_s=None), planning=None)


class FeatureConsumer:
    """Receive successful projections only. There is no contact or simulator API here."""
    def __init__(self, bundle, run_id):
        self.bundle, self.run_id = bundle, run_id
        self.rows = deque(maxlen=bundle.hold + 1)
        self.adviser = bundle.controller()
        self.latest = None

    def accept(self, public, packets, phase):
        require(set(public) == ROBOT_FIELDS, "Nonpublic field entered the estimator")
        t, step = public["time_s"], public["step"]
        require(all(set(p) == PACKET_FIELDS and p["source_step"] <= p["delivery_step"] <= step
                    and p["source_time_s"] <= p["delivery_time_s"] <= t and p["valid_left"] is True
                    and p["valid_right"] is True and all(numeric(p[k]) and 0. <= p[k] < 1. for k in ("left", "right"))
                    for p in packets), "Unexpected or future tactile packet")
        previous = self.latest["source_step"] if self.latest else None
        for packet in packets:
            require(self.latest is None or packet["source_step"] > self.latest["source_step"],
                    "Duplicate/out-of-order delivery would refresh a sample")
            self.latest = packet
        x, _ = sealed_projection(self.bundle, [(step, t)], [self.latest] if self.latest else [])
        features = x[0]
        self.rows.append(features)
        raw_state = int(self.bundle.infer(np.asarray(self.rows, dtype=np.float32))[-1])
        good = bool(self.bundle.r0["valid_rows"](x, self.bundle.expiry)[0])
        origin = self.latest["source_time_s"] if self.latest else None
        delivery = self.latest["delivery_time_s"] if self.latest else None
        estimate = dict(
            raw_state=raw_state if raw_state >= 0 else None,
            raw_state_scope="current_tactile" if good else (
                "finite_historical_hold_audit_only" if raw_state >= 0 else "unavailable"),
            contact_state=self.bundle.r0["STATES"][raw_state] if good else None,
            contact_state_id=raw_state if good else None, scores=None, score_calibrated=False,
            decision_valid=good, reject_reason=None if good else self.bundle.r0["reason"](features),
            left_input_valid=bool(features[2]), right_input_valid=bool(features[3]),
            input_age_s=round(t - origin, 12) if origin is not None else None, decision_time_s=t,
            model_version=self.bundle.model_tag, config_version=self.bundle.train_digest[:16],
            slip=dict(value=None, valid=False), stability=dict(value=None, valid=False),
        )
        r0_ns = time.monotonic_ns()
        advisory_input = make_advice_packet(self.bundle, self.run_id, public, estimate, origin, delivery)
        advice = self.adviser.step(advisory_input)
        e04_ns = time.monotonic_ns()
        require(advice["motion_permitted"] is False, "Positive movement is outside shadow authority")
        state = "valid" if good else "expired" if bool(features[5]) else "missing"
        return dict(
            r0=dict(decision_time_s=t, methods={R0: estimate}), advice=advice, input=advisory_input,
            clock=dict(decision_step=step, decision_time_s=t,
                       source_step=self.latest["source_step"] if self.latest else None,
                       delivery_step=self.latest["delivery_step"] if self.latest else None,
                       source_time_s=origin, delivery_time_s=delivery,
                       r0_produced_monotonic_ns=r0_ns, e04_produced_monotonic_ns=e04_ns),
            status=state, new_sample=good and self.latest["source_step"] != previous, phase=phase,
        )


class LiveObserver:
    """Read-only online callback behind the original worker's physical guard."""
    def __init__(self, output_dir, versions, run_id, model_sha256, joint_limits, command_limits, policy=None):
        require(model_sha256 == MODEL and type(run_id) is str and run_id,
                "Expected the original guarded r27 model identity")
        self.out, self.run_id = Path(output_dir), run_id
        self.model_digest = model_sha256
        self.bundle = FrozenDefinitions(versions)
        self.policy = policy or {"delay_steps": 0, "drop_source_ticks": []}
        self.producer = SensorProducer(self.bundle, run_id, self.policy)
        self.consumer = FeatureConsumer(self.bundle, run_id)
        self.joint_ranges, self.command_ranges = tuple(map(tuple, joint_limits)), tuple(map(tuple, command_limits))
        require(all(len(a) == 8 and all(len(v) == 2 and v[0] <= v[1] and
                                       all(math.isfinite(float(i)) for i in v) for v in a)
                    for a in (self.joint_ranges, self.command_ranges)),
                "Missing eight-axis compiled joint or command ranges")
        self.out.mkdir(parents=True, exist_ok=False)
        self.files = {name: (self.out / (name + ".jsonl")).open("x", encoding="utf-8")
                      for name in ("abstract_raw", "abstract_delivery", "public_feedback", "online_decisions")}
        self.closed = False
        self.last_step, self.last_stamp = 0, 0.
        self.counts = Counter()
        self.actions = Counter()
        self.cpu_ns = 0
        emit(self.files["abstract_raw"], dict(source_step=0, source_time_s=0., source_tick=0,
                                              attempt_status="not_observed", left=None, right=None,
                                              valid_left=False, valid_right=False))

    def after_step(self, step, time_s, phase, measurement):
        require(not self.closed, "Closed observer received a step")
        before = time.monotonic_ns()
        check_clock(step, time_s, self.last_step, self.last_stamp)
        self.last_step, self.last_stamp = step, time_s
        public = pose_public(measurement, step, time_s, self.joint_ranges, self.command_ranges)
        emit(self.files["public_feedback"], public)
        if step % CADENCE:
            self.cpu_ns += time.monotonic_ns() - before
            return None
        abstract = self.producer.acquire(step, time_s, measurement["contact_pairs"], before)
        emit(self.files["abstract_raw"], abstract)
        self.counts[abstract["attempt_status"]] += 1
        packets = self.producer.deliver(step, time_s)
        for item in packets:
            emit(self.files["abstract_delivery"], item)
        self.counts["delivered"] += len(packets)
        output = self.consumer.accept(public, packets, phase)
        self.counts["decisions"] += 1
        self.counts[output["status"]] += 1
        self.actions[output["advice"]["proposed_action"]] += 1
        emit(self.files["online_decisions"], output)
        # Durable enough for the original worker's bounded failure path.
        for stream in self.files.values():
            stream.flush()
        self.cpu_ns += time.monotonic_ns() - before
        return output

    def close(self):
        if self.closed:
            return
        self.closed = True
        for stream in self.files.values():
            stream.close()
        save(self.out / "observer_summary.json", dict(
            run_id=self.run_id, model_sha256=self.model_digest, physical_steps_seen=self.last_step,
            final_simulation_time_s=self.last_stamp, counts=dict(self.counts), advisory_counts=dict(self.actions),
            pending_after_recording=len(self.producer.pending), observer_synchronous_wall_s=self.cpu_ns / 1e9,
            sample_semantics=SAMPLE_SEMANTICS, delay_steps=self.producer.delay, drop_source_ticks=sorted(self.producer.drop),
            source_zero_available=False, start_time_s=0., clock_step_s=DT, sample_every_steps=CADENCE,
            source_hashes=self.bundle.receipts, frozen_r0_symbols=sorted(
                k for k in self.bundle.r0 if k not in {"np", "math", "hashlib", "json", "__builtins__"}),
            training_framework_imported=False, fold_scope="pinned fold_0 for r27 interface, accuracy not evaluated",
            visual_target_localization_available=False, ground_truth_in_consumer=False,
            abstract_tactile_calibrated=False, assumed_transport=bool(self.producer.delay or self.producer.drop),
            artifacts={name + ".jsonl": sha(self.out / (name + ".jsonl")) for name in self.files},
        ))


def offline_recompute(versions, online, out):
    bundle = FrozenDefinitions(versions)
    summary = read(online / "observer_summary.json")
    for name, expected in summary["artifacts"].items():
        require(sha(online / name) == expected, "Online artifact digest mismatch: " + name)
    require(bundle.receipts == summary["source_hashes"], "Frozen source contract differs across replay")
    valid_public = [p for p in lines(online / "public_feedback.jsonl") if p["step"] % CADENCE == 0]
    packets = list(lines(online / "abstract_delivery.jsonl"))
    raw_stream = list(lines(online / "abstract_raw.jsonl"))
    originals = list(lines(online / "online_decisions.jsonl"))
    require(len(valid_public) == len(originals) > 0
            and len(raw_stream) == len(originals) + 1 and raw_stream[0]["attempt_status"] == "not_observed",
            "Online 100 Hz projection or absent initial observation incomplete")
    require(all(set(p) == ROBOT_FIELDS for p in valid_public) and all(set(p) == PACKET_FIELDS for p in packets),
            "Nonpublic replay field")
    by_step = {row["step"]: row["time_s"] for row in valid_public}
    received = {row["source_step"]: row for row in packets}
    require(len(received) == len(packets) and set(received) <= {a["source_step"] for a in raw_stream[1:]},
            "Duplicate or unrecorded source deliveries")
    for attempt in raw_stream[1:]:
        step = attempt["source_step"]
        due = step + summary["delay_steps"]
        if attempt["source_tick"] in summary["drop_source_ticks"]:
            require(attempt["attempt_status"] == "dropped_assumed" and step not in received,
                    "Dropped sample unexpectedly delivered")
        elif due in by_step:
            packet = received[step]
            require(packet["delivery_step"] == due and packet["delivery_time_s"] == by_step[due] and
                    all(packet[k] == attempt[k] for k in
                        ("source_step", "source_time_s", "source_tick", "source_monotonic_ns",
                         "left", "right", "valid_left", "valid_right")),
                    "A delivered packet changed source response, sample time or due time")
        else:
            require(step not in received, "Packet delivered after the sealed trial")
    clocks = [(p["step"], p["time_s"]) for p in valid_public]
    x, audit = sealed_projection(bundle, clocks, packets)
    times = audit["decision_time_s"]
    raw = bundle.infer(x)
    gated = np.where(bundle.r0["valid_rows"](x, bundle.expiry), raw, -1)
    out.mkdir(exist_ok=False, parents=True)
    reconstructed = out / "offline_r0.jsonl"
    bundle.r0["publish_trial"](
        reconstructed, x, times, audit["source_time_s"], audit["delivery_time_s"], {R0: (raw, gated, None)},
        {R0: bundle.model_tag}, bundle.train_digest[:16], bundle.train,
    )
    estimator_exact = [a == b["r0"] for a, b in zip(lines(reconstructed), originals)]
    adviser = bundle.controller()
    decisions_exact = []
    with (out / "offline_advice.jsonl").open("x", encoding="utf-8") as stream:
        for i, (row, original, public) in enumerate(zip(lines(reconstructed), originals, valid_public)):
            origin = float(audit["source_time_s"][i])
            delivery = float(audit["delivery_time_s"][i])
            packet = make_advice_packet(bundle, summary["run_id"], public, row["methods"][R0],
                                        origin if math.isfinite(origin) else None,
                                        delivery if math.isfinite(delivery) else None)
            advice = adviser.step(packet)
            decisions_exact.append(advice == original["advice"] and packet == original["input"])
            emit(stream, dict(input=packet, advice=advice))
    cut = max(1, len(x) // 2)
    prefix = bundle.infer(x[:cut])
    prefix_exact = int(np.sum(raw[:cut] == prefix))
    prefix_adviser = bundle.controller()
    prefix_advice_exact = sum(prefix_adviser.step(row["input"]) == row["advice"] for row in originals[:cut])
    passed = (len(estimator_exact) == len(originals) and all(estimator_exact + decisions_exact)
              and prefix_exact == prefix_advice_exact == cut)
    save(out / "online_offline_match.json", dict(
        status="PASS" if passed else "FAIL", run_id=summary["run_id"], rows=len(originals),
        exact_online_r0=sum(estimator_exact), exact_online_advice=sum(decisions_exact),
        prefix_ticks_checked=cut, prefix_exact_matches=prefix_exact,
        prefix_advice_exact_matches=prefix_advice_exact,
        initial_observation_missing=True, independent_compiled_full_frozen_rule=True,
        delivered_schedule_checked=True, raw_contact_trace_opened=False,
        online_sha256=summary["artifacts"],
        offline_artifacts={name: sha(out / name) for name in ("offline_r0.jsonl", "offline_advice.jsonl")},
    ))
    require(passed, "Offline reconstruction disagrees with original online records")
    print(f"{len(originals)} sealed online decisions, R0 and E04 reconstructed exactly")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--online", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    offline_recompute(args.versions, args.online, args.output)
