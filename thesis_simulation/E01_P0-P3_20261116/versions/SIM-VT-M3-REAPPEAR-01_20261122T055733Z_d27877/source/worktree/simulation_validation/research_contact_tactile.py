"""Frozen abstract sensing and single irreversible contact-stop authorization.

There is no simulator step, renderer, actuator writer, or input of physical
contact labels to the estimator in this adapter. The worker filters model
contacts through its independent guard before supplying the sensor producer.
"""
import json
import math
from pathlib import Path
from time import monotonic_ns

from .grip01_observer import (
    CADENCE,
    DT,
    R0,
    FeatureConsumer,
    FrozenDefinitions,
    SensorProducer,
    pose_public,
    save,
    sha,
)
from .grip01_stop import GripStop, HOLD_PHASE

MODEL_SHA = "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57"
PROTOCOL_ROLE = "CARTON_FIRST_CONTACT_INSPECTION_V1"
SINGLE = frozenset(("left_only_contact","right_only_contact"))
BILATERAL = "bilateral_contact"
NO_CONTACT = "no_contact"
ACCEPTED_SENSOR_PHASES = {"finger_closing", HOLD_PHASE, "limited_closure", "stopped_observation"}
SOURCE_TIME_EPS = 1e-7


def need(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def vector(values):
    result = [float(x) for x in values]
    need(len(result) == 8 and all(math.isfinite(x) for x in result),
         "CONTACT_COOBS_EXPECTED_EIGHT_FINITE_VALUES")
    return result


def event_file(out, filename):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    return (out / filename).open("x", encoding="utf-8", buffering=1)


def emit(stream, row):
    stream.write(json.dumps(row, ensure_ascii=False, separators=(",",":"),
                            allow_nan=False) + "\n")


def guard_to_sensor(rows, phase):
    """Translate the allowed solved region forces into the sealed producer API."""
    if rows is None:
        return None
    need(isinstance(rows, list), "CONTACT_COOBS_SENSOR_CONTACT_SCHEMA")
    pairs = []
    for row in rows:
        if not row.get("target_finger", False):
            continue
        if not (phase in ACCEPTED_SENSOR_PHASES and row.get("pad_region_qualified") is True
                and row.get("active_force_contact") is True and row["efc_address"] >= 0):
            continue
        actual = {row["body1"], row["body2"]}
        need(actual in ({"diagnostic_target","Link7"},{"diagnostic_target","Link8"}),
             "CONTACT_COOBS_SENSOR_FINGER_SIDE_IDENTITY")
        distance, force = float(row["distance_m"]), float(row["normal_force_n"])
        need(math.isfinite(distance) and math.isfinite(force) and
             distance <= 0.0 and force > 0.0, "CONTACT_COOBS_SENSOR_SOLVED_CONTACT_INVARIANT")
        pairs.append(dict(body1=row["body1"], body2=row["body2"], target_finger=True,
                          distance_m=distance, normal_force_n=force))
    return pairs


class ContactTactile:
    """Convert solved forces and deliver only frozen abstract features to R0."""

    def __init__(self, output, versions, run_id, trial_id, model_sha256,
                 source_step, source_time_s, joint_limits, command_limits):
        need(model_sha256 == MODEL_SHA and type(source_step) is int and source_step >= 0 and
             math.isfinite(source_time_s), "CONTACT_COOBS_TACTILE_SOURCE_IDENTITY")
        self.out = Path(output)
        self.run_id = run_id
        self.trial_id = trial_id
        self.model_sha256 = model_sha256
        self.origin_step = self.last_step = source_step
        self.origin_time_s = self.last_time_s = source_time_s
        self.joint_limits = tuple(map(tuple, joint_limits))
        self.command_limits = tuple(map(tuple, command_limits))
        need(all(len(b)==8 and all(len(r)==2 and math.isfinite(float(r[0])) and
                 math.isfinite(float(r[1])) and r[0]<=r[1] for r in b)
                 for b in (self.joint_limits,self.command_limits)),
             "CONTACT_COOBS_TACTILE_COMPILED_RANGE_INVALID")
        self.bundle = FrozenDefinitions(versions)
        self.latest = None
        self.latest_due_fault = None
        self.first_valid_nonzero_delivery = None
        self.closed = False
        self.samples = self.deliveries = self.decisions = self.nonzero_deliveries = 0
        self.files = {key:event_file(self.out, filename) for key,filename in (
            ("samples","abstract_samples.jsonl"), ("deliveries","abstract_deliveries.jsonl"),
            ("estimates","r0_decisions.jsonl"),
        )}
        self.reset()

    def reset(self):
        """Reset only before the first actual integration of this source."""
        need(not self.closed and self.last_step == self.origin_step and
             self.samples == self.deliveries == self.decisions == 0,
             "CONTACT_COOBS_TACTILE_MUTATION_AFTER_RUN_START")
        self.latest = self.latest_due_fault = None
        self.producer = SensorProducer(self.bundle, self.run_id, {})
        self.consumer = FeatureConsumer(self.bundle, self.run_id)

    def preflight(self):
        """Same-instance dependency and reset receipt. No fabricated sample."""
        need(not self.closed and self.last_step == self.origin_step and self.latest is None,
             "CONTACT_COOBS_TACTILE_PREFLIGHT_STATE")
        return {"status":"READY_FOR_SAME_PROCESS_ACQUISITION", "run_id":self.run_id,
                "trial_id":self.trial_id, "source_step":self.origin_step,
                "source_time_s":self.origin_time_s, "wall_ns":monotonic_ns(),
                "sample_every_steps":CADENCE, "max_sample_age_s":self.bundle.expiry,
                "receiver_reset":True, "tactile_samples":self.samples, "physically_delivered_samples":self.deliveries,
                "source_hashes":self.bundle.receipts, "first_sample_available":False}

    def _clock(self, source_step, time_s, expected_step):
        need(type(source_step) is int and source_step == expected_step and math.isfinite(time_s) and
             abs(time_s - (self.origin_time_s+(source_step-self.origin_step)*DT)) <= SOURCE_TIME_EPS,
             "CONTACT_COOBS_TACTILE_ABSOLUTE_CLOCK")

    def _tag(self):
        return {"run_id":self.run_id, "trial_id":self.trial_id,
                "clock_domain":"same_process_monotonic_ns", "model_sha256":self.model_sha256,
                "modality":"abstract_tactile", "phase_family":PROTOCOL_ROLE}

    def after_step(self, source_step, time_s, phase, measurement):
        """The caller has already integrated and passed the physical guard."""
        need(not self.closed, "CONTACT_COOBS_TACTILE_OBSERVER_CLOSED")
        self._clock(source_step, time_s, self.last_step+1)
        need(time_s > self.last_time_s, "CONTACT_COOBS_TACTILE_TIME_NOT_INCREASING")
        self.last_step, self.last_time_s = source_step, time_s
        if (source_step-self.origin_step) % CADENCE:
            return None
        accepted = guard_to_sensor(measurement.get("contact_pairs"), phase)
        public = pose_public(measurement, source_step, time_s, self.joint_limits, self.command_limits)
        started_ns = monotonic_ns()
        common = self._tag()
        if accepted is None:
            self.latest_due_fault = "missing_due_sample"
            emit(self.files["samples"], {**common,"source_step":source_step,"source_time_s":time_s,
                 "acquisition_started_monotonic_ns":started_ns,"attempt_status":"missing_due_sample",
                 "left":None,"right":None,"valid_left":False,"valid_right":False})
            packets = []
        else:
            self.latest_due_fault = None
            raw = self.producer.acquire(source_step,time_s,accepted,started_ns)
            emit(self.files["samples"], {**common, **raw, "acquisition_started_monotonic_ns":started_ns,
                  "acquisition_finished_monotonic_ns":monotonic_ns()})
            packets = self.producer.deliver(source_step,time_s)
            need(len(packets)==1, "CONTACT_COOBS_TACTILE_NOMINAL_DELIVERY_NOT_SINGLE")
        self.samples += 1
        publish_ns = monotonic_ns()
        for packet in packets:
            # Real receipt marks are kept separate from the unchanged R0 packet.
            received_ns = monotonic_ns()
            nonzero = packet["left"]>0.0 or packet["right"]>0.0
            delivery = {**common, **packet, "publish_monotonic_ns":publish_ns,
                        "receive_monotonic_ns":received_ns,
                        "response_class":"valid_nonzero" if nonzero else "valid_zero",
                        "sample_id":f"{self.run_id}:T:{packet['source_step']}"}
            emit(self.files["deliveries"], delivery)
            if nonzero and self.first_valid_nonzero_delivery is None:
                self.first_valid_nonzero_delivery = delivery
            self.deliveries += 1
            self.nonzero_deliveries += int(nonzero)
        used_ns = monotonic_ns()
        result = self.consumer.accept(public,packets,phase)
        if self.latest_due_fault:
            result["supervisor_quality"] = self.latest_due_fault
        estimate = result["r0"]["methods"][R0]
        latest = self.consumer.latest
        self.latest = {**common,"status":result["status"],"sample_step":latest["source_step"] if latest else None,
            "sample_time_s":latest["source_time_s"] if latest else None,
            "delivery_step":latest["delivery_step"] if latest else None,
            "delivery_time_s":latest["delivery_time_s"] if latest else None,
            "decision_step":source_step,"decision_time_s":time_s,
            "used_monotonic_ns":used_ns,"contact_state":estimate["contact_state"],
            "r0_valid":estimate["decision_valid"],"left":latest["left"] if latest else None,
            "right":latest["right"] if latest else None,
            "valid_left":latest["valid_left"] if latest else False,
            "valid_right":latest["valid_right"] if latest else False,
            "sample_id":f"{self.run_id}:T:{latest['source_step']}" if latest else None,
            "new_sample":result["new_sample"],"phase":phase}
        emit(self.files["estimates"], {**common, **result, "legal_input":self.latest,
             "decision_used_monotonic_ns":used_ns,"consumer_finished_monotonic_ns":monotonic_ns(),
             "e04_advisory_only":True})
        self.decisions += 1
        return self.current(source_step,time_s)

    def current(self, source_step, time_s):
        """Feature-only read; reuse retains original source clock and ages."""
        self._clock(source_step,time_s,self.last_step)
        if self.latest is None or self.latest["sample_step"] is None:
            return {"status":"missing", "usable":False,"valid_nonzero":False,"sample_id":None,
                    "contact_state":None,"sample_step":None,"sample_time_s":None,
                    "delivery_step":None,"delivery_time_s":None,"age_s":None,"left":None,"right":None}
        data = self.latest
        need(data["sample_step"]<=data["delivery_step"]<=source_step and
             data["sample_time_s"]<=data["delivery_time_s"]<=time_s,
             "CONTACT_COOBS_TACTILE_CAUSAL_READ_FAILURE")
        age = round(time_s-data["sample_time_s"],12)
        status = ("expired" if age > self.bundle.expiry else
                  self.latest_due_fault or data["status"])
        usable = (status=="valid" and data["r0_valid"] and data["valid_left"] and data["valid_right"])
        return {**data,"status":status,"usable":usable,"age_s":age,
                "used_at_step":source_step,"used_at_time_s":time_s,
                "contact_state":data["contact_state"] if usable else None,
                "valid_nonzero":bool(usable and (data["left"]>0.0 or data["right"]>0.0))}

    def ready(self, source_step, time_s):
        return self.current(source_step,time_s)["usable"]

    def close(self):
        if self.closed:
            return
        self.closed = True
        for stream in self.files.values():
            stream.close()
        save(self.out/"tactile_summary.json", {**self._tag(),"physical_boundaries_seen":self.last_step-self.origin_step,
             "source_step_origin":self.origin_step,"source_time_origin_s":self.origin_time_s,
             "last_source_step":self.last_step,"last_source_time_s":self.last_time_s,
             "samples_attempted":self.samples,"packets_delivered":self.deliveries,
             "r0_decisions":self.decisions,"valid_nonzero_delivered":self.nonzero_deliveries,
             "first_valid_nonzero_delivery":self.first_valid_nonzero_delivery,
             "source_hashes":self.bundle.receipts,"sensor_force_cutoff_n":self.bundle.force_cutoff,
             "expiry_s":self.bundle.expiry,"physics_dt_s":DT,"sampling_every_steps":CADENCE,
             "artifact_sha256":{Path(s.name).name:sha(s.name) for s in self.files.values()}})


class ContactStop:
    """First contact observation supervisor using the accepted GripStop writer contract."""

    def __init__(self, output, run_id, trial_id, curve_id, initial_reference, final_reference,
                 closure_start_source_step, closure_start_time_s, closing_steps, *,
                 rate_per_side_m_s):
        need(type(closure_start_source_step) is int and math.isfinite(closure_start_time_s)
             and math.isfinite(rate_per_side_m_s) and rate_per_side_m_s > 0.0,
             "CONTACT_COOBS_CLOSURE_SCOPED_RATE_REQUIRED")
        self.out = Path(output)
        self.run_id = run_id
        self.trial_id = trial_id
        self.curve_id = curve_id
        self.start_step = closure_start_source_step
        self.start_time_s = closure_start_time_s
        self.rate_per_side_m_s = rate_per_side_m_s
        self.closing_steps = closing_steps
        self.log = event_file(self.out,"stop_receipts.jsonl")
        self.stop = GripStop(run_id,trial_id,curve_id,vector(initial_reference),vector(final_reference),
                             1,closing_steps,emit=self._backend_event)
        self.last_feedback = closure_start_source_step
        self.last_clock_s = closure_start_time_s
        self.request_source_step = self.takeover_source_step = self.stop_confirm_source_step = None
        self.low_speed_start_step = None
        self.last_feedback_qpos = None
        self.request_qpos = None
        self.min_after_request_opening_m = None
        self.first_confirmed_packet = None
        self.first_unilateral_packet = None
        self.last_consumed_packet = None
        self.reason = None
        self.termination_reason = None
        self.prestart_locked = False
        self.closed = False

    @property
    def latched(self):
        return self.stop.latched or self.prestart_locked

    @property
    def done(self):
        return self.termination_reason is not None

    def _backend_event(self, row):
        absolute = self.start_step+row["step"]
        simulation_time_s = self.last_clock_s
        data = {**row, "source_step":absolute, "simulation_time_s":simulation_time_s,
                "component_step":row["step"],"component_time_s":row["time_s"],
                "scope":PROTOCOL_ROLE}
        if "effective_write_step" in row:
            data["effective_write_source_step"] = self.start_step+row["effective_write_step"]
        if "next_integration_step" in row:
            data["next_integration_source_step"] = self.start_step+row["next_integration_step"]
        if row["event"]=="hold_reference_written":
            self.takeover_source_step = absolute
        if row["event"]=="hold_feedback_confirmed":
            data["cad_proxy_aperture_m"] = data.pop("aperture_m")
            data["joint_coordinate_opening_m"] = data.pop("signed_opening_m")
        emit(self.log,data)

    def _event(self, name, source_step, time_s, **fields):
        emit(self.log,dict(event=name,source_step=source_step,simulation_time_s=time_s,
                           wall_ns=monotonic_ns(),scope=PROTOCOL_ROLE,run_id=self.run_id,
                           trial_id=self.trial_id,curve_id=self.curve_id,**fields))

    def _local(self, source_step, time_s):
        n=source_step-self.start_step
        elapsed=float(n*DT)
        need(type(source_step) is int and n>=0 and
             abs(time_s-self.start_time_s-elapsed)<=SOURCE_TIME_EPS, "CONTACT_COOBS_STOP_ABSOLUTE_CLOCK")
        self.last_clock_s=time_s
        return n,elapsed

    def _latch(self, source_step, time_s, reason, tactile):
        if self.latched:
            return
        self.reason=reason
        self.request_source_step=source_step
        self.request_qpos=self.last_feedback_qpos
        self.min_after_request_opening_m=(self.request_qpos[-1]-self.request_qpos[-2]
                                         if self.request_qpos is not None else None)
        self._event("stop_request_origin",source_step,time_s,reason=reason,tactile_sample_id=tactile.get("sample_id"),
                    tactile_contact_state=tactile.get("contact_state"),tactile_age_s=tactile.get("age_s"),
                    tactile_sample_step=tactile.get("sample_step"),tactile_delivery_step=tactile.get("delivery_step"),
                    r0_decision_step=tactile.get("decision_step"))
        if not self.stop.active:
            # No eligible decreasing reference was ever active. Do not make a
            # takeover claim, and permanently disarm this startup.
            self.prestart_locked=True
            self.termination_reason="PRE_CLOSURE_DISARMED_"+reason
            self._event("pre_closure_disarmed",source_step,time_s,reason=reason,
                        physical_takeover_claimed=False)
            return
        n,t=self._local(source_step,time_s)
        receipt=self.stop.request(f"{self.trial_id}:{source_step}",self.run_id,self.curve_id,n,t,reason)
        need(receipt["accepted"], "CONTACT_COOBS_ORIGINAL_GRIP_STOP_REJECTED:"+receipt["reason"])

    def observe(self, source_step, time_s, tactile):
        """Run immediately after actual pre-guarded feedback and tactile."""
        n,_=self._local(source_step,time_s)
        need(source_step==self.last_feedback,"CONTACT_COOBS_STOP_OBSERVATION_WITHOUT_FEEDBACK")
        if self.done:
            return
        if tactile.get("usable") is not True:
            self._latch(source_step,time_s,"TACTILE_"+tactile.get("status","missing").upper(),tactile)
            return
        stamp=tactile.get("sample_id")
        need(stamp and tactile["sample_step"]<=tactile["delivery_step"]<=source_step and
             tactile["sample_time_s"]<=tactile["delivery_time_s"]<=time_s,
             "CONTACT_COOBS_STOP_CAUSAL_FEATURE_REQUIRED")
        if stamp==self.last_consumed_packet:
            self._finish_if_exhausted(n,source_step,time_s)
            return
        self.last_consumed_packet=stamp
        state=tactile["contact_state"]
        if self.latched:
            if self.first_confirmed_packet is not None and state==NO_CONTACT:
                self.termination_reason="CONTACT_LOST_AFTER_LATCH"
                self._event("contact_lost_after_latch",source_step,time_s,tactile_sample_id=stamp)
            return
        if state==BILATERAL and tactile["valid_nonzero"]:
            self._confirm(source_step,time_s,tactile)
        elif state in SINGLE and tactile["valid_nonzero"]:
            prior=self.first_unilateral_packet
            if prior is None:
                self.first_unilateral_packet=(state,stamp,tactile["sample_step"])
                self._event("unilateral_closure_paused",source_step,time_s,state=state,tactile_sample_id=stamp)
            elif prior[0]==state and tactile["sample_step"]-prior[2]==CADENCE:
                self._confirm(source_step,time_s,tactile)
            else:
                self._latch(source_step,time_s,"UNILATERAL_CONFIRMATION_INCONSISTENT",tactile)
        elif self.first_unilateral_packet is not None:
            self._latch(source_step,time_s,"UNILATERAL_CONFIRMATION_LOST",tactile)
        self._finish_if_exhausted(n,source_step,time_s)

    def _finish_if_exhausted(self, n, source_step, time_s):
        if not self.latched and n>=self.closing_steps+1:
            self.termination_reason="BOUNDED_CLOSURE_EXHAUSTED"
            self._event("bounded_closure_exhausted",source_step,time_s,closing_steps=self.closing_steps,
                        confirmed_contact=False)

    def _confirm(self, source_step, time_s, tactile):
        self.first_confirmed_packet=tactile["sample_id"]
        self._event("r0_contact_confirmed",source_step,time_s,state=tactile["contact_state"],
                    tactile_sample_id=tactile["sample_id"],r0_decision_step=tactile["decision_step"],
                    required_independent_count=2 if tactile["contact_state"] in SINGLE else 1)
        self._latch(source_step,time_s,"R0_FIRST_CONTACT_CONFIRMED",tactile)

    def select(self, nominal, applied, source_step, time_s, tactile):
        """Choose an eligible reference, leaving actual write to the worker."""
        n,t=self._local(source_step,time_s)
        self.observe(source_step,time_s,tactile)
        need(not self.done,"CONTACT_COOBS_STOP_ALREADY_TERMINAL:"+str(self.termination_reason))
        applied=vector(applied)
        if self.latched:
            # Do not evaluate or pass the old curve once hold owns reference.
            return self.stop.command(None,applied,HOLD_PHASE,n,t)
        phase="close_support_preparation" if n==0 else "finger_closing"
        if n==0 or self.first_unilateral_packet is not None:
            desired=applied
        else:
            desired=vector(nominal() if callable(nominal) else nominal)
        need(max(abs(desired[i]-applied[i]) for i in (-2,-1))<=self.rate_per_side_m_s*DT+1e-12,
             "CONTACT_COOBS_CLOSURE_RATE_BOUND")
        return self.stop.command(desired,applied,phase,n,t)

    def written(self, actual, source_step, time_s):
        n,t=self._local(source_step,time_s)
        self.stop.written(vector(actual),n,t)

    def feedback(self, qpos, qvel, aperture_m, source_step, time_s):
        n,t=self._local(source_step,time_s)
        velocities=vector(qvel)
        positions=vector(qpos)
        self.stop.feedback(positions,velocities,float(aperture_m),n,t)
        self.last_feedback=source_step
        self.last_feedback_qpos=positions
        if not self.latched:
            return
        if self.min_after_request_opening_m is not None:
            self.min_after_request_opening_m=min(self.min_after_request_opening_m,
                                                 positions[-1]-positions[-2])
        left,right=velocities[-2:]
        low=max(abs(left),abs(right),abs(right-left))<=0.0001
        if self.stop_confirm_source_step is None:
            self.low_speed_start_step=(self.low_speed_start_step if self.low_speed_start_step is not None
                                       else source_step) if low else None
            if self.low_speed_start_step is not None and source_step-self.low_speed_start_step>=25:
                self.stop_confirm_source_step=source_step
                self._event("physical_stop_confirmed",source_step,time_s,
                            qualifying_start_source_step=self.low_speed_start_step,
                            left_joint_speed_m_s=left,right_joint_speed_m_s=right,
                            coordinate_opening_speed_m_s=right-left,dwell_s=0.050)
        cap=source_step-self.request_source_step>=500
        desired=(self.stop_confirm_source_step is not None and source_step-self.stop_confirm_source_step>=250)
        if cap or desired:
            self.termination_reason=("POST_STOP_OBSERVATION_TARGET_REACHED" if desired else
                                     "POST_STOP_OBSERVATION_LIMIT_REACHED" if self.stop_confirm_source_step is not None
                                     else "PHYSICAL_STOP_UNCONFIRMED_WITHIN_LIMIT")
            self._event("stopped_observation_terminal",source_step,time_s,reason=self.termination_reason)

    def close(self):
        if self.closed:
            return
        self.closed=True
        self.log.close()
        save(self.out/"stop_summary.json", dict(scope=PROTOCOL_ROLE,run_id=self.run_id,trial_id=self.trial_id,
             request_source_step=self.request_source_step,
             takeover_source_step=self.takeover_source_step,
             confirmed_stop_source_step=self.stop_confirm_source_step,
             first_confirmed_packet_id=self.first_confirmed_packet,
             last_feedback_source_step=self.last_feedback,stop_cause=self.reason,
             termination_reason=self.termination_reason,
             ready_fault_before_active_curve=self.prestart_locked,
             executed_original_close_resumed_count=0,exact_grip_stop_readback=self.stop.summary(),
             request_measured_joint_coordinate_opening_m=(self.request_qpos[-1]-self.request_qpos[-2]
                                                           if self.request_qpos is not None else None),
             minimum_post_request_joint_coordinate_opening_m=self.min_after_request_opening_m,
             maximum_post_request_measured_closing_m=(
                 self.request_qpos[-1]-self.request_qpos[-2]-self.min_after_request_opening_m
                 if self.request_qpos is not None and self.min_after_request_opening_m is not None else None),
             commanded_additional_closing_after_committed_takeover_m=0.0 if self.takeover_source_step is not None else None,
             source_step_origin=self.start_step,source_time_origin_s=self.start_time_s,
             further_close_after_latch_reference_allowed=False,
             closure_rate_m_s_per_side=self.rate_per_side_m_s,stop_speed_bound_m_s=0.0001,
             stop_dwell_s=0.050,post_confirm_observation_target_s=0.50,request_to_end_limit_s=1.0,
             events_sha256=sha(self.out/"stop_receipts.jsonl")))
