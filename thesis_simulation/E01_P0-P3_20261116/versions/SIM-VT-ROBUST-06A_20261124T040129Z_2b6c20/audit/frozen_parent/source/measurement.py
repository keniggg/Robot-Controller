"""Lossless researcher-side stop instrumentation. No dispatch, physics, or middleware."""
import copy
import json
import math
import re
from pathlib import Path

import numpy as np

from measurement_geometry import validate_geometry


EVENT = {"STOP_REQUESTED":"stop_request", "STOP_LATCHED":"stop_accept", "REFERENCE_FROZEN":"reference_freeze",
         "ARM_SETTLED":"arm_settled", "FINGER_SETTLED":"finger_settled", "ALL_SETTLED":"all_settled",
         "HOLDING":"hold_start", "HOLD_END":"hold_end", "FAULT":"fault"}
HASH = re.compile(r"^[0-9a-f]{64}$")


def vector(v, n=8):
    if v is None:
        return None
    values = [float(x) for x in v]
    if len(values) != n or not all(math.isfinite(x) for x in values):
        raise ValueError("invalid numeric vector")
    return values


class Recorder:
    def __init__(self, identities, sim_clock_id, wall_clock_id, step_period_ns=2000000,
                 surface=None, evidence_kind="software_fixture", clearance_set_hash=None):
        for key in ("model_hash","scene_hash","path_hash","source_state_hash"):
            if not HASH.fullmatch(identities.get(key,"")):
                raise ValueError("unbound "+key)
        if not identities.get("trial_id") or not sim_clock_id or not wall_clock_id or sim_clock_id==wall_clock_id:
            raise ValueError("missing or mixed clock and trial identity")
        if type(step_period_ns) is not int or step_period_ns<=0:
            raise ValueError("invalid period")
        self.ids={k:identities[k] for k in ("model_hash","scene_hash","path_hash","source_state_hash","trial_id")}
        self.common = {**self.ids,"sim_clock_id":sim_clock_id,"wall_clock_id":wall_clock_id,
                       "evidence_kind":evidence_kind}
        self.period=step_period_ns
        self.surface=surface
        self.clearance_set_hash=clearance_set_hash
        self.events=[]
        self.samples=[]
        self.origin=None
        self.last_owner_wall=None

    def _stamp(self, step, sim, wall):
        if any(type(v) is not int or v<0 for v in (step,sim,wall)):
            raise ValueError("invalid clock")
        offset=sim-step*self.period
        if self.origin is not None and offset!=self.origin:
            raise ValueError("discontinuous simulation clock")
        self.origin=offset
        return dict(**self.common,source_step=step,sim_ns=sim,wall_ns=wall)

    def write_event(self,name,source_step,sim_ns,wall_ns,stop_id,*,owner_details=None):
        name=EVENT.get(name,name)
        if name not in set(EVENT.values())|{"settlement_revoked"} or (not stop_id and name!="fault"):
            raise ValueError("unknown or unbound stop event")
        stamp=self._stamp(source_step,sim_ns,wall_ns)
        if self.events and (wall_ns<self.events[-1]["wall_ns"] or source_step<self.events[-1]["source_step"]):
            raise ValueError("event clock regression")
        self.events.append(dict(**stamp,event=name,stop_id=stop_id,owner_details=copy.deepcopy(owner_details)))

    def append(self,source_step,sim_ns,wall_ns,reference_index,qref,qactual,dqref,dqactual,
               reference_owner,stop_latched,*,stop_id=None,geometry=None,feedback_valid=True,
               arm_index=None,finger_index=None):
        stamp=self._stamp(source_step,sim_ns,wall_ns)
        archived_latch_unknown = self.common["evidence_kind"]=="archived_carton_closure_fk" and stop_latched is None
        if not reference_owner or (type(stop_latched) is not bool and not archived_latch_unknown) or type(feedback_valid) is not bool:
            raise ValueError("missing owner, latch or feedback quality")
        if self.samples and (source_step<=self.samples[-1]["source_step"] or wall_ns<self.samples[-1]["wall_ns"]):
            raise ValueError("duplicate, unordered or non-monotonic sample")
        qr,qa,vr,va=map(vector,(qref,qactual,dqref,dqactual))
        if feedback_valid and (qa is None or va is None):
            raise ValueError("incomplete feedback declared valid")
        if geometry is not None:
            if not feedback_valid:
                raise ValueError("geometry without qualified same-step feedback")
            validate_geometry(geometry,source_step,self.ids,qa,self.surface,self.clearance_set_hash)
        def arm(v): return v[:6] if v is not None else None
        def tail(v,i): return v[i] if v is not None else None
        g=copy.deepcopy(geometry)
        c=(g or {}).get("clearance")
        self.samples.append(dict(**stamp,stop_id=stop_id,reference_index=reference_index,
            arm_index=arm_index,finger_index=finger_index,reference_owner=reference_owner,
            stop_latched=stop_latched,feedback_valid=feedback_valid,
            q_reference8=qr,q_actual8=qa,dq_reference8=vr,dq_actual8=va,
            q_error8=([a-r for a,r in zip(qa,qr)] if qr is not None and feedback_valid else None),
            q_reference=arm(qr),q_actual=arm(qa),dq_reference=arm(vr),dq_actual=arm(va),
            q_error=([a-r for a,r in zip(qa[:6],qr[:6])] if qr is not None and feedback_valid else None),
            left_finger_reference=tail(qr,6),right_finger_reference=tail(qr,7),
            left_finger_actual=tail(qa,6),right_finger_actual=tail(qa,7),
            finger_velocity=(va[6:] if va is not None else None),geometry=g,
            minimum_clearance=c["minimum_m"] if c and c["full_coverage"] else None,
            closest_collision_pair=c["pair"] if c and c["full_coverage"] else None))

    def ingest_owner(self,event,reference_velocity=None,geometry=None):
        """Bridge exact owner journal. One actual feedback event creates one telemetry row."""
        if any(event.get(k)!=v for k,v in self.ids.items()):
            raise ValueError("foreign owner session")
        name=event.get("kind",event.get("event"))
        step,sim,wall=(event[k] for k in ("source_step","sim_time_ns","wall_time_ns"))
        if self.last_owner_wall is not None and wall<self.last_owner_wall:
            raise ValueError("owner wall-clock regression")
        self.last_owner_wall=wall
        if name=="feedback":
            self.append(step,sim,wall,event.get("reference_index"),event["q_reference8"],
                event.get("q_actual8"),event.get("dq_reference8",reference_velocity),event.get("dq_actual8"),
                event["reference_owner"],event["stop_latched"],stop_id=event.get("stop_id"),
                geometry=geometry,feedback_valid=event.get("feedback_valid",True),
                arm_index=event.get("arm_index"),finger_index=event.get("finger_index"))
        elif name in set(EVENT.values())|{"settlement_revoked"}:
            self.write_event(name,step,sim,wall,event.get("stop_id"),
                             owner_details={k:event.get(k) for k in ("reference_owner","reference_index","stop_latched","state","reason","group","wall_provenance","event_index")})
        elif name is None:
            raise ValueError("missing event name")

    def _interval(self,a,b):
        if not a or not b:
            return {"status":"UNKNOWN","reason":"missing_event","wall_ns":None,"sim_ns":None}
        if a["wall_ns"]>b["wall_ns"] or a["sim_ns"]>b["sim_ns"]:
            return {"status":"UNKNOWN","reason":"event_order","wall_ns":None,"sim_ns":None}
        return {"status":"OBSERVED","wall_ns":b["wall_ns"]-a["wall_ns"],"sim_ns":b["sim_ns"]-a["sim_ns"]}

    def _travel(self,a,b):
        if self._interval(a,b)["status"]!="OBSERVED":
            return {"status":"UNKNOWN","reason":"missing_or_unordered_event"}
        lo,hi=a["source_step"],b["source_step"]
        rows=[r for r in self.samples if lo<=r["source_step"]<=hi]
        if len(rows)!=hi-lo+1 or any(not r["feedback_valid"] for r in rows):
            return {"status":"UNKNOWN","reason":"incomplete_feedback_interval","required_steps":hi-lo+1,"rows":len(rows)}
        base=np.array(rows[0]["q_actual8"])
        delta=np.asarray([r["q_actual8"] for r in rows])-base
        geom=[r["geometry"] for r in rows]
        out=dict(status="OBSERVED_AT_SAMPLES",first_step=lo,last_step=hi,rows=len(rows),
                 arm_max_abs_rad=np.max(np.abs(delta[:,:6]),axis=0).tolist(),
                 max_extra_left_closure_m=max(0.,float(delta[:,6].max())),
                 max_extra_right_closure_m=max(0.,float((-delta[:,7]).max())),
                 max_simultaneous_joint_aperture_shrink_m=max(0.,float((delta[:,6]-delta[:,7]).max())),
                 final_joint_aperture_m=float(base[7]+delta[-1,7]-base[6]-delta[-1,6]),
                 pad_net_gap_m=None,pad_reason="unbound_opposed_surfaces_and_cross_section",
                 ee_max_from_start_m=None,link8_surface_max_from_start_m=None,minimum_clearance_m=None)
        if all(geom):
            ee=np.asarray([g["ee_world_m"] for g in geom])
            out["ee_max_from_start_m"]=float(np.linalg.norm(ee-ee[0],axis=1).max())
            dist=[self.surface.displacement(geom[0],g) for g in geom]
            i=max(range(len(dist)),key=lambda j:dist[j][0])
            out.update(link8_surface_max_from_start_m=dist[i][0],
                       surface_vertex_index=dist[i][1],surface_peak_step=rows[i]["source_step"],
                       mesh_vertices_sha256=self.surface.hash,ee_point="Link6 body origin")
            cs=[g.get("clearance") for g in geom]
            if all(c and c["full_coverage"] for c in cs) and len({c["required_set_sha256"] for c in cs})==1:
                i=min(range(len(cs)),key=lambda j:cs[j]["minimum_m"])
                out.update(minimum_clearance_m=cs[i]["minimum_m"],closest_collision_pair=cs[i]["pair"],
                           clearance_step=rows[i]["source_step"],required_set_sha256=cs[i]["required_set_sha256"])
        return out

    def measure_feedback_window(self,first_step,last_step):
        """Explicit archived evaluation bounds. Never asserts a stop or a settled group."""
        endpoints={r["source_step"]:r for r in self.samples if r["source_step"] in (first_step,last_step)}
        return self._travel(endpoints.get(first_step),endpoints.get(last_step))

    def summarize(self):
        result=dict(**self.common,period_ns=self.period,sample_count=len(self.samples),event_count=len(self.events),stops=[])
        for sid in dict.fromkeys(e["stop_id"] for e in self.events if e["stop_id"]):
            events=[e for e in self.events if e["stop_id"]==sid]
            first={}
            for e in events:
                if e["event"]=="settlement_revoked":
                    group=(e.get("owner_details") or {}).get("group")
                    if group not in ("arm","finger"): raise ValueError("unbound settlement revocation")
                    first.pop(group+"_settled",None)
                else:
                    first.setdefault(e["event"],e)
            ev=first.get
            intervals={k:self._interval(ev(a),ev(b)) for k,a,b in (
                ("request_to_accept","stop_request","stop_accept"),("accept_to_freeze","stop_accept","reference_freeze"),
                ("freeze_to_arm_settled","reference_freeze","arm_settled"),
                ("freeze_to_finger_settled","reference_freeze","finger_settled"),
                ("freeze_to_all_settled","reference_freeze","all_settled"),("hold_duration","hold_start","hold_end"))}
            result["stops"].append(dict(stop_id=sid,event_stamps={k:{x:v[x] for x in ("source_step","sim_ns","wall_ns")} for k,v in first.items()},
                fault_observed=("fault" in first),intervals=intervals,
                request_to_settled_travel=self._travel(ev("stop_request"),ev("all_settled")),
                freeze_to_settled_travel=self._travel(ev("reference_freeze"),ev("all_settled")),
                hold_drift=self._travel(ev("hold_start"),ev("hold_end"))))
        return result

    def write(self,directory):
        # Exclusive ownership; never merge with, or replace, an earlier journal.
        p=Path(directory)
        p.mkdir(parents=True,exist_ok=False)
        for f,rows in (("feedback.jsonl",self.samples),("events.jsonl",self.events)):
            with (p/f).open("x",encoding="utf-8") as out:
                for row in rows: out.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+"\n")
        (p/"metrics.json").write_text(json.dumps(self.summarize(),ensure_ascii=False,indent=2,allow_nan=False)+"\n")
