"""Zero-integrator software tests. Run from an unsealed output copy, with -B."""
import argparse
import csv
from dataclasses import asdict
from pathlib import Path
import hashlib
import json
import math
import xml.etree.ElementTree as ET
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"source"))
from stop_owner import AXES, Clock, EightAxisOwner, Policy
from stop_owner_adapter import CTRL_RANGE, ReferenceSchedule

PERIOD = 2000000
POLICY = Policy(.01,.0001,.0002,6000000,3000000,25000000,.0005,.00002,
                "synthetic software fixture, not a motion or hardware tolerance")
ZERO = (0.,)*8
MOVING_ARM = (.03,)*6+(0.,0.)
MOVING_HAND = (0.,)*6+(.001,-.001)
CASES = [
 ("normal_stop","正常STOP与持续保持"),("stop_arm","六轴请求触发八路冻结"),
 ("stop_fingers","双指请求触发八路冻结"),("stop_simultaneous","六轴双指同时请求"),
 ("persistent_latch","锁存与重复停止"),("stale_arm","旧六轴轨迹推进"),
 ("stale_fingers","旧双指闭合曲线推进"),("lost_feedback","缺失反馈"),
 ("broken_clock","时间戳不连续"),("path_changed","路径哈希变化"),
 ("model_changed","模型哈希变化"),("scene_changed","场景哈希变化"),
 ("finger_mismatch","双指通道次序不符"),("still_moving","参考冻结后八轴仍运动"),
 ("fingers_closing","六轴静止但夹指继续闭合"),("arm_moving","双指静止但六轴继续运动"),
 ("ack_timeout","STOP确认超时"),("hold_overwrite","HOLD参考读回异常"),
 ("replay_feedback","重复反馈"),("missed_feedback","反馈跳步"),
 ("feedback_watchdog","反馈静默超时"),("source_changed","源状态哈希变化"),
 ("forked_token","未经授权的写入者"),("multiwriter","STOP与旧更新竞争"),
 ("scope_unknown","未知请求"),("nan_feedback","非有限反馈"),
 ("drift","保持后静止判据失效"),("reevaluate","部分停稳后再次运动"),
 ("no_thresholds","尚未绑定物理停稳判据"),("unauthorized_rearm","重复试次与无授权接管"),
 ("left_right_swap","有符号双指位置串道"),("false_zero_velocity","速度归零但实际位置仍变化"),
 ("missed_initial_feedback","停止至首次反馈缺样"),("late_ack_without_poll","迟到确认不能覆盖超时"),
 ("missing_identity","缺失输入身份"),("concurrent_feedback_stop","并发八路反馈与停止请求")
]


def digest(label):
    return hashlib.sha256(label.encode()).hexdigest()


def clock(n,w=0):
    return Clock(n,n*PERIOD,10**9+n*PERIOD+w)


def evidence_file(name):
    return hashlib.sha256((ROOT/name).read_bytes()).hexdigest()


def identity(name, schedule):
    return dict(model_hash=evidence_file("models/stop_bench/model.xml"),
                scene_hash=evidence_file("models/stop_bench/scene_contract.json"),
                path_hash=schedule.path_hash, source_state_hash=digest("synthetic fixture initial values: "+str(schedule.at(0))),
                trial_id="sw-unit-"+name)


def sample_clock(stamp):
    # Distinct injected receiver and completed-freeze times within the same physics step.
    return iter((stamp.wall_ns+1,stamp.wall_ns+2)).__next__


def auth(ids):
    return {"scope":"software_dry_run","trial_id":ids["trial_id"],"path_hash":ids["path_hash"]}


def schedule_for_tests():
    return ReferenceSchedule([(i*.001,-.02+i*.0001,.03-i*.0001,.002*i,-.0001*i,.0001*i,
                               -.02+i*.00001,.02-i*.00001) for i in range(16)])


class Case:
    def __init__(self,name):
        self.name=name
        self.sched=schedule_for_tests()
        self.ids=identity(name,self.sched)
        self.owner=EightAxisOwner(self.ids,self.sched,clock(0),policy=None if name=="no_thresholds" else POLICY,
                                  authorization=auth(self.ids))
        self.lease=self.owner.lease()
        self.ref=self.sched.at(0)
        self.q=self.ref
        self.input=[]
        self.fb(0)
        self.advance(1)
        self.fb(1)
        self.advance(2)
        self.fb(2)

    def advance(self,n):
        row=self.owner.advance(self.lease,clock(n),self.ids)
        self.ref=row["q_reference8"]
        self.q=self.ref
        return row

    def fb(self,n,velocity=ZERO,**kw):
        self.q=kw.pop("q",tuple(p+v*.002 for p,v in zip(self.q,velocity)))
        def safe(values):
            return [float(x) if math.isfinite(x) else str(x) for x in values]
        self.input.append(dict(kind="feedback_input",step=n,q8=safe(self.q),dq8=safe(velocity),
                               echo8=safe(kw.get("echo",self.ref)),axis_order=kw.get("axes",AXES),
                               valid=kw.get("valid",True)))
        return self.owner.observe(clock(n),self.ids,q=self.q,dq=velocity,reference_echo=kw.pop("echo",self.ref),**kw)

    def request(self,scope="all"):
        return self.owner.request_stop("s1",scope,clock(2,10),self.ids)

    def accept(self):
        return self.owner.accept_stop("s1",clock(2,20),self.ids,wall_reader=sample_clock(clock(2,20)))

    def settle(self):
        for n,dq in [(3,MOVING_ARM[:6]+MOVING_HAND[6:]),(4,MOVING_HAND)]+[(i,ZERO) for i in range(5,12)]:
            self.fb(n,dq)
        return self.owner.end_hold(clock(11,10),self.ids)

    def faultcheck(self,result,reason):
        assert result["state"]=="FAULT" and result["reason"]==reason and result["action"]=="BLOCKED",result


def run_case(c):
    name=c.name; o=c.owner; ids=c.ids
    if name=="forked_token":
        row=o.advance(object(),clock(2),ids)
        c.faultcheck(row,"unauthorized_reference_writer")
        assert row["reference_index"]==2
        return
    if name=="multiwriter":
        barrier=threading.Barrier(2);out=[]
        def advance():
            barrier.wait(); out.append(o.advance(c.lease,clock(3),ids))
        thread=threading.Thread(target=advance);thread.start();barrier.wait()
        req=o.request_stop("s1","all",clock(3),ids);thread.join()
        counter=req["reference_index"]
        ack=o.accept_stop("s1",clock(3,1),ids,wall_reader=sample_clock(clock(3,1)))
        assert 2<=counter<=3 and counter==ack["reference_index"]
        assert out[0]["event"] in {"advance","stale_reference"}
        assert not any(e["event"]=="advance" for e in o.events if e["event_index"]>req["event_index"])
        return
    if name=="concurrent_feedback_stop":
        barrier=threading.Barrier(2)
        def feedback():
            barrier.wait();c.fb(3)
        thread=threading.Thread(target=feedback);thread.start();barrier.wait()
        o.request_stop("s1","arm",clock(3),ids);thread.join()
        assert o.accept_stop("s1",clock(3,1),ids,wall_reader=sample_clock(clock(3,1)))["state"]=="REFERENCE_FROZEN"
        assert sum(e["event"]=="feedback" and e["source_step"]==3 for e in o.events)==1
        return
    if name=="stop_simultaneous":
        barrier=threading.Barrier(2)
        events=[]
        def stop(scope):
            barrier.wait();events.append(o.request_stop("s1",scope,clock(2,10),ids))
        thread=threading.Thread(target=stop,args=("arm",));thread.start()
        stop("fingers");thread.join()
        assert sorted(e["event"] for e in events)==["duplicate_stop","stop_request"]
        assert {e["requested_scope"] for e in events}=={"arm","fingers"}
    else:
        c.request({"stop_arm":"arm","stop_fingers":"fingers"}.get(name,"all"))
    if name in ("ack_timeout","late_ack_without_poll"):
        if name=="ack_timeout": row=o.poll(clock(2,3000020),ids)
        else: row=o.accept_stop("s1",clock(2,3000020),ids)
        c.faultcheck(row,"stop_ack_timeout");return
    c.accept()
    if name in ("normal_stop","stop_arm","stop_fingers","stop_simultaneous"):
        row=c.settle()
        assert row["event"]=="hold_end" and row["stop_latched"] and row["reference_index"]==2
        assert all(e["q_reference8"]==c.ref for e in o.events if e["stop_latched"])
    elif name=="persistent_latch":
        c.settle()
        assert o.lease() is None and o.request_stop("x","arm",clock(11,20),ids)["stop_latched"]
    elif name in ("stale_arm","stale_fingers"):
        row=o.advance(c.lease,clock(3),ids,producer="arm" if name=="stale_arm" else "finger_curve")
        assert row["event"]=="stale_reference" and row["arm_index"]==row["finger_index"]==2
    elif name=="lost_feedback":
        c.faultcheck(c.fb(3,valid=False),"feedback_invalid_or_axis_mismatch")
    elif name=="broken_clock":
        c.faultcheck(o.poll(Clock(3,5000000,1010000000),ids),"clock_discontinuity")
    elif name in ("model_changed","scene_changed","path_changed","source_changed","missing_identity"):
        key={"model_changed":"model_hash","scene_changed":"scene_hash","path_changed":"path_hash",
             "source_changed":"source_state_hash","missing_identity":"trial_id"}[name]
        altered=dict(ids)
        if name=="missing_identity":del altered[key]
        else:altered[key]=digest("altered")
        c.faultcheck(o.poll(clock(3),altered),"identity_changed")
    elif name=="finger_mismatch":
        c.faultcheck(c.fb(3,axes=AXES[:6]+tuple(reversed(AXES[6:]))),"feedback_invalid_or_axis_mismatch")
    elif name=="left_right_swap":
        c.faultcheck(c.fb(3,q=c.q[:6]+(c.q[7],c.q[6])),"actual_finger_coordinate_out_of_range")
    elif name in ("still_moving","fingers_closing","arm_moving","false_zero_velocity"):
        for n in range(3,10):
            if name=="false_zero_velocity":
                row=c.fb(n,q=tuple(v+(.0002 if i==0 else 0) for i,v in enumerate(c.q)))
            else:
                velocity= {"still_moving":MOVING_ARM[:6]+MOVING_HAND[6:],
                           "arm_moving":MOVING_ARM,"fingers_closing":MOVING_HAND}[name]
                row=c.fb(n,velocity)
        assert row["state"]=={"still_moving":"DECELERATING","fingers_closing":"ARM_SETTLED",
                              "arm_moving":"FINGER_SETTLED","false_zero_velocity":"FINGER_SETTLED"}[name]
        assert all(e["event"]!="all_settled" for e in o.events)
    elif name=="hold_overwrite":
        c.settle()
        c.faultcheck(c.fb(12,echo=c.ref[:7]+(c.ref[7]+.00001,)),"reference_echo_changed")
    elif name in ("replay_feedback","missed_feedback","missed_initial_feedback"):
        if name!="missed_initial_feedback":c.fb(3)
        c.faultcheck(c.fb(3 if name=="replay_feedback" else 5),"missing_or_replayed_feedback")
    elif name=="feedback_watchdog":
        c.faultcheck(o.poll(clock(2,25000001),ids),"feedback_watchdog")
    elif name=="scope_unknown":
        c.faultcheck(o.request_stop("other","unknown",clock(3),ids),"unknown_stop_request")
    elif name=="nan_feedback":
        c.faultcheck(c.fb(3,q=(float("nan"),)+c.q[1:]),"invalid_feedback_vector")
    elif name=="drift":
        c.settle();c.faultcheck(c.fb(12,MOVING_ARM),"post_settle_motion_or_drift")
    elif name=="reevaluate":
        for n in range(3,8):c.fb(n,MOVING_HAND)
        c.fb(8,MOVING_ARM)
        assert any(e["event"]=="settlement_revoked" and e["group"]=="arm" for e in o.events)
        assert not any(e["event"]=="all_settled" for e in o.events)
    elif name=="no_thresholds":
        c.faultcheck(c.fb(3),"physical_settling_criteria_unbound")
    elif name=="unauthorized_rearm":
        for grant in (auth(ids),{}):
            try:EightAxisOwner(ids,c.sched,clock(2),policy=POLICY,authorization=grant)
            except ValueError:continue
            raise AssertionError("duplicate owner accepted")
        assert o.lease() is None
    else:raise AssertionError(name)


def main():
    parser=argparse.ArgumentParser();parser.add_argument("--output",type=Path,required=True)
    out=parser.parse_args().output
    (out/"owner_audit").mkdir(parents=True,exist_ok=True)
    (out/"tests").mkdir(parents=True,exist_ok=True)
    model=ET.parse(ROOT/"models/stop_bench/model.xml")
    actuators=model.findall("./actuator/position")
    assert tuple(node.get("joint") for node in actuators)==AXES
    assert tuple(tuple(map(float,node.get("ctrlrange").split())) for node in actuators)==CTRL_RANGE
    sliders=model.findall(".//joint[@type='slide']")
    assert [(x.get("name"),x.get("range")) for x in sliders]==[("left_finger","-0.05 0"),("right_finger","0 0.05")]
    cases=[];start=time.perf_counter()
    with (out/"owner_audit/events.jsonl").open("w") as stream, (out/"owner_audit/feedback_injections.jsonl").open("w") as inputs:
        for name,title in CASES:
            c=Case(name);result="PASS";reason=""
            try:run_case(c)
            except Exception as exc:
                result="FAIL";reason=repr(exc)
            events=c.owner.events
            for row in events:
                stream.write(json.dumps(dict(case_id=name,source_kind="synthetic_software_feedback",**row),
                                        allow_nan=False)+"\n")
            for item in c.input:
                inputs.write(json.dumps(dict(case_id=name,**item),allow_nan=False)+"\n")
            tail=events[-1]
            cases.append(dict(case_id=name,scenario=title,result=result,final_state=tail["state"],
                              final_action=tail["action"],last_event=tail["event"],
                              last_reason=tail.get("reason",""),events=len(events),test_error=reason))
    with (out/"tests/owner_cases.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(cases[0]));writer.writeheader();writer.writerows(cases)
    summary=dict(scenarios=len(cases),passed=sum(c["result"]=="PASS" for c in cases),
                 source_kind="synthetic_software_feedback",physical_samples=0,
                 physical_stop_distance=None,all_software_thresholds=asdict(POLICY),
                 elapsed_wall_s=time.perf_counter()-start)
    (out/"owner_audit/test_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary));print([c for c in cases if c["result"]!="PASS"])
    return int(summary["passed"]!=len(cases))

if __name__=="__main__":
    sys.exit(main())
