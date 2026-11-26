"""Independently exercise the shadow bridge with software-only fixtures."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys

from replay_iface import APP, E04, SRC_MANIFEST, canonical_line, read_json, rows


def check(ok,msg):
    if not ok:
        raise AssertionError(msg)


def make_row(template,time,action,state="no_contact",source=None,valid=True,
             tick=.002,robot_time=None,invalid_reason="tactile_missing"):
    """Drive the existing causal envelope without turning fixtures into observations."""
    d=deepcopy(template)
    d.update(timestamp_sim=time, decision_step=round(time/tick), trial_id="software_fixture_trial",
             condition="software_fixture",source_group_id="software_fixture_group")
    robot_time=time if robot_time is None else robot_time
    d["robot_observation"].update(valid=True, joint_limits_ok=True, opening_m=.02, commanded_gap_m=.02,
                                  source_time_s=robot_time,delivery_time_s=robot_time)
    src=(time if source is None else source) if valid else None
    delivery=time if valid else None
    age=(time-src) if valid else None
    d["contact_clock"].update(source_time_s=src,delivery_time_s=delivery,source_step=None if src is None else round(src/tick),
                              delivery_step=None if delivery is None else round(delivery/tick),
                              source_tick=None if src is None else round(src/.01))
    for name, p in d["methods"].items():
        st=state if valid else None
        index=("no_contact","left_only_contact","right_only_contact","bilateral_contact").index(st) if st is not None else None
        p["estimate"].update(
            decision_time_s=time, decision_valid=valid, reject_reason=None if valid else invalid_reason,
            input_age_s=age, left_input_valid=valid,right_input_valid=valid,contact_state=st,contact_state_id=index,
            raw_state=index, score_calibrated=False)
        p["advisory"].update(
            timestamp_sim=time, controller_mode="SHADOW_EVALUATE",source_group_id=d["source_group_id"],
            proposed_action=action,requested_action=action,contact_state=st,contact_state_valid=valid,
            tactile_observation_valid=valid, tactile_source_time_s=src,tactile_delivery_time_s=delivery,
            observation_age_ms=None if age is None else age*1000,
            robot_source_time_s=robot_time,robot_delivery_time_s=robot_time,robot_age_ms=(time-robot_time)*1000,
            visual_age_ms=None,visual_observation_valid=False,target_localization_valid=False,
            action_permitted=action in ("STOP_CLOSING","HOLD_POSITION"),motion_permitted=False,
            reject_reason=None if valid else invalid_reason,
            controller_state=("CONTACT_LOSS_STOP" if action=="STOP_CLOSING" and st=="no_contact"
                              else "BILATERAL_STOP" if action=="STOP_CLOSING"
                              else "BILATERAL_HOLD" if action=="HOLD_POSITION" else "TACTILE_UNAVAILABLE"))
    return d


def exercise(root,out,audit_path):
    check(root.name.startswith("SIM-E04-B-IFACE_") and root.parent==APP and root in out.parents,
          "Tests must write in the isolated SSD version")
    sys.path.insert(0,str(root))
    from bridge import BridgeSupervisor, make_fixture_certificate, make_fixture_state, MockBackend
    from bridge.certificate import verify_motion_certificate
    from bridge.contracts import model_contract, check_state, ContractError

    audit=read_json(audit_path)
    model=model_contract(audit)
    manifest=read_json(E04/SRC_MANIFEST)
    template=next(rows(E04/manifest["outputs"][0]["path"]))
    framework=[]
    t=.1

    def new_supervisor():
        bridge=BridgeSupervisor(audit)
        bridge.reset("software_fixture_trial","software_fixture","R0_quality")
        return bridge

    def frame(time=t, **fields):
        return make_fixture_state(audit,time,**fields)

    def evaluate(action,state="no_contact",time=t,supervisor=None,public=None,certificate=None,
                 scope=None, valid=True,received_at=None, robot_time=None):
        b=new_supervisor() if supervisor is None else supervisor
        r=make_row(template,time,action,state,valid=valid,robot_time=robot_time,tick=model["simulation_dt_s"])
        s=frame(time) if public is None else public
        result=b.process(r,s,certificate=certificate,target_scope=scope,
                         received_at=(time if received_at is None else received_at))
        check(result["motion_permitted"] is False,"Software fixtures must never grant physical motion")
        check(all(result["receipt"][key] is None for key in
                  ("command_accepted_time","command_executed_time","execution_feedback_time")),
              "Shadow receipt incorrectly populated physical phases")
        return result

    def success(command, action, **fields):
        result=evaluate(action,**fields)
        check(result["command"]["command_type"] == command, "Wrong action mapping")
        return result

    def state_joint():
        s=frame(velocities={name:.04 for name in model["joint_limits"] if name not in ("left_finger","right_finger")})
        v=check_state(s,model)
        check(v["joint_position"]==s["joint_position"] and v["joint_velocity"]==s["joint_velocity"] and
              len(v["joint_position"])==8,"Joint readback failed")
        return {"source":"software_fixture","state":v}

    def state_opening():
        s=frame(positions={"left_finger":-.013,"right_finger":.011},
                velocities={"left_finger":.002,"right_finger":-.003})
        v=check_state(s,model)
        check(abs(v["gripper_opening_feedback"]-.024)<1e-12 and
              abs(v["gripper_velocity_feedback"]-(-.005))<1e-12,
              "Driver mixed command/opening/rate values")
        return {"source":"software_fixture","state":v}

    def reject_state(field,reason):
        s=frame()
        field(s)
        try:
            check_state(s,model)
        except ContractError as exc:
            check(str(exc)==reason,"Unexpected strict input failure "+str(exc))
        else:
            raise AssertionError("Malformed robot feedback accepted")
        out=evaluate("HOLD_POSITION","bilateral_contact",public=s)
        check(out["command"]["command_type"] in {"REJECT","FAULT_LATCH"},
              "Malformed feedback incorrectly accepted HOLD")
        return {"source":"software_fixture","rejected_contract":reason,"bridge":out}

    def joint_violation(s):
        joint=next(k for k in model["joint_limits"] if k not in ("left_finger","right_finger"))
        s["joint_position"][joint]=model["joint_limits"][joint][1]+.1

    def opening_violation(s):
        s["gripper_opening_feedback"]=model["gripper_limits_m"][1]+.01

    def valid_certificate(s=None, **kw):
        return make_fixture_certificate(frame() if s is None else s,audit,**kw)

    def cert_check(certificate,reason,state=None,scope="fixture_target",now=t, match=False):
        result=verify_motion_certificate(certificate,model,frame() if state is None else state,
                                         "CLOSE_SLOW_ALLOWED",scope,now)
        check(result["reason"]==reason and result["motion_permitted"] is False
              and result["motion_certificate_generation"]=="unavailable" and
              result["verified_for_software_fixture"] is match,
              "Certificate was not independently fail-closed")
        return {"source":"software_fixture","certificate_result":result}

    def certificate_replay_nonfixture():
        s=frame()
        s["source"]="mj_forward_static_restoration"
        return cert_check(valid_certificate(s),"trusted_certificate_issuer_unavailable",state=s)

    def backwards_feedback():
        b=new_supervisor()
        first=evaluate("STOP_CLOSING","bilateral_contact",time=.10,supervisor=b)
        later=evaluate("HOLD_POSITION","bilateral_contact",time=.11,supervisor=b, public=frame(.09),robot_time=.09)
        check(later["command"]["command_type"]=="FAULT_LATCH"
              and later["safety_gate"]["reason"]=="feedback_time_reversed"
              and later["feedback_monitor"]["public_state_feedback_time"]==.10,
              "Mapped out-of-order feedback overwrote last valid state")
        return {"source":"software_fixture","before":first,"after":later}

    def duplicate_command():
        b=new_supervisor()
        first=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        duplicate=b.commands.submit(first["command"],.11)
        check(duplicate["command_id"]==first["command"]["command_id"]
              and duplicate["rejection_reason"]=="duplicate_command_id"
              and duplicate["command_rejected_time"]==.11
              and duplicate["shadow_acceptance_time"] is None
              and duplicate["command_executed_time"] is None,
              "Duplicate command was not separately rejected")
        return {"source":"software_fixture","original":first["receipt"],"duplicate":duplicate}

    def watchdog_latch():
        b=new_supervisor()
        first=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        now=.10+b.monitor.timeout_s+.01
        expired=b.poll(now)
        after=evaluate("HOLD_POSITION","bilateral_contact",time=now+.01,supervisor=b)
        check(expired["fault_state"]=="watchdog_feedback_timeout" and expired["watchdog_state"]=="FAULT_LATCHED"
              and after["command"]["command_type"]=="FAULT_LATCH"
              and after["feedback_monitor"]["fault_state"]=="watchdog_feedback_timeout",
              "Fresh feedback prematurely cleared a watchdog latch")
        return {"source":"software_fixture","before":first,"expiry_time":now,"timeout":expired,"after":after}

    def explicit_reset():
        b=new_supervisor()
        first=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        b.poll(t+b.monitor.timeout_s+.01)
        check(b.monitor.status()["fault_state"] is not None,"Pre-reset watchdog not latched")
        b.reset("software_fixture_trial","software_fixture","R0_quality")
        check(b.monitor.status()["watchdog_state"]=="WAITING_FOR_FIRST_FEEDBACK"
              and b.monitor.status()["fault_state"] is None and not b.commands.seen,
              "Explicit trial reset did not clear independent contexts")
        clean=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        check(first==clean,"Identical fresh context was not deterministic after reset")
        return {"source":"software_fixture","before":first,"after_reset":clean}

    def fixture_stages():
        b=new_supervisor()
        shadow=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        simulator=MockBackend()
        mock=simulator.receive(shadow["command"],.11,accepted=True,accepted_at=.12,executed_at=.13,feedback_at=.14)
        check(mock["source"]=="software_fixture" and mock["physical_feedback"] is False
              and [mock[k] for k in ("command_created_time","command_received_time","command_accepted_time",
                                 "command_executed_time","execution_feedback_time")]==[.10,.11,.12,.13,.14]
              and shadow["receipt"]["command_accepted_time"] is None and
              shadow["receipt"]["execution_feedback_time"] is None,
              "Mock lifecycle crossed the archival/public feedback boundary")
        dup=simulator.receive(shadow["command"],.15)
        check(dup["rejection_reason"]=="duplicate_command_id" and dup["command_accepted_time"] is None,
              "Mock duplicate accepted")
        return {"source":"software_fixture","shadow":shadow["receipt"],"mock":mock,"mock_duplicate":dup}

    def contact_loss_latch():
        b=new_supervisor()
        initial=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b,time=.10)
        lost=evaluate("STOP_CLOSING","no_contact",supervisor=b,time=.11)
        recontact=evaluate("HOLD_POSITION","bilateral_contact",supervisor=b,time=.12)
        check(initial["command"]["command_type"]=="STOP" and lost["command"]["command_type"]=="STOP"
              and lost["safety_gate"]["contact_loss_latched"] is True
              and recontact["command"]["command_type"]=="REJECT"
              and recontact["safety_gate"]["reason"]=="explicit_reset_required_after_contact_loss",
              "Contact-loss latch failed to isolate HOLD after recontact")
        return {"source":"software_fixture","observed":initial,"lost":lost,"recontact":recontact}

    def held_source_not_freshest():
        b=new_supervisor()
        first=evaluate("HOLD_POSITION","bilateral_contact",supervisor=b,time=.10)
        second=evaluate("HOLD_POSITION","bilateral_contact",supervisor=b,time=.11,public=frame(.10),robot_time=.10)
        check(first["feedback_monitor"]["public_state_hash"]==second["feedback_monitor"]["public_state_hash"]
              and second["feedback_monitor"]["public_state_feedback_time"]==.10
              and second["feedback_monitor"]["fault_state"] is None,
              "Repeated as-of feedback manufactured new source timing")
        return {"source":"software_fixture","initial":first,"repeated":second}

    def supervisor_certificate_rejection():
        state=frame()
        payload=evaluate("CLOSE_SLOW_ALLOWED","left_only_contact",public=state,
                         certificate=valid_certificate(valid_until=.08),scope="fixture_target")
        check(payload["command"]["command_type"]=="REJECT"
              and payload["safety_gate"]["reason"]=="certificate_expired",
              "CommandAdapter accepted a bridge rejection for expired permission")
        return {"source":"software_fixture","bridge":payload}

    def reject_future_static():
        result=evaluate("HOLD_POSITION","bilateral_contact",public=frame(.11))
        check(result["command"]["command_type"]=="FAULT_LATCH" and
              result["safety_gate"]["reason"]=="future_robot_feedback","Future public feedback accepted")
        return {"source":"software_fixture","bridge":result}

    def shadow_only_runtime():
        b=new_supervisor()
        result=evaluate("STOP_CLOSING","bilateral_contact",supervisor=b)
        command=result["command"]
        check(result["execution_mode"]=="SHADOW_ONLY" and result["actuation_enabled"] is False
              and result["physics_stepping_enabled"] is False and command["actuation_enabled"] is False
              and command["execution_mode"]=="SHADOW_ONLY" and not hasattr(b.commands,"execute")
              and not hasattr(b.commands,"actuator") and "mujoco" not in sys.modules,
              "Software adapter has a physics or actuator sink")
        return {"source":"software_fixture","command":command,"receipt":result["receipt"],
                "mujoco_imported":False,"actuator_sink_available":False}

    def reject_wrong_upstream_mode():
        b=new_supervisor()
        r=make_row(template,t,"HOLD_POSITION","bilateral_contact",tick=model["simulation_dt_s"])
        r["methods"]["R0_quality"]["advisory"]["controller_mode"]="LIVE"
        result=b.process(r,frame(),received_at=t)
        check(result["command"]["command_type"]=="FAULT_LATCH" and
              result["safety_gate"]["reason"]=="invalid_upstream_mode" and
              result["motion_permitted"] is False,"Live mode entered the shadow-only bridge")
        return {"source":"software_fixture","bridge":result}

    def reject_missing_motion_authorization():
        result=evaluate("CLOSE_SLOW_ALLOWED","left_only_contact",scope="fixture_target")
        check(result["command"]["command_type"]=="REJECT" and
              result["safety_gate"]["reason"]=="motion_certificate_missing" and
              result["receipt"]["shadow_acceptance_time"] is None,
              "Uncertified positive command reached the shadow acceptance")
        return {"source":"software_fixture","bridge":result}

    procedures=[
        ("01_joint_read",state_joint),
        ("02_gripper_opening_and_velocity",state_opening),
        ("03_stop_recommendation",lambda:success("STOP","STOP_CLOSING",state="bilateral_contact")),
        ("04_hold_recommendation",lambda:success("HOLD","HOLD_POSITION",state="bilateral_contact")),
        ("05_rejection_recommendation",lambda:success("REJECT","ABSTAIN_UNSAFE",valid=False)),
        ("06_reobservation_recommendation",lambda:success("REQUEST_NEW_OBSERVATION","REQUEST_NEW_OBSERVATION")),
        ("07_expired_motion_certificate",lambda:cert_check(valid_certificate(valid_until=.08),"certificate_expired")),
        ("08_certificate_model_hash_mismatch",lambda:cert_check(valid_certificate(model_hash="f"*64),"certificate_model_hash_mismatch")),
        ("09_certificate_robot_state_hash_mismatch",lambda:cert_check(valid_certificate(robot_state_hash="f"*64),"certificate_robot_state_hash_mismatch")),
        ("10_joint_limit",lambda:reject_state(joint_violation,"joint_limit_exceeded")),
        ("11_gripper_limit",lambda:reject_state(opening_violation,"gripper_limit_exceeded")),
        ("12_continuous_collision_evidence_missing",lambda:cert_check(valid_certificate(continuous_collision_check=False),
                                                                   "collision_check_missing_or_failed")),
        ("13_backwards_feedback",backwards_feedback),
        ("14_duplicate_shadow_command",duplicate_command),
        ("15_watchdog_timeout_and_latch",watchdog_latch),
        ("16_explicit_trial_reset",explicit_reset),
        ("17_certificate_absent",lambda:cert_check(None,"motion_certificate_missing")),
        ("18_certificate_target_scope_mismatch",lambda:cert_check(valid_certificate(),"certificate_target_scope_mismatch",
                                                                  scope="different_fixture_target")),
        ("19_positive_fixture_certificate_no_motion",lambda:cert_check(valid_certificate(),
                                                                   "software_fixture_has_no_motion_authority",match=True)),
        ("20_fixture_certificate_cannot_attach_to_archived_frame",certificate_replay_nonfixture),
        ("21_hidden_truth_schema_injection",lambda:reject_state(lambda s:s.update(object_pose_gt=[0,0,0]),
                                                                 "unexpected_public_state_fields")),
        ("22_software_receipt_phases",fixture_stages),
        ("23_contact_loss_latch_and_recontact",contact_loss_latch),
        ("24_asof_repeated_feedback",held_source_not_freshest),
        ("25_expired_permit_rejected_end_to_end",supervisor_certificate_rejection),
        ("26_late_future_state_rejected",reject_future_static),
        ("27_no_command_sink_or_physics_import",shadow_only_runtime),
        ("28_wrong_upstream_mode_blocks",reject_wrong_upstream_mode),
        ("29_no_motion_certificate_end_to_end",reject_missing_motion_authorization),
    ]
    for test, fn in procedures:
        try:
            trace=fn()
            framework.append({"name":test,"pass":True,"records":trace})
        except Exception as exc:
            framework.append({"name":test,"pass":False,"failure":f"{type(exc).__name__}: {exc}"})
    return framework


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    p.add_argument("--audit",type=Path)
    x=p.parse_args()
    root=x.root.resolve(strict=True)
    out=(x.out or root/"results/software_tests.json").resolve()
    result=exercise(root,out,x.audit or root/"results/model_actuator_audit.json")
    passed=sum(item["pass"] for item in result)
    payload={"status":"PASS" if passed==len(result) and len(result)>=16 else "FAILED",
             "test_count":len(result),"passed":passed,"failed":len(result)-passed,
             "source":"software_fixture","actuator_write_count":0,
             "simulation_step_calls":0,"hardware_connected":False,"physical_trials":0,"cases":result}
    with out.open("xb") as f:
        f.write(canonical_line(payload))
    print(f"{payload['status']}: {passed}/{len(result)} shadow bridge software fixtures.",flush=True)
    if payload["status"]!="PASS":
        raise SystemExit(1)


if __name__=="__main__":
    main()
