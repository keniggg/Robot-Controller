"""Integrate every sealed E04-A advisory with causal static robot feedback.

Only the allowlisted observation and advisory envelope reaches the bridge.
Physical event metadata is opened after every shadow stream has been generated.
The replay has no simulation or device transport dependency.
"""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import hashlib
import json
from itertools import zip_longest, groupby
from pathlib import Path
import sys

APP = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
E04 = APP / "SIM-E04-A_20261118T101611Z_abd829"
E03 = APP / "SIM-E03-A_20261118T094311Z_fcba0b"
E02 = APP / "SIM-E02-B_20261118T082354Z_1ba6ab"
SRC_MANIFEST = Path("results/SIM_E04_A/replay_manifest.json")
EVENT_AUDIT = Path("results/SIM_E04_A/event_decision_audit.csv")
METHODS = ("R0_quality", "M0_prototype", "M1_prototype")
CONDITIONS = ("nominal", "delay30", "drop_burst")
STATES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact", None)
ROW_FIELDS = {"timestamp_sim", "decision_step", "source_group_id", "trial_id", "condition", "fold_id",
              "methods", "robot_observation", "archived_visual", "contact_clock"}
STATE_FIELDS = {"sim_time", "physics_step", "joint_position", "joint_velocity", "end_effector_pose",
                "gripper_opening_feedback", "gripper_velocity_feedback", "actuator_feedback",
                "state_timestamp", "state_validity", "model_hash", "source"}
PUBLIC_FEEDBACK_FIELDS = {"valid", "joint_limits_ok", "opening_m", "commanded_gap_m",
                          "source_time_s", "delivery_time_s"}
METHOD_FIELDS = {"estimate", "advisory"}
TOLE = 1e-8
PHYSICALEVENTHORIZON_S = .30
ORIGIN_STATIC = "mj_forward_static_restoration"


def check(predicate, message):
    if not predicate:
        raise RuntimeError(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def canonical_line(value):
    return (json.dumps(value, sort_keys=True, ensure_ascii=False, separators=(",", ":"),
                       allow_nan=False)+"\n").encode("utf-8")


def write_json(path, value):
    with path.open("xb") as stream:
        stream.write(canonical_line(value))


def seals(root):
    out = {}
    with (root / "SHA256SUMS").open(encoding="utf-8") as f:
        for line in f:
            h, name = line.rstrip("\n").split("  ", 1)
            check(name not in out, "Duplicate predecessor inventory path")
            out[name] = h
    return out


def frozen(root, inv, path, expected=None, verified=None):
    path = path.resolve(strict=True)
    rel = str(path.relative_to(root))
    h = digest(path)
    check(inv.get(rel) == h and (expected is None or expected == h),
          f"Archive hash mismatch: {path}")
    if verified is not None:
        heartbeat = (str(path), h)
        if heartbeat not in verified:
            verified.add(heartbeat)
    return path


def verify_manifest(verified):
    a4 = seals(E04)
    a3 = seals(E03)
    a2 = seals(E02)
    source_path = frozen(E04, a4, E04 / SRC_MANIFEST, verified=verified)
    src = read_json(source_path)
    check(src["status"] == "REPLAYED" and src["decisions"] == 21000 and
          src["method_decisions"] == 63000 and set(src["condition_names"]) == set(CONDITIONS) and
          tuple(src["estimator_ids"]) == METHODS and len(src["outputs"]) == 33 and
          src["closed_loop_executed"] is False and src["estimator_inference_executed"] is False,
          "E04-A source inventory differs from contracted replay")
    out = []
    for e in src["outputs"]:
        p = frozen(E04, a4, E04 / e["path"], e["sha256"], verified)
        e03 = frozen(E03, a3, Path(e["source_prediction_path"]), e["source_prediction_sha256"], verified)
        out.append((e, p, e03))
    groups = {x[0]["source_group_id"] for x in out}
    combinations = {(x[0]["source_group_id"],x[0]["condition"]) for x in out}
    check(len(groups) == 11 and len(combinations) == 33 and sum(x[0]["rows"] for x in out) == 21000,
          "Source groups or expected sample count incomplete")
    return source_path, out, a4, a2


def public_frames(path, archive_inv, trial_ids, model_hash, verified):
    output = {}
    total = 0
    for rec in rows(path):
        check(set(rec) == {"trial_id", "slot", "frame_id", "source_group_id", "state"}, "Unrecognized static frame envelope")
        trial = rec["trial_id"]
        check(trial in trial_ids, f"Unexpected trial in public state inventory: {trial}")
        lf = output.setdefault(trial, [])
        state = rec["state"]
        check(set(state) == STATE_FIELDS and state["model_hash"] == model_hash and
              state["source"] == ORIGIN_STATIC and state["state_validity"] is True and
              abs(float(state["state_timestamp"])-float(state["sim_time"])) <= TOLE,
              "Static public state fields/model/provenance mismatch")
        check(rec["slot"] == len(lf) and (not lf or state["sim_time"] > lf[-1]["state"]["sim_time"]),
              "Nonmonotone static public frame source")
        lf.append(rec)
        total += 1
    check(total == 1054 and set(output) == trial_ids, "Did not recover all 1,054 frozen public frames")
    for trial, selected in output.items():
        fname = E02 / "datasets/SIM_E02_B/sensor_observation/nominal" / trial / "regular_slot_index.jsonl"
        index = frozen(E02, archive_inv, fname, verified=verified)
        for pair in zip_longest(rows(index), selected):
            frame, rec = pair
            check(frame is not None and rec is not None, f"Static frame/index count differs for {trial}")
            check(frame["frame_id"] == rec["frame_id"] and frame["slot"] == rec["slot"] and
                  frame["physics_step"] == rec["state"]["physics_step"] and
                  abs(frame["timestamp_sim"] - rec["state"]["sim_time"]) <= TOLE,
                  f"Static frame/index time mismatch for {trial}")
    return output


def paired_history(entry, e04path, e03path, public):
    times = [r["state"]["sim_time"] for r in public]
    for seq, pair in enumerate(zip_longest(rows(e04path), rows(e03path))):
        row, e03 = pair
        check(row is not None and e03 is not None and seq < entry["rows"], "Frozen estimate/advisory length conflict")
        check(set(row) == ROW_FIELDS and set(row["methods"]) == set(METHODS),
              f"Unrecognized fields at {e04path}:{seq+1}")
        for k in ("trial_id", "condition", "source_group_id", "fold_id"):
            check(row[k] == entry[k], f"Archived row identity mismatch {k}")
        t = row["timestamp_sim"]
        check(row["decision_step"] == 5*seq and abs(t - 0.01*seq) <= TOLE
              and abs(t - e03["decision_time_s"]) <= TOLE,
              "Decision clock is not the frozen 100 Hz clock")
        source = row["robot_observation"]
        check(set(source) == PUBLIC_FEEDBACK_FIELDS and source["valid"] is True,
              "Unknown or invalid archived public feedback")
        idx = bisect_right(times,t+TOLE)-1
        check(idx >= 0, "Feedback precedes all public state")
        frame = public[idx]
        check(frame["source_group_id"]==entry["source_group_id"],"Wrong physical feedback source group")
        state = frame["state"]
        st = state["state_timestamp"]
        check(st <= t+TOLE and abs(st - source["source_time_s"]) <= TOLE
              and abs(st - source["delivery_time_s"]) <= TOLE
              and abs(state["gripper_opening_feedback"] - source["opening_m"]) <= TOLE,
              f"Restored state does not match archived as-of robot feedback {entry['trial_id']} {t}")
        for est in METHODS:
            p = row["methods"][est]
            check(set(p) == METHOD_FIELDS and p["estimate"] == e03["methods"][est],
                  f"Changed estimator payload at {entry['trial_id']} {t} {est}")
            adv = p["advisory"]
            check(adv["motion_permitted"] is False and adv["estimator_id"] == est
                  and adv["contact_state"] in STATES and adv["slip_state_valid"] is False
                  and adv["stability_state_valid"] is False,
                  "Archived advice has uncontracted positive authority")
            check(p["estimate"]["score_calibrated"] is False and
                  p["estimate"]["slip"]["valid"] is False and p["estimate"]["stability"]["valid"] is False,
                  "Archived inference overclaimed calibration")
        yield row, frame


def bind_code(root):
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from bridge import BridgeSupervisor
    return BridgeSupervisor


def assert_shadow_only(result, row, state, est):
    original = row["methods"][est]
    check(result["raw_advisory"] == original["advisory"] and result["raw_estimate"] == original["estimate"],
          "Bridge changed frozen estimate or advice")
    check(result["motion_permitted"] is False,
          "Bridge exceeded shadow-only authorization")
    receipt = result["receipt"]
    check(receipt["source"] != "software_fixture" and
          all(receipt[k] is None for k in ("command_accepted_time", "command_executed_time", "execution_feedback_time")),
          "Archived replay fabricated acceptance, execution or physical feedback")
    check(receipt["command_created_time"] == row["timestamp_sim"] and
          receipt["command_received_time"] == row["timestamp_sim"],
          "Shadow timestamp phases no longer match deterministic replay clock")
    check(state["state_timestamp"] <= row["timestamp_sim"]+TOLE,
          "Future state was used by the shadow bridge")
    check(result["command"]["command_type"] in
          {"STOP","HOLD","REQUEST_NEW_OBSERVATION","REJECT","FAULT_LATCH"},
          "Unexpected shadow command enum")
    check(receipt["command_id"] == result["command"]["command_id"], "Wrong receipt command ID")
    return result


def output_stream(entry, e04path, e03path, public, supervisor_class, audit):
    runners = {m: supervisor_class(audit) for m in METHODS}
    for m, bridge in runners.items():
        bridge.reset(entry["trial_id"], entry["condition"],m)
    for row, frame in paired_history(entry,e04path,e03path,public):
        t = row["timestamp_sim"]
        state = frame["state"]
        methods = {}
        for m, p in row["methods"].items():
            controller = runners[m]
            r = assert_shadow_only(controller.process(row,state,received_at=t),row,state,m)
            methods[m] = {
                "estimate": p["estimate"],
                "advisory": p["advisory"],
                "bridge": {key:val for key,val in r.items() if key not in ("state","raw_estimate","raw_advisory")},
            }
        yield {"trial_id": row["trial_id"], "condition": row["condition"], "fold_id": row["fold_id"],
               "source_group_id":row["source_group_id"], "timestamp_sim": t, "decision_step":row["decision_step"],
               "slot":frame["slot"], "frame_id":frame["frame_id"], "state":state, "methods":methods}


def phase_summaries(summary, item):
    for m, x in item["methods"].items():
        scope = (item["condition"],m)
        entry = summary.setdefault(scope, {
            "decisions": 0, "original_advice_counts": Counter(), "bridge_command_counts":Counter(),
            "bridge_receipt_source_counts":Counter(), "bridge_watchdog_state_counts":Counter(),
            "created":0, "received":0,"shadow_accepted":0,"rejected":0,"accepted_for_execution":0,
            "executed":0,"physical_feedback_received":0,"causal_static_state_observations":0,
            "original_estimate_invalid":0, "original_goal_localization_invalid":0,
            "motion_permitted":0, "fault_state_counts":Counter()})
        entry["decisions"]+=1
        adv, est, b = x["advisory"],x["estimate"],x["bridge"]
        rec=b["receipt"]
        entry["original_advice_counts"][adv["proposed_action"]]+=1
        entry["bridge_command_counts"][b["command"]["command_type"]]+=1
        entry["bridge_receipt_source_counts"][str(rec["source"])]+=1
        entry["bridge_watchdog_state_counts"][str(rec["watchdog_state"])]+=1
        entry["fault_state_counts"][str(rec["fault_state"])]+=1
        entry["original_estimate_invalid"]+=int(not est["decision_valid"])
        entry["original_goal_localization_invalid"]+=int(not adv["target_localization_valid"])
        entry["motion_permitted"]+=int(b["motion_permitted"])
        entry["causal_static_state_observations"]+=1
        for destination, source in (("created","command_created_time"),("received","command_received_time"),
                                    ("shadow_accepted","shadow_acceptance_time"),("rejected","command_rejected_time"),
                                    ("accepted_for_execution","command_accepted_time"),("executed","command_executed_time"),
                                    ("physical_feedback_received","execution_feedback_time")):
            entry[destination]+=int(rec[source] is not None)


def audit_physical_events(outdir, output_paths, inv, verified):
    """Retain frozen causal attribution. A STOP mapping must not repair the M0 defect."""
    event_path = frozen(E04,inv,E04/EVENT_AUDIT,verified=verified)
    with event_path.open(encoding="utf-8",newline="") as f:
        original = list(csv.DictReader(f))
    check(len(original)==198,"Incomplete frozen event table")
    file_cache={}
    result=[]
    for item in original:
        key=(item["trial_id"],item["condition"])
        if key not in file_cache:
            file_cache[key]=list(rows(output_paths[key]))
        est=item["estimator_id"]
        sequence=file_cache[key]
        t=float(item["physical_event_time_s"])
        j=float(item["physical_phase_end_s"])
        end=t+PHYSICALEVENTHORIZON_S
        observed=[r for r in sequence if r["timestamp_sim"]>=t-TOLE and
                  r["timestamp_sim"]<j-TOLE and r["timestamp_sim"]<=end+TOLE]
        typed=[r["methods"][est]["bridge"]["command"]["command_type"] for r in observed]
        controllers=[r["methods"][est]["advisory"]["controller_state"] for r in observed]
        stops=[r["timestamp_sim"] for r in observed if r["methods"][est]["bridge"]["command"]["command_type"]=="STOP"]
        original_causal=item["new_evidence_linked_stop_time_s"]
        if original_causal:
            source_stop=float(original_causal)
            matched=any(abs(s-source_stop)<=TOLE for s in stops)
        else:
            matched=None
        # A new mapped STOP from an unrelated archived advisory is not a newly detected physical loss.
        result.append({**item,"bridge_mapped_stop_first_time_s":stops[0] if stops else None,
                       "bridge_mapped_stop_decisions":len(stops),
                       "bridge_shadow_command_sequence":"|".join(k for k,_ in groupby(typed)),
                       "archived_controller_state_sequence":"|".join(k for k,_ in groupby(controllers)),
                       "archived_causal_new_stop_preserved":matched,
                       "bridge_creates_estimator_contact_loss_detection":False})
    m0=[p for p in result if p["event"]=="contact_loss" and p["estimator_id"]=="M0_prototype"]
    check(len(m0)==6 and all(not a["new_evidence_linked_stop_time_s"] and a["any_stop_time_s"] for a in m0),
          "Lost the six archived M0 attribution gaps")
    def make_csv(name, values):
        with (outdir/name).open("x",encoding="utf-8",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(values[0]))
            writer.writeheader()
            writer.writerows(values)
    make_csv("event_bridge_audit.csv",result)
    make_csv("m0_contact_loss_events.csv",m0)
    return {"event_rows":len(result), "m0_contact_loss_rows":len(m0), "m0_new_evidence_linked_stop_events":0,
            "m0_any_archived_stop_events":sum(bool(a["any_stop_time_s"]) for a in m0),
            "m0_bridge_mapped_stop_events":sum(a["bridge_mapped_stop_decisions"]>0 for a in m0),
            "remaining_source_evidence_linked_stops":sum(bool(a["new_evidence_linked_stop_time_s"]) for a in result),
            "translated_source_evidence_linked_stops":sum(a["archived_causal_new_stop_preserved"] is True for a in result),
            "event_audit_origin":str(event_path), "event_audit_origin_sha256":digest(event_path),
            "attribution_notes":"Only the frozen E04-A causal event result is conserved. The bridge does not detect physical contact loss."}


def run(root,outdir):
    static_file = root/"results/mujoco_static_public_states.jsonl"
    audit_file = root/"results/model_actuator_audit.json"
    freeze = root/"audit/design_freeze.json"
    check(root.name.startswith("SIM-E04-B-IFACE_") and root.parent==APP and root in outdir.parents and freeze.is_file(),
          "Replay runs only after the isolated configuration freeze")
    authority = read_json(freeze)
    check(authority.get("before_full_archived_replay") is True and
          authority.get("actuation_enabled") is False and authority.get("physics_stepping_enabled") is False,
          "Independent freeze does not attest to shadow-only replay")
    required = [static_file, audit_file, root/"configs/interface_protocol.json", Path(__file__).resolve()]
    required.extend(sorted((root/"bridge").glob("*.py")))
    for path in required:
        rel = str(path.relative_to(root))
        check(authority["files"].get(rel) == digest(path), f"Design freeze mismatch: {rel}")
    model_audit = read_json(audit_file)
    contract = model_audit["bridge_contract"]
    model_hash=contract["model_hash"]
    check(isinstance(model_hash,str) and len(model_hash)==64,"Expected bundle SHA256")
    source_hashes=set()
    manifest, entries, inv4, inv2=verify_manifest(source_hashes)
    frames=public_frames(static_file,inv2,{e[0]["trial_id"] for e in entries},model_hash,source_hashes)
    supervisor_class=bind_code(root)
    outdir.mkdir(parents=True,exist_ok=False)
    outputs=[]
    output_paths={}
    summary={}
    used_cmd_ids=set()
    for entry,in4,in3 in entries:
        trial,condition,fold=entry["trial_id"],entry["condition"],entry["fold_id"]
        path=outdir/"streams"/fold/condition/(trial+".jsonl")
        path.parent.mkdir(parents=True,exist_ok=True)
        n=0
        forward=output_stream(entry,in4,in3,frames[trial],supervisor_class,model_audit)
        generated=hashlib.sha256()
        with path.open("xb") as f:
            for row in forward:
                line=canonical_line(row)
                generated.update(line)
                f.write(line)
                phase_summaries(summary,row)
                for m, x in row["methods"].items():
                    uid=x["bridge"]["command"]["command_id"]
                    check(uid not in used_cmd_ids,"Duplicate shadow command across trial/condition/estimator/decision")
                    used_cmd_ids.add(uid)
                n+=1
        h=generated.hexdigest()
        check(n==entry["rows"] and h==digest(path),"Output stream length or flush mismatch")
        independent=hashlib.sha256()
        for row in output_stream(entry,in4,in3,frames[trial],supervisor_class,model_audit):
            independent.update(canonical_line(row))
        check(independent.hexdigest()==h,"Reinitialized shadow replay differs")
        outputs.append({"path":str(path.relative_to(root)), "sha256":h,
                        "second_replay_sha256":independent.hexdigest(),"rows":n,
                        "fold_id":fold,"trial_id":trial,"condition":condition,
                        "source_group_id":entry["source_group_id"],
                        "e04a_advice_path":str(in4),"e04a_advice_sha256":entry["sha256"],
                        "e03a_prediction_path":str(in3),"e03a_prediction_sha256":entry["source_prediction_sha256"]})
        output_paths[(trial,condition)]=path
    check("mujoco" not in sys.modules,"Replay stage imported model physics")
    events=audit_physical_events(outdir,output_paths,inv4,source_hashes)
    counts=[{"condition":c,"estimator_id":m,**v} for (c,m),v in sorted(summary.items())]
    check(sum(x["decisions"] for x in counts)==63000 and len(outputs)==33 and len(used_cmd_ids)==63000,
          "Wrong full integration size")
    check(sum(x["original_estimate_invalid"] for x in counts)==945,"Original rejection pattern changed")
    totals={k:sum(row[k] for row in counts) for k in
            ("created","received","shadow_accepted","rejected","accepted_for_execution","executed",
             "physical_feedback_received","causal_static_state_observations","original_estimate_invalid",
             "original_goal_localization_invalid","motion_permitted")}
    check(totals["created"]==totals["received"]==63000 and totals["accepted_for_execution"]==
          totals["executed"]==totals["physical_feedback_received"]==totals["motion_permitted"]==0,
          "Archived advice was not strictly shadow-only")
    for name, found_hash in source_hashes:
        check(digest(Path(name)) == found_hash, f"Changed frozen replay input: {name}")
    hashed_sources={p:h for p,h in sorted(source_hashes)}
    for p in (static_file,audit_file,freeze):
        hashed_sources[str(p)] = digest(p)
    write_json(outdir/"replay_summary.json",{
        "status":"PASS","source_manifest":str(manifest), "stream_count":len(outputs),
        "trial_count":len(frames),"source_group_count":len({x["source_group_id"] for x in outputs}),
        "decision_timestamps":sum(x["rows"] for x in outputs),"method_decisions":len(used_cmd_ids),
        "mujoco_static_public_frames":sum(len(v) for v in frames.values()),
        "replay_state_provenance":ORIGIN_STATIC,"static_state_manifest_path":str(static_file),
        "model_hash":model_hash,"counts":counts,"totals":totals,
        "duplicate_command_ids":0,"independent_rebuild_matches":len(outputs),
        "outputs":outputs,"event_audit":events,"verified_source_hashes":hashed_sources,
        "posthoc_event_audit_after_shadow_seal":True,
        "shadow_command_log_scope":"per-stream receipt and command records; no physical execution sink",
        "event_bridge_audit_sha256": digest(outdir/"event_bridge_audit.csv"),
        "m0_contact_loss_events_sha256": digest(outdir/"m0_contact_loss_events.csv"),
        "physics_step_api_called_in_replay":False,"actuator_write_count":0,"mujoco_imported_by_replay":False,
        "hardware_connected":False,"closed_loop_started":False,
        "method_comparison_scope":"same three frozen methods; no model selection, fit or fresh inference"})
    print(f"PASS {len(outputs)} immutable streams; {len(used_cmd_ids)} matched bridge decisions; "
          f"{events['m0_contact_loss_rows']} M0 contact-loss audit rows.",flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    root=args.root.resolve(strict=True)
    path=(args.out or root/"results/archived_replay").resolve()
    run(root,path)


if __name__=="__main__":
    main()
