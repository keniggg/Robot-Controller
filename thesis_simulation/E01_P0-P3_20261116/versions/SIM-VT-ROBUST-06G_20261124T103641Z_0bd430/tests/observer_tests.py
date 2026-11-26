"""Independent 06G tests. Only software records, archival inputs and state vectors."""
import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import struct
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from post_step_audit.check import (REAL, canonical, check_successor, digest, fcl_report, inspect_trial,
                                  read_json, verify_solver_observation)
from stop_hold.replay import replay

FROZEN = ROOT/"source_inputs/freeze.json"
OUT = ROOT/"tests"
ROWS = []


def record(group, name, passed, observed):
    ROWS.append(dict(id="OBS-%03d"%(len(ROWS)+1),group=group,name=name,passed=bool(passed),observed=observed))


def write_json(path,obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")


def vector_tests(f):
    before = bytes.fromhex(f["initial_hex"])
    values = list(REAL.unpack(before))
    values[0] = .002
    values[1:25] = f["q1"] + f["v1"] + f["warm1"]
    after = REAL.pack(*values)
    success = check_successor(f,before,after)
    record("P4_STATE","exact frozen-vector analytic representative",success["passed"],success.get("post_p_norm"))
    checks = [
        ("missing pre scalar",before[:-8],after,"state_size_108"),
        ("extra post scalar",before,after+b"12345678","state_size_108"),
        ("wrong origin status",after,after,"pre_state_identity")]
    for name,i,target,reason in (
        ("zero elapsed",0,0.,"time_0_to_2ms"),("extra model edge",0,.004,"time_0_to_2ms"),
        ("time perturbation",0,math.nextafter(.002,1.) if hasattr(math,"nextafter") else .0020000000000000005,"time_0_to_2ms"),
        ("NaN velocity",9,float("nan"),"state_finite"),("infinite warmstart",17,float("inf"),"state_finite"),
        ("changed joint reference",25,0.,"row0_eight_ctrl"),("changed finger reference",31,-.02498,"row0_eight_ctrl"),
        ("changed exogenous dynamics",33,.1,"exogenous_state_changed"),("large warmstart",20,1e12,"post_outside_successor"),
        ("inside R/32 but outside q row0 enclosure",1,values[1]+1e-13,"row0_q_enclosure"),
        ("inside R/32 but outside v row0 enclosure",9,0.,"row0_v_enclosure")):
        changed = list(values)
        changed[i] = target
        checks.append((name,before,REAL.pack(*changed),reason))
    for name,b,a,expect in checks:
        r = check_successor(f,b,a)
        record("P4_STATE",name,not r["passed"] and expect in r["errors"],r["errors"])
    proper = dict(state_sha256=digest(before),pairs=[dict(row,collision=False) for row in f["pairs"]])
    for name, alter in (
        ("wrong FCL primary state", lambda r:r.update(state_sha256=digest(after))),
        ("absent FCL pair", lambda r:r["pairs"].pop()),("repeated FCL pair", lambda r:r["pairs"].__setitem__(2,r["pairs"][1])),
        ("geometry alias", lambda r:r["pairs"][5].update(a="unbound")),
        ("collision flag",lambda r:r["pairs"][2].update(collision=True)),
        ("zero clearance",lambda r:r["pairs"][2].update(distance_m=0.)),
        ("nonfinite clearance",lambda r:r["pairs"][2].update(distance_m=float("nan"))),
        ("distance differs from origin",lambda r:r["pairs"][2].update(distance_m=.123))):
        changed = copy.deepcopy(proper)
        alter(changed)
        try:
            fcl_report(changed,digest(before),f,original=True)
            result = None
        except (ValueError,TypeError) as exc:
            result = str(exc)
        record("P4_FCL",name,result is not None,result)
    for phase, raw in (("pre",before),("post",after)):
        post_phase = phase=="post"
        state = REAL.unpack(raw)
        row = dict(state_hex=raw.hex(),state_sha256=digest(raw),sim_time=state[0],qpos=list(state[1:9]),
                   qvel=list(state[9:17]),warmstart=list(state[17:25]),ctrl=list(state[25:33]),equality_active=True,
                   equality_id=0,equality_name="A_urdf_finger_mimic",generalized_applied_force=list(state[33:41]),
                   cartesian_applied_wrench=[list(state[i:i+6]) for i in range(41,107,6)],
                   warning_counts_and_lastinfo=[[0,0] for i in range(8)],native_entry_count=int(post_phase),
                   native_return_count=int(post_phase),stop_latched=post_phase,faulted=False,
                   solver_outputs_phase="last_mj_step_solver_evaluation_at_source_step_0" if post_phase else "not_evaluated",
                   solver_evaluated_at_s=0. if post_phase else None,ncon=0 if post_phase else None,
                   nefc=1 if post_phase else None)
        record("P4_SOLVER_SCHEMA",phase+" synthetic field contract",verify_solver_observation(row,raw,post_phase),
               "synthetic schema fixture in memory, no native call")
        changes = ([("invented prestep solver count",{"ncon":0}),("invented prestep constraint count",{"nefc":1})]
                   if not post_phase else [
                   ("relabels previous solver phase as endpoint dynamics",{"solver_evaluated_at_s":.002}),
                   ("unexpected contact",{"ncon":1}),("missing constraint",{"nefc":0}),
                   ("warning in last edge",{"warning_counts_and_lastinfo":[[0,0]]*7+[[1,2]]}),
                   ("missing warning class",{"warning_counts_and_lastinfo":[[0,0]]*7}),
                   ("changed external force",{"generalized_applied_force":[1.]*8}),
                   ("disabled equality",{"equality_active":False}),("fault",{"faulted":True}),
                   ("missing return",{"native_return_count":0}),("changing state identity",{"state_sha256":"0"*64})])
        for name,delta in changes:
            try:
                verify_solver_observation(dict(row,**delta),raw,post_phase)
                observed=None
            except ValueError as exc:
                observed=str(exc)
            record("P4_SOLVER_SCHEMA",name,observed is not None,observed)
    return success


def stop_tests(f):
    normal = replay(f)
    for name, result in (
        ("full synthetic dwell/hold completed",normal["diagnostic_state"]=="DIAGNOSTIC_ALL_SETTLED"),
        ("dwell each eight-axis group at 200ms",normal["dwell_arm_elapsed_ns"]==normal["dwell_finger_elapsed_ns"]==200_000_000),
        ("finite HOLD interval 202-402ms",normal["hold_start_elapsed_ns"]==202_000_000 and normal["hold_end_elapsed_ns"]==402_000_000),
        ("STOP and eight reference cursors / closing curve frozen",normal["echo_stayed_frozen"] and normal["old_finger_and_arm_cursor"]),
        ("retired write lease denied",normal["old_reference_fenced"]),
        ("hold termination fences rearm",normal["final_hold_closed"] and normal["no_automatic_resume"]),
        ("synthesized fixed signal drift measured per axis",normal["maximum_hold_drift_by_axis"]==[0.]*8),
        ("single 2ms result insufficient for STOP diagnosis",not replay(f,last_tick=1)["final_hold_closed"]),
        ("400ms cannot close finite HOLD",not replay(f,last_tick=200)["final_hold_closed"])):
        record("P6_STOP",name,result,{"real_braking_measured":False,"case":"normal","passed":result})
    for name in ("arm_moves","finger_moves","time_gap","missing","stale_echo","exogenous","coupling",
                 "missing_geometry","lagged_frame","extra_close","drift","repeat_stop","small_drift"):
        r=replay(f,name)
        if name in ("arm_moves","finger_moves"):
            ok = r["diagnostic_state"]=="DWELL" and r["hold_start_elapsed_ns"] is None and not r["final_hold_closed"]
        elif name=="repeat_stop":
            ok = r["diagnostic_state"]=="DIAGNOSTIC_ALL_SETTLED" and r["old_reference_fenced"]
        elif name=="small_drift":
            ok = r["diagnostic_state"]=="DIAGNOSTIC_ALL_SETTLED" and 9.9e-8<r["maximum_hold_drift_by_axis"][-1]<1.01e-7
        else:
            ok=r["diagnostic_state"]=="BLOCKED" and not r["final_hold_closed"]
        record("P6_STOP",name,ok,{k:r[k] for k in ("diagnostic_state","diagnostic_fault","owner_fault","hold_end_elapsed_ns",
                                                     "maximum_hold_drift_by_axis")})
    trace=normal.pop("trace")
    with (ROOT/"stop_hold/synthetic_timeline.csv").open("w",newline="") as out:
        w=csv.DictWriter(out,fieldnames=trace[0]);w.writeheader();w.writerows(trace)
    write_json(ROOT/"stop_hold/synthetic_result.json",normal)


def packet_tests(original):
    sha=digest(FROZEN.read_bytes())
    good=inspect_trial(original,FROZEN,sha)
    record("P4_SEAL","independent assembled runtime packet",good["passed"] and not good["native_first_step_verified"],good.get("errors"))
    write_json(ROOT/"post_step_audit/synthetic_packet_audit.json",good)
    if not good["passed"]:
        return
    def fresh_marker(t, filename, action):
        rec=read_json(t/filename)
        action(rec)
        (t/filename).write_bytes(canonical(rec)+b"\n")
    def mfinal(t,**changes):
        fresh_marker(t,"final.json",lambda obj:obj.update(changes))
    def reseal(t,n):
        final = read_json(t/"final.json")
        final["files"][n] = digest((t/n).read_bytes())
        if n=="events.jsonl":final["events_sha256"]=final["files"][n]
        write_json(t/"final.json",final)
    def mfile(t,n,fn):
        fresh_marker(t,n,fn)
        reseal(t,n)
    normal_ledger=original.parent.parent
    tests=[
        ("missing post vector",lambda t:(t/"post.bin").unlink(),"unsafe_artifact_name"),
        ("extra unsealed artifact",lambda t:(t/"continuation").write_text("2"),"unexpected_unsealed_artifacts"),
        ("missing mandatory digest",lambda t:fresh_marker(t,"final.json",lambda z:z["files"].pop("fp_post.json")),"missing_artifact_digest"),
        ("missing nonce tombstone",lambda t:next((t.parent.parent/"by_nonce").iterdir()).unlink(),"FileNotFoundError"),
        ("tampered attempt tombstone",lambda t:(t.parent.parent/"EDGE_ATTEMPTED.json").write_text("{}"),"durable_tombstones"),
        ("second entry reported",lambda t:mfinal(t,call_entries=2),"call_budget"),
        ("backend counts disagree",lambda t:mfinal(t,backend_call_returns=0),"backend_call_budget"),
        ("old queue survived",lambda t:mfinal(t,queue_depth=1),"stop_reference_queue"),
        ("latch removed",lambda t:mfinal(t,stop_latched=False),"stop_reference_queue"),
        ("unexpected rearm",lambda t:mfinal(t,rearm_enabled=True),"stop_reference_queue"),
        ("stale floating environment",lambda t:mfile(t,"fp_post.json",lambda z:z.update(machine="different")),"post_fp_abi"),
        ("substitute mislabeled third-party native",lambda t:mfinal(t,mode="NATIVE",native_mj_step_calls=1),"journal_origin"),
        ("nonzero native calls in substitute",lambda t:mfinal(t,native_mj_step_calls=1),"substitute_native_count_or_key"),
        ("receipt does not match q/v",lambda t:mfile(t,"successor.json",lambda z:z.update(post_p_norm=1.)),"successor_receipt"),
        ("post FCL imported from pre",lambda t:mfile(t,"post_fcl.json",lambda z:z.update(state_sha256=good["state"]["pre_state_sha256"])),"fcl_wrong_state"),
        ("resealed unsafe clearance",lambda t:mfile(t,"post_fcl.json",lambda z:z["pairs"][0].update(distance_m=.001)),"clearance_below_certificate"),
        ("truncated journal",lambda t:((t/"events.jsonl").write_bytes((t/"events.jsonl").read_bytes()[:-1]),reseal(t,"events.jsonl")),"journal_incomplete"),
        ("rejected altered signature",lambda t:mfile(t,"test_authority_public.hex",lambda z:None),"unused"),
    ]
    # The displayed test anchor belongs solely to this synthetic source.
    def replace_test_key(t):
        (t/"test_authority_public.hex").write_text("00"*32+"\n")
        reseal(t,"test_authority_public.hex")
    tests[-1]=("unrelated test public key",replace_test_key,"InvalidSignature")
    for name,mutate,expected in tests:
        with tempfile.TemporaryDirectory(prefix="observer_copy_",dir=OUT) as tmp:
            root=Path(tmp)/"ledger"
            shutil.copytree(str(normal_ledger),str(root))
            t=root/"by_trial"/original.name
            if mutate(t) is False:
                raise ValueError("fault injection failed")
            got=inspect_trial(t,FROZEN,sha)
            record("P4_SEAL",name,not got["passed"] and any(expected in e for e in got["errors"]),got["errors"])
    wrong=inspect_trial(original,FROZEN,"0"*64)
    record("P4_SEAL","wrong outside digest for frozen evidence",not wrong["passed"] and "trust_anchor_freeze" in str(wrong["errors"]),wrong["errors"])


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--packet",type=Path)
    args=ap.parse_args()
    frozen=read_json(FROZEN)
    success=vector_tests(frozen)
    stop_tests(frozen)
    if args.packet:
        packet_tests(args.packet.resolve())
    result=dict(coverage="per named assertion, deterministic synthetic tests; no statistical or line coverage interpretation",
                software_only=True,native_integrations=0,physical_trials=0,hardware_connections=0,
                state_outcome=success,passed=sum(r["passed"] for r in ROWS),total=len(ROWS),cases=ROWS)
    write_json(OUT/("observer_results.json" if args.packet else "observer_unit_results.json"),result)
    print(json.dumps({k:result[k] for k in ("passed","total")}),[r["id"] for r in ROWS if not r["passed"]])
    sys.exit(int(result["passed"]!=len(ROWS)))
