"""Execute fresh test-domain transactions without loading any model or SDK."""
import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import os
import shutil
import resource
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from observer.peers import prepare_peer
from observer.protocol import DOMAIN, ORDER, process_identity
from persistent_ledger.transaction import FixtureTransaction, reconcile, witness_events
from witness.offguest import verify_head

def write(p,d):
    with p.open("x",encoding="utf8") as f: json.dump(d,f,ensure_ascii=False,indent=2);f.write("\n")

def txn(loc, req="fixture-request", trial="fixture-trial", nonce="fixture-nonce", ledger="local"):
    return FixtureTransaction(loc/ledger,loc/"witness",req,trial,nonce,{"software_fixture":True})

def expect_error(func,*args):
    try: func(*args)
    except Exception as e: return type(e).__name__+":"+str(e)
    return "UNEXPECTED_SUCCESS"

def run_to(t,end):
    for name in ORDER[len(t.events):]:
        if name in ("STEP_ENTRY","STEP_RETURN"): data={"reservation_id":"SIM-ONLY-1"}
        else: data={"synthetic":True}
        t.record(name,data)
        if name==end: break

def race_worker(loc,tag,bar,q):
    bar.wait(timeout=6)
    try:
        t=txn(loc,ledger="local-"+tag)
        t.record("BUDGET_RESERVED",{"fake":True})
        t.close_fault("END_RACE");t.shutdown()
        q.put({"pid":os.getpid(),"result":"RESERVED"})
    except Exception as e: q.put({"pid":os.getpid(),"result":str(e)})

def abrupt(loc):
    t=txn(loc);run_to(t,"STEP_ENTRY")
    os._exit(73)

def one(i,loc):
    evidence={"fixture_dir":str(loc.relative_to(ROOT)),"formal_budget":0,"domain":DOMAIN}
    obs=None;ok=False
    if i==0:
        t=txn(loc);run_to(t,"EXIT");t.shutdown()
        info=reconcile(loc/"local",loc/"witness","fixture-trial")
        evidence.update(info)
        ok=info["count"]==len(ORDER) and t.owner["pid"]!=t.observer["pid"]
        obs="ALL_COMMITTED_DIFFERENT_OBSERVER_PID"
    elif i in (19,20,21,22,23):
        t=txn(loc)
        if i==19: # simultaneous reservation cannot be persisted due to a real directory collision
            old_limits=resource.getrlimit(resource.RLIMIT_FSIZE)
            old_handler=signal.signal(signal.SIGXFSZ,signal.SIG_IGN)
            resource.setrlimit(resource.RLIMIT_FSIZE,(0,old_limits[1]))
        elif i==20:
            t.record("BUDGET_RESERVED",{})
            (t.directory/"0002.committed.json").rename(loc/"saved-original-second.json")
        elif i==21:
            (t.directory/"0001.committed.json").unlink()
        elif i==22:
            t.proc.kill();t.proc.wait(timeout=3)
        elif i==23:
            original=t._read
            def tamper():
                answer=original()
                if "event" in answer: answer["event"]["observer_signature"]="ab"*64
                return answer
            t._read=tamper
        target="PREPARED" if i==20 else "BUDGET_RESERVED"
        try: obs=expect_error(t.record,target,{})
        finally:
            if i==19:
                resource.setrlimit(resource.RLIMIT_FSIZE,old_limits)
                signal.signal(signal.SIGXFSZ,old_handler)
        evidence.update(fault=t.close_fault("INJECTION"),acknowledged=[x["kind"] for x in t.events])
        t.shutdown()
        ev=witness_events(loc/"witness","fixture-trial")
        evidence["witnessed"]=[x["kind"] for x in ev]
        evidence["new_attempt"]=expect_error(txn,loc)
        required={19:"File too large",20:"LOCAL_WITNESS_LENGTH_MISMATCH",
                  21:"LOCAL_WITNESS_LENGTH_MISMATCH",22:("OBSERVER_LOST","BrokenPipe"),
                  23:"InvalidSignature"}[i]
        match=any(x in obs for x in required) if isinstance(required,tuple) else required in obs
        ok=match and evidence["new_attempt"]!="UNEXPECTED_SUCCESS" and target not in evidence["acknowledged"]
    elif i in (31,32):
        t=txn(loc);t.record("BUDGET_RESERVED",{});t.close_fault("TEST_END");t.shutdown()
        keys=("new-request","fixture-trial","new-nonce","different-local") if i==31 else (
              "new-request","different-trial","fixture-nonce","different-local")
        obs=expect_error(txn,loc,*keys)
        ok=("DUPLICATE_TRIAL" if i==31 else "DUPLICATE_NONCE") in obs
    elif i==33:
        ctx=mp.get_context("fork"); gate=ctx.Barrier(2); q=ctx.Queue()
        ps=[ctx.Process(target=race_worker,args=(loc,str(j),gate,q)) for j in range(2)]
        for p in ps:p.start()
        for p in ps:p.join(timeout=8)
        replies=[q.get(timeout=2) for _ in ps]
        evidence["process_results"]=replies
        ev=witness_events(loc/"witness","fixture-trial")
        evidence["build_reservations"]=sum(e["kind"]=="BUDGET_RESERVED" for e in ev)
        obs="ONE_CLAIM_ONE_DENIED"
        ok=sorted(r["result"]=="RESERVED" for r in replies)==[False,True] and evidence["build_reservations"]==1
    elif i==34:
        t=txn(loc);t.record("BUDGET_RESERVED",{})
        # Short abstract addresses avoid filesystem sun_path length limits on the SSD.
        addr="prebuild03-fixture-"+uuid.uuid4().hex
        child_code="import socket,sys;s=socket.socket(socket.AF_UNIX);s.connect(chr(0)+sys.argv[1]);s.recv(1)"
        with socket.socket(socket.AF_UNIX) as srv:
            srv.bind("\x00"+addr);srv.listen(2);srv.settimeout(3)
            children=[subprocess.Popen([sys.executable,"-B","-c",child_code,addr]) for _ in range(2)]
            allowed=process_identity(children[0].pid); peers=[]
            try:
                for j in range(2):
                    conn,_=srv.accept()
                    with conn:
                        try:
                            event=prepare_peer(t,conn,allowed);peers.append({"result":"PREPARED","child":event["payload"]["child_identity"]})
                        except Exception as e: peers.append({"result":str(e)})
                        conn.sendall(b"x")
            finally:
                for p in children: p.wait(timeout=3)
        evidence.update(allowed_child=allowed,peer_results=peers)
        t.close_fault("TEST_END");t.shutdown()
        obs="ONLY_PINNED_CHILD_PREPARED"
        ok=sorted(x["result"] for x in peers)==["PREPARED","UNEXPECTED_CHILD_IDENTITY"]
    elif i==35:
        proc=mp.get_context("fork").Process(target=abrupt,args=(loc,));proc.start();proc.join(timeout=8)
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            ev=witness_events(loc/"witness","fixture-trial")
            if ev[-1]["kind"]=="CRASH": break
            time.sleep(.02)
        evidence.update(exitcode=proc.exitcode,terminal=ev[-1],new_attempt=expect_error(txn,loc,
                "new-request","fixture-trial","new-nonce","restart-local"))
        obs=ev[-1]["payload"].get("outcome")
        ok=obs=="OUTCOME_UNKNOWN" and proc.exitcode==73 and "DUPLICATE_TRIAL" in evidence["new_attempt"]
    elif i==36:
        # Snapshot model = copy both local histories after a closed seed. No VM control.
        t=txn(loc,"seed","seed","seed");t.close_fault("TEST_SEED");t.shutdown()
        snap=loc/"pre-attempt-snapshot"
        shutil.copytree(loc/"local",snap/"local");shutil.copytree(loc/"witness",snap/"witness")
        t=txn(loc);t.record("BUDGET_RESERVED",{});t.close_fault("TEST_END");t.shutdown()
        guest=loc/"restored-guest"
        shutil.copytree(snap,guest)
        replay=txn(guest);replay.record("BUDGET_RESERVED",{})
        replay.close_fault("TEST_END");replay.shutdown()
        evidence["fixture_replay_after_dual_store_restore"]=True
        evidence["production_check"]=verify_head(None,None,None)
        obs=evidence["production_check"]["status"]
        ok=obs=="OFF_GUEST_WITNESS_UNBOUND" and not evidence["production_check"]["allow"]
    return obs,ok,evidence

CASES={
  0:("normal control","ALL_COMMITTED_DIFFERENT_OBSERVER_PID"),19:("local write failure","no ACK; permanent lock"),
 20:("local rollback","witness tip mismatch; deny"),21:("local deletion","missing local commit; deny"),
 22:("observer lost","no ACK; no retry"),23:("signature corrupted on receiving IPC","invalid signature; no ACK"),
 31:("duplicate trial","DUPLICATE_TRIAL"),32:("duplicate nonce","DUPLICATE_NONCE"),
 33:("race between two independent parents","ONE_CLAIM_ONE_DENIED"),
 34:("two concurrent child peers","ONLY_PINNED_CHILD_PREPARED"),
 35:("real parent process exits after STEP_ENTRY","OUTCOME_UNKNOWN"),
 36:("whole-guest two-store rollback, external witness absent","OFF_GUEST_WITNESS_UNBOUND")}

def main():
    p=argparse.ArgumentParser();p.add_argument("--label",required=True);p.add_argument("--case",type=int); opt=p.parse_args()
    dest=ROOT/"persistent_ledger"/"raw"/opt.label
    dest.mkdir(parents=True,exist_ok=False)
    out=[]
    for i,(name,expected) in CASES.items():
        if opt.case is not None and i!=opt.case:continue
        loc=dest/("case_%02d"%i);loc.mkdir()
        try: observed,ok,evidence=one(i,loc)
        except Exception as e:
            import traceback
            observed=type(e).__name__+":"+str(e);ok=False;evidence={"traceback":traceback.format_exc()}
        summary={"id":i,"name":name,"expected":expected,"observed":observed,"pass":ok,
                 "raw":str((loc/"receipt.json").relative_to(ROOT))}
        write(loc/"receipt.json",dict(summary,evidence=evidence))
        out.append(summary)
    report={"normal_control":next((r for r in out if r["id"]==0),None),"cases":[r for r in out if r["id"]],"formal_budgets_all_zero":True}
    write(dest/"index.json",report);print(json.dumps(report))
    return 0 if all(row["pass"] for row in out) else 1
if __name__=="__main__":raise SystemExit(main())
