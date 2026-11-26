"""New fixed protocol tests, without SDK, model, or official authorization."""
import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import os
import shutil
import sqlite3
import sys
import time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/"SIM-VT-ROBUST-06K-PREBUILD-03_20261125T052512Z_20c997"
sys.path[:0]=[str(ROOT),str(PARENT)]
from off_guest_witness.off_guest_witness_client import FixtureService,WitnessClient
from off_guest_witness.off_guest_witness_verifier import TEST,ZERO,digest,enc,verify,sign
from persistent_ledger.transaction import FixtureTransaction
from observer.protocol import process_identity
CTX=mp.get_context("fork")
XML="c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c"
RECIPE="d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32"
SDK="78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264"
TOOLSHA=hashlib.sha256((PARENT/"counter_integration/profile.json").read_bytes()).hexdigest()

def dump(p,d):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open("x",encoding="utf8") as f:json.dump(d,f,ensure_ascii=False,indent=2);f.write("\n")

def binding(tag="a"):
    return dict(request_id="TEST_REQUEST_"+tag,trial_id="TEST_TRIAL_"+tag,nonce="TEST_NONCE_"+tag,
      build_id="TEST_BUILD_"+tag,xml_sha256=XML,recipe_sha256=RECIPE,sdk_sha256=SDK,
      toolchain_sha256=TOOLSHA,process_identity=process_identity(),snapshot_id="SYNTHETIC_GENERATION_0")

def count(service):
    db=service.directory/"witness.sqlite"
    with sqlite3.connect(db.resolve().as_uri()+"?mode=ro",uri=True) as s:
        return [json.loads(row[0]) for row in s.execute("SELECT receipt FROM reservations ORDER BY seq")]

def fail(f,*a):
    try:f(*a)
    except Exception as e:return str(e)
    return "UNEXPECTED_SUCCESS"

def fresh(service,where):return WitnessClient(service.endpoint,service.pin,where)
def accept(cli,b):
    c=cli.challenge(b);return c,cli.reserve(b,c)

def step(name,seq=0,other=None):
    return dict(event=name,monotonic_ns=time.monotonic_ns(),process_identity=process_identity(),
                external_sequence=seq,detail=other)

def guest_run(endpoint,pin,guest,events_dir,phase,gate=None):
    b=binding();events=[step("NEW_PARENT")]
    cli=WitnessClient(endpoint,pin,guest/"parent"/"client")
    try:
        # Same trial/nonce and build, with freshly measured parent process identity.
        challenge,r=accept(cli,b);seq=r["sequence"];events.append(step("EXTERNAL_RESERVED",seq))
        if phase=="first":
            confirmed=cli.confirm(b,r);events.append(step("SIGNED_EXTERNAL_HEAD",seq,confirmed))
        if phase=="external_crash":
            dump(events_dir/"child.json",events);os._exit(71)
        tx=FixtureTransaction(guest/"parent"/"local",guest/"observer",b["request_id"],b["trial_id"],b["nonce"],b)
        event=tx.record("BUDGET_RESERVED",{"external_sequence":seq,"receipt_hash":r["current_event_hash"]})
        events.append(step("SIGNED_OBSERVER_COMMITTED",seq,event["observer_identity"]))
        events.append(step("PARENT_COMMITTED",seq,str(tx.directory)))
        tx.close_fault("END_BOUNDED_SOFTWARE_PREPARATION");tx.shutdown()
        events.append(step("OBSERVER_EXITED",seq,{"observer_exit":tx.proc.returncode}))
    except Exception as e:events.append(step("DENY",None,str(e)))
    dump(events_dir/(phase+".json"),events)

def child_denial(cli,b,r,path):
    dump(path,{"pid":os.getpid(),"denial":fail(cli.confirm,b,r)})

def compete(endpoint,pin,loc,gate,num):
    b=binding();cl=WitnessClient(endpoint,pin,loc/("racer"+str(num)))
    try:
        c=cl.challenge(b);gate.wait(4);r=cl.reserve(b,c);res={"status":"RESERVED","sequence":r["sequence"]}
    except Exception as e:res={"status":"DENY","reason":str(e)}
    dump(loc/("race"+str(num)+".json"),dict(res,pid=os.getpid()))

def rollback(s,loc,restart=False):
    guest=loc/"guest";events=loc/"steps";events.mkdir();snap=loc/"old-snapshot"
    (guest/"parent").mkdir(parents=True);(guest/"observer").mkdir()
    # Immutable baseline with pre-attempt nonce, trial and snapshot identifier.
    dump(guest/"parent"/"baseline.json",{"trial":"TEST_TRIAL_a","nonce":"TEST_NONCE_a","generation":0})
    dump(guest/"observer"/"baseline.json",{"generation":0});shutil.copytree(guest,snap)
    logs=[step("SNAPSHOT_BOTH_STORES")]
    p=CTX.Process(target=guest_run,args=(s.endpoint,s.pin,guest,events,"first"));p.start();p.join(8)
    if p.exitcode!=0:raise RuntimeError("FIRST_PARENT_FAILED")
    first=json.loads((events/"first.json").read_text());logs+=first;logs.append(step("FIRST_PARENT_EXIT",len(count(s)),p.exitcode))
    initial_receipt=count(s)
    # Only restore a fresh copy in this designated case tree. Preserve both prior stores.
    restored=loc/"restored-guest";shutil.copytree(snap,restored);logs.append(step("RESTORE_PARENT_AND_OBSERVER_FROM_SNAPSHOT",len(count(s))))
    if restart:s.restart();logs.append(step("WITNESS_RESTART_SAME_STORE",len(count(s)),s.epoch))
    q=CTX.Process(target=guest_run,args=(s.endpoint,s.pin,restored,events,"reconnect"));q.start();q.join(8)
    if q.exitcode!=0:raise RuntimeError("RECOVERY_PARENT_FAILED")
    retry=json.loads((events/"reconnect.json").read_text());logs+=retry
    e=retry[-1]["detail"]
    ok=("USED_REQUEST_ID" in str(e) and len(count(s))==1 and p.pid!=q.pid and
        any(r["event"]=="OBSERVER_EXITED" and r["detail"]["observer_exit"]==0 for r in first))
    return e,ok,{"steps":logs,"snapshot_scope":"copy of both software stores; same host, no live VM snapshot",
        "earlier_parent":p.pid,"new_parent":q.pid,"external_server_pid":s.proc.pid,
        "external_receipts":initial_receipt,"actual_os_hypervisor_restore":False}

def test(i,loc):
    used=lambda s:len(count(s))
    with FixtureService(loc/"service") as s:
        dump(loc/"service_public_pin.json",s.pin)
        cl=fresh(s,loc/"client"); b=binding();evidence={"service_pid":s.proc.pid,"external_scope":"same_host_fixture"}
        if i in (5,16):return rollback(s,loc,restart=i==16)
        if i==1:
            guest=loc/"guest";events=loc/"steps";events.mkdir()
            p=CTX.Process(target=guest_run,args=(s.endpoint,s.pin,guest,events,"external_crash"));p.start();p.join(6)
            denial=fail(cl.challenge,b);ok=p.exitcode==71 and used(s)==1 and "USED_REQUEST_ID" in denial
            evidence.update(exitcode=p.exitcode,events=json.loads((events/"child.json").read_text()),
                            local_observer_exists=(guest/"observer").exists())
        elif i==2:
            c,r=accept(cl,b)
            tx=FixtureTransaction(loc/"parent",loc/"observer",b["request_id"],b["trial_id"],b["nonce"],b)
            tx.record("BUDGET_RESERVED",{"external_sequence":r["sequence"]})
            s.stop();denial=fail(cl.confirm,b,r);tx.close_fault("EXTERNAL_LOST");tx.shutdown()
            ok=denial!="UNEXPECTED_SUCCESS" and cl.stage=="CLOSED" and tx.events[-1]["kind"]=="FAULT"
            evidence["events"]=[e["kind"] for e in tx.events]
        elif i in (3,4):
            c,r=accept(cl,b)
            # Present client with a correctly signed, matching fresh nonce response
            # carrying a stale sequence or inconsistent head. Signing identity TEST only.
            actual=cl._post
            def altered(op,msg):
                original=actual(op,msg)
                fields={k:original[k] for k in ("sequence","current_event_hash","binding_digest","client_challenge",
                                                "reservation_sequence","reservation_hash","proof")}
                if i==3:fields["sequence"]=0
                else:fields["current_event_hash"]="f"*64
                return sign(s.key,s.pin,"HEAD",s.epoch,fields)
            cl._post=altered;denial=fail(cl.confirm,b,r)
            ok=denial=="EXTERNAL_TIP_PROOF" and cl.stage=="CLOSED";evidence["correctly_signed_test_response"]=True
        elif i==6:
            barrier=CTX.Barrier(2);ps=[CTX.Process(target=compete,args=(s.endpoint,s.pin,loc,barrier,j)) for j in (1,2)]
            for p in ps:p.start()
            for p in ps:p.join(8)
            answers=[json.loads((loc/("race"+str(j)+".json")).read_text()) for j in (1,2)]
            ok=sorted(row["status"] for row in answers)==["DENY","RESERVED"] and used(s)==1
            denial="ONE_EXTERNAL_RESERVATION";evidence["children"]=answers
        elif i==7:
            guest=loc/"guest";events=loc/"steps";events.mkdir()
            p=CTX.Process(target=guest_run,args=(s.endpoint,s.pin,guest,events,"first"));p.start();p.join(8)
            denial=fail(cl.challenge,b);ok=p.pid!=os.getpid() and "USED_REQUEST_ID" in denial and used(s)==1
            evidence["prior_pid"]=p.pid;evidence["new_pid"]=os.getpid()
        elif i in (8,9):
            _,r=accept(cl,b);second=binding("b")
            field="trial_id" if i==8 else "nonce";second[field]=b[field]
            denial=fail(fresh(s,loc/"second").challenge,second);ok=denial=="REMOTE_DENY:USED_"+field.upper()
        elif i==10:
            c=cl.challenge(b);other=fresh(s,loc/"other");b2=binding("b");c2=other.challenge(b2)
            denial=fail(other.reserve,b2,c);ok=denial=="OLD_CHALLENGE_OR_BINDING" and used(s)==0
            evidence["used_old_challenge"]=c["challenge"];evidence["expected_new_challenge"]=c2["challenge"]
        elif i==11:
            c,r=accept(cl,b)
            tx=FixtureTransaction(loc/"parent",loc/"observer",b["request_id"],b["trial_id"],b["nonce"],b)
            old=tx.public;tx.public="ff"*32;denial=fail(tx.record,"BUDGET_RESERVED",{})
            tx.close_fault("OBSERVER_KEY_CHANGED");tx.shutdown()
            ok=denial=="OBSERVER_KEY_OR_DOMAIN_MISMATCH" and used(s)==1
            evidence.update(original_observer_public_key=old,substituted_key="ff"*32)
        elif i==12:
            _,r=accept(cl,b);p=CTX.Process(target=child_denial,args=(cl,b,r,loc/"other_process.json"));p.start();p.join(5)
            ev=json.loads((loc/"other_process.json").read_text());denial=ev["denial"]
            ok=denial=="CLIENT_PROCESS_CHANGED" and ev["pid"]!=cl.owner;evidence.update(ev)
        elif i==13:
            c,r=accept(cl,b);bad=dict(b,sdk_sha256="01"*32)
            denial=fail(cl.confirm,bad,r);ok=denial=="CONFIRM_BINDING_OR_RECEIPT" and used(s)==1
            evidence.update(expected_sdk=b["sdk_sha256"],submitted_sdk=bad["sdk_sha256"],dynamic_library_executed=False)
        elif i==14:
            c,r=accept(cl,b);old=s.epoch;s.restart();denial=fail(fresh(s,loc/"after_recovery").challenge,b)
            ok=denial=="REMOTE_DENY:USED_REQUEST_ID" and s.epoch>old and used(s)==1
            evidence.update(before=old,after=s.epoch,retained_hash=count(s)[0]["current_event_hash"])
        elif i==15:
            c,r=accept(cl,b);old=s.epoch;s.restart();denial=fail(cl.confirm,b,r)
            ok=denial=="SERVICE_RESTARTED" and cl.stage=="CLOSED" and s.epoch==old+1
            evidence.update(challenge_epoch=old,current_epoch=s.epoch)
        elif i=="W17":
            c,r=accept(cl,b);old=cl.confirm(b,r);cl._post=lambda *_:old
            denial=fail(cl.confirm,b,r);ok=denial=="STALE_SIGNED_HEAD";evidence["old_receipt"]=old
        elif i=="W18":
            c,r=accept(cl,b);f=cl._post
            cl._post=lambda op,msg:dict(f(op,msg),signature="00"*64)
            denial=fail(cl.confirm,b,r);ok=denial=="INVALID_WITNESS_SIGNATURE_OR_DATA"
        elif i=="W19":
            c,r=accept(cl,b);cl.pin=dict(cl.pin,service_id="DIFFERENT_HOST")
            denial=fail(cl.confirm,b,r);ok=denial=="WITNESS_IDENTITY_SERVICE_ID"
        elif i=="W20":
            c,r=accept(cl,b);ep=type(s.endpoint)(str(s.endpoint));ep.test_credential="wrong";cl.endpoint=ep
            denial=fail(cl.confirm,b,r);ok=denial=="REMOTE_DENY:FIXTURE_CLIENT_IDENTITY"
        elif i=="W21":
            c=cl.challenge(b);denial=fail(verify,c,s.pin,"CHALLENGE",c["expires_utc_ns"])
            ok=denial=="RESPONSE_EXPIRED"
        elif i=="W22":
            base=fresh(s,loc/"shared");b0=binding("zero");_,r0=accept(base,b0)
            other=fresh(s,loc/"other");b1=binding("one");_,r1=accept(other,b1)
            client=fresh(s,loc/"shared");b2=binding("two");real=client._post
            def forge(op,msg):
                orig=real(op,msg)
                fields={k:orig[k] for k in ("challenge","binding_digest","client_challenge","sequence","current_event_hash","proof")}
                fields["proof"]=[]
                return sign(s.key,s.pin,"CHALLENGE",s.epoch,fields)
            client._post=forge;denial=fail(client.challenge,b2);ok=denial=="EXTERNAL_CHALLENGE_TIP_PROOF"
            evidence.update(floor=r0["current_event_hash"],new_head=r1["current_event_hash"])
        elif i=="W23":
            # A legitimate disjoint reservation advances external sequence and carries its signed link.
            c,r=accept(cl,b);cli2=fresh(s,loc/"second");c2,r2=accept(cli2,binding("b"))
            head=cl.confirm(b,r);denial="SIGNED_MULTI_EVENT_EXTENSION_VERIFIED"
            ok=head["sequence"]==2 and len(head["proof"])==1 and head["proof"][0]["current_event_hash"]==r2["current_event_hash"]
            evidence["head"]=head
        elif i=="W24":
            _,r=accept(cl,b);original_pid=s.proc.pid;old_epoch=s.epoch
            # Capture a consistent, committed SQLite backup while original service is live.
            restored=loc/"replacement-external-store";restored.mkdir()
            with sqlite3.connect(s.directory.joinpath("witness.sqlite").resolve().as_uri()+"?mode=ro",uri=True) as src:
                with sqlite3.connect(str(restored/"witness.sqlite")) as dst:src.backup(dst)
            shutil.copyfile(s.directory/"provisioned",restored/"provisioned")
            s.stop()
            replacement=FixtureService(restored)
            # Independent test operator restores the SAME test service key/pin; no production key.
            replacement.pin=dict(s.pin);replacement.key=s.key
            with replacement:
                fresh_client=fresh(replacement,loc/"reconnected")
                denial=fail(fresh_client.challenge,b);restored_rows=count(replacement)
                ok=(denial=="REMOTE_DENY:USED_REQUEST_ID" and replacement.proc.pid!=original_pid and
                    replacement.epoch==old_epoch+1 and len(restored_rows)==1 and
                    restored_rows[0]["current_event_hash"]==r["current_event_hash"])
                evidence.update(original_pid=original_pid,recovery_pid=replacement.proc.pid,
                    original_epoch=old_epoch,recovery_epoch=replacement.epoch,original_path=str(s.directory),
                    replacement_path=str(restored),backup_receipt_hash=restored_rows[0]["current_event_hash"],
                    backup_method="SQLite online backup of committed store, restored in distinct path")
        evidence["externally_committed"]=used(s);return denial,ok,evidence

NAMES=["crash after external commit","lose external service after local commit","external sequence decreases",
 "external head changes","restore two guest stores","two concurrent parents","new PID repeated request",
 "same trial new nonce","new trial duplicate nonce","old challenge","local observer key change",
 "parent process identity changed","runtime identity changed","restart retains consumed claim",
 "active challenge across service restart","restored guest reconnects after witness restart"]
W={17:"replay previous signed HEAD",18:"invalid witness signature",19:"substituted witness identity",
   20:"fixture transport identity missing",21:"response expiry",22:"signed forward head lacking extension proof",
   23:"independently signed intervening chain link",24:"restore committed external database backup on replacement service"}
EXPECT=["permanent claim despite crash","deny and local fault","reject stale sequence","reject head",
 "surviving service rejects repeated request","one external claim","reject prior request from new pid",
 "reject used trial","reject used nonce","reject old challenge","reject changed signing key",
 "reject changed client process","reject SDK digest change","persist spent despite restart",
 "reject unexpected service epoch","remote denies after rollback and restart"]

def main():
    ap=argparse.ArgumentParser();ap.add_argument("--label",default="sealed");ap.add_argument("--case");args=ap.parse_args()
    loc=ROOT/"off_guest_witness"/"raw"/args.label;loc.mkdir(parents=True,exist_ok=False)
    rows=[]
    for i in list(range(1,17))+["W"+str(j) for j in W]:
        if args.case and str(i)!=args.case:continue
        name=NAMES[i-1] if type(i)==int else W[int(i[1:])]
        expected=EXPECT[i-1] if type(i)==int else name
        d=loc/("case_"+str(i));d.mkdir()
        try:observed,ok,e=test(i,d)
        except Exception as exc:
            import traceback
            observed=str(exc);ok=False;e={"traceback":traceback.format_exc()}
        file=d/"result.json"
        row=dict(id=i,name=name,expected=expected,observed=observed,**{"pass":ok},raw=str(file.relative_to(ROOT)))
        if args.label=="sealed" and i in (5,16):
            target=ROOT/"anti_rollback"/"raw"/("case_%02d.json"%i)
            row["raw"]=str(target.relative_to(ROOT));dump(target,dict(row,evidence=e))
        dump(file,dict(row,evidence=e));rows.append(row)
        print(i,ok,observed,flush=True)
    dump(loc/"index.json",{"cases":[r for r in rows if type(r["id"])==int],"additional":[r for r in rows if type(r["id"])!=int]})
    return 0 if all(x["pass"] for x in rows) else 1
if __name__=="__main__":raise SystemExit(main())
