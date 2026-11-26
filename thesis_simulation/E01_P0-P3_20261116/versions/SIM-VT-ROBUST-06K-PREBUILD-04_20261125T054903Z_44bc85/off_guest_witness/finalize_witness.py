"""Aggregate signed evidence and independently read each retained SQLite head."""
import csv
import hashlib
import json
import sqlite3
import sys
import time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/"SIM-VT-ROBUST-06K-PREBUILD-03_20261125T052512Z_20c997"
sys.path.insert(0,str(ROOT))
from off_guest_witness.off_guest_witness_verifier import TEST,ZERO,verify_chain
def dump(p,d):
    with p.open("x",encoding="utf8") as f:json.dump(d,f,ensure_ascii=False,indent=2);f.write("\n")
def table(p,names,rows):
    with p.open("x",encoding="utf8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=names);w.writeheader();w.writerows(rows)
out=ROOT/"off_guest_witness";anti=ROOT/"anti_rollback"
idx=json.loads((out/"raw/sealed/index.json").read_text())
idx["additional"].extend(json.loads((out/"raw/disaster_recovery/index.json").read_text())["additional"])
rows=idx["cases"]+idx["additional"]
for row in rows:
    raw=json.loads((ROOT/row["raw"]).read_text())
    assert raw["pass"]==row["pass"] and raw["id"]==row["id"] and raw["observed"]==row["observed"]
sys.path.insert(0,str(anti))
from verify_preserved_signatures import main as verify_preserved
dump(anti/"PUBLIC_KEY_REPLAY_RESULTS.json",verify_preserved())
idx["public_key_reread"]="anti_rollback/PUBLIC_KEY_REPLAY_RESULTS.json"
idx["unrepeated_initial_runs"]="Old fingerprints retained; initial raw public keys not retained. Two supplemental matched-protocol cases include new keys."
idx.update({"software_tests":len(rows),"passed":sum(bool(r["pass"]) for r in rows),
            "OFF_GUEST_WITNESS":"UNBOUND","PRODUCTION_TRUST":"UNBOUND","formal_budget":0})
dump(out/"tests.json",idx)
keys=list(rows[0])
table(out/"OFF_GUEST_WITNESS_TESTS.csv",keys,rows)
table(anti/"DUAL_STORE_ROLLBACK_RESULTS.csv",keys,[r for r in rows if r["id"] in (1,5,6,7,14,15,16,"W24")])
timeline=[]
for case in (5,16):
    raw=json.loads((anti/"raw"/("case_%02d.json"%case)).read_text())["evidence"]
    for x in raw["steps"]:
        event=x["event"];seq=None if event in ("NEW_PARENT","DENY") else x["external_sequence"]
        timeline.append(dict(case_id=case,event=event,monotonic_ns=x["monotonic_ns"],reporter_pid=x["process_identity"]["pid"],
                             witnessed_sequence=seq,detail=json.dumps(x["detail"],ensure_ascii=False)))
    db=out/"raw/sealed"/("case_"+str(case))/"service/witness.sqlite"
    with sqlite3.connect(db.resolve().as_uri()+"?mode=ro",uri=True) as c:
        stored=c.execute("select seq,hash,receipt from reservations order by seq").fetchall()
    assert len(stored)==1 and stored[0][0]==1 and stored[0][1]==raw["external_receipts"][0]["current_event_hash"]
    timeline.append(dict(case_id=case,event="EXTERNAL_DB_READBACK",monotonic_ns=time.monotonic_ns(),reporter_pid=__import__("os").getpid(),
                         witnessed_sequence=1,detail=stored[0][1]))
table(anti/"ROLLBACK_TIMELINE.csv",list(timeline[0]),timeline)
parents=["persistent_ledger/transaction.py","observer/protocol.py","observer/service.py","persistent_ledger/raw/sealed/case_36/receipt.json",
         "counter_integration/profile.json","witness/offguest.py","witness/deployment.json"]
inputs=[]
for name in parents:
    path=PARENT/name
    inputs.append(dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),bytes=path.stat().st_size))
dump(out/"consumed_parent_inputs.json",inputs)
