"""Prepare local tables from existing receipts; no fixture/model execution."""
import csv
import hashlib
import json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def store(p,v):
    with p.open("x",encoding="utf8") as f:json.dump(v,f,ensure_ascii=False,indent=2);f.write("\n")
summary=json.loads((R/"persistent_ledger/raw/sealed/index.json").read_text())
summary["earlier_test_development"]={"reference":"persistent_ledger/raw/evidence01/case_19/receipt.json",
  "detail":"Intent path collision hit earlier integrity check; a real RLIMIT_FSIZE/EFBIG injection replaced the setup and passed in evidence02 and final sealed verification."}
store(R/"persistent_ledger/tests.json",summary)
all_rows=[summary["normal_control"]]+summary["cases"]
for name,selected in [("persistent_ledger/BUDGET_RESERVATION_TESTS.csv",all_rows),
                      ("witness/WITNESS_TEST_RESULTS.csv",[r for r in all_rows if r["id"] in (0,20,21,22,23,33,35,36)])]:
    with (R/name).open("x",encoding="utf8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=["id","name","expected","observed","pass","raw"])
        w.writeheader();w.writerows(selected)
inputs=[]
for parent, rel in [
 ("SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29","counter_link/contract.json"),
 ("SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29","counter_link/edge_machine.py"),
 ("SIM-VT-ROBUST-06I_20261124T124347Z_aadca7","off_guest_witness/fixture_ledger.py")]:
    p=R.parent/parent/rel; b=p.read_bytes()
    inputs.append({"parent_version":parent,"path":str(p),"sha256":hashlib.sha256(b).hexdigest(),"bytes":len(b),"purpose":"Read-only transaction semantics and local witness baseline"})
store(R/"persistent_ledger/input_manifest.json",{"inputs":inputs})
