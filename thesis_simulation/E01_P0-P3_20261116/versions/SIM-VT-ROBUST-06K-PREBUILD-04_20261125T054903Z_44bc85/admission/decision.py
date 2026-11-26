"""Portable read-only reviewer. Sealed stage has no grant path."""
from pathlib import Path
import hashlib,json,subprocess,sys
ROOT=Path(__file__).resolve().parents[1]
def read(n):return json.loads((ROOT/n).read_bytes())
def need(ok,r):
    if not ok:raise ValueError(r)
def check():
    faults=read("fault_injection/QUALIFICATION_RESULTS.json")
    for case in faults["cases"]:
        p=(ROOT/case["raw"]).resolve()
        need(ROOT in p.parents and hashlib.sha256(p.read_bytes()).hexdigest()==case["sha256"],"FAULT_RECEIPT_IDENTITY")
    need(len(faults["cases"])>=30,"INCOMPLETE_TEST_RUN")
    b=read("trust_domains/current_binding_review.json")
    peer=read("admission/MATRIX.json")
    need(b["formal_review"]["review_status"]=="NOT_FOUND" and b["production_trust"]=="UNBOUND" and b["off_guest_witness"]=="UNBOUND","EXTERNAL_STATUS_CHANGED")
    need(len(peer["rows"])==12 and len({r["name"] for r in peer["rows"]})==12,"INCOMPLETE_MATRIX")
    lock=subprocess.run([sys.executable,"-B",str(ROOT/"admission/execution_lock.py")],capture_output=True,text=True)
    rec=json.loads(lock.stdout)
    need(lock.returncode==77 and rec["decision"]=="DENY" and rec["effective_build_budget"]==0,"EXECUTION_LOCK")
    return dict(decision="BUILD_BLOCKED_NO_APPROVAL",review_status="NOT_FOUND",production_trust="UNBOUND",
       off_guest_witness="UNBOUND",effective_build_budget=0,actual_formal_authorizations=0,M0_M6="HOLD",
       passed_software_cases=faults["passed"],total_software_cases=faults["total"],execution="DENY",legacy_lock_exit=77)
if __name__=="__main__":
    try:result=check()
    except Exception as exc:
        result=dict(decision="BUILD_BLOCKED_EVIDENCE_ERROR",reason=str(exc),execution="DENY",effective_build_budget=0)
    print(json.dumps(result,ensure_ascii=False));raise SystemExit(3 if result["decision"]=="BUILD_BLOCKED_NO_APPROVAL" else 4)
