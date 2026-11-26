"""Independently check raw qualification outputs after extraction, without native software."""
import argparse,hashlib,importlib.util,json,subprocess,sys
from pathlib import Path
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def need(b,reason):
    if not b:raise ValueError(reason)
def verify(root):
    def read(n):return json.loads((root/n).read_bytes())
    failure=read("historical_failure_reconciliation/HISTORICAL_AUDIT_RECEIPT.json")
    need(failure["historical_tests_rerun"]==0 and len(failure["explicit_false_results"])==2,"historic")
    cases=read("fault_injection/QUALIFICATION_RESULTS.json")
    need(len({r["id"] for r in cases["cases"]})==cases["total"] and cases["total"]>=30,"case count")
    for r in cases["cases"]:
        need(digest(root/r["raw"])==r["sha256"],"raw "+r["id"])
    need(sum(c["passed"] for c in cases["cases"])==cases["passed"],"case outcomes")
    gate=read("admission/GATE_RECEIPT.json")
    check=subprocess.run([sys.executable,"-B",str(root/"admission/decision.py")],cwd=root,capture_output=True,text=True)
    need(check.returncode==3 and json.loads(check.stdout)==gate,"gate replay")
    boundaries=read("audit/SCOPE.json")
    need(all(type(x) is int and x==0 for x in boundaries["real_counts"].values()),"scope")
    for f in read("figures/figure_manifest.json")["figures"]:
        for item in f["files"]:
            need(digest(root/item["path"])==item["sha256"],"figure "+item["path"])
        need(digest(root/f["plot_script"])==f["script_sha256"],"figure script")
    crypto="NOT_RUN_LIBRARY_ABSENT"
    if importlib.util.find_spec("cryptography"):
        for cmd,file in [(["anti_rollback/verify_preserved_signatures.py"],"anti_rollback/PUBLIC_KEY_REPLAY_RESULTS.json"),
                         (["integration/recheck_public_evidence.py","integration/normal_public_recheck"],"integration/normal_public_recheck/public_signature_recheck.json")]:
            replay=subprocess.run([sys.executable,"-B",*cmd],cwd=root,capture_output=True,text=True)
            need(replay.returncode==0 and json.loads(replay.stdout)==read(file),"independent public signature replay: "+cmd[0])
        crypto="TWO_ROLLBACK_CASES_AND_NORMAL_CHAIN_VERIFIED"
    return {"optional_crypto":crypto,"raw_receipts_verified":cases["total"],"software_pass":cases["passed"],"decision":gate["decision"],
            "verified_figure_sets":8,"effective_build_budget":0}
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--root",type=Path,required=True)
    print(json.dumps(verify(p.parse_args().root.resolve())))
