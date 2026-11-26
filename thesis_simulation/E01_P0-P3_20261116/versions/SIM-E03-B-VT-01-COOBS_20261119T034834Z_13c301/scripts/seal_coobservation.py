"""Seal the supplemental research release and verify archived source protection."""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path

from screen_contact import BASELINE, check, dump, load, mount, sha


def seal(root):
    check(mount(root)==load(root/"audit/storage.json"),"SSD identity changed")
    snapshot=load(root/"audit/baseline_manifest_snapshot.json")
    check(all(sha(BASELINE/name)==value for name,value in snapshot.items()),"Archived release manifest changed")
    decision=load(root/"results/coobservation_status.json")
    a=load(root/"results/archived_screen_summary.json")
    reference=load(root/"audit/archived_baseline_reverification.json")
    check(reference["decision_count_checked"]==28146, "Archive replay was not checked")
    check(sum(1 for _ in csv.DictReader((root/"audit/archived_contact_misses_82.csv").open()))==82, "Missing preserved misses")
    check(a["new_mj_steps"]==0, "Archive screen overran the zero-step guard")
    for path in ("reports/SIM-E03-B-VT-01_接触期当前视触觉补证报告.md","evidence_ledger.csv",
                 "audit/decision_log.jsonl","audit/carton_motion_admission.json"):
        check((root/path).is_file(),"Missing release artifact "+path)
    paths=sorted(p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file())
    check(not any((root/p).is_symlink() for p in paths),"Release should not contain symlinks")
    hashes={path:sha(root/path) for path in paths}
    dump(root/"experiment_manifest.json",{
        "task":"SIM-E03-B-VT-01 contact current visual observation supplement",
        "sealed_utc":datetime.now(timezone.utc).isoformat(),
        "original_release_manifest_hashes_rechecked":snapshot,
        "baseline_release":str(BASELINE),"formal_m0_m6":"HOLD",
        "hardware_connected":False,"training_started":False,
        "decision":decision,"evidence_ledger":"evidence_ledger.csv","decision_log":"audit/decision_log.jsonl",
        "files_sha256":hashes})
    hashes["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as fd:
        for path in sorted(hashes):
            fd.write(hashes[path]+"  "+path+"\n")
    print("Sealed",len(hashes),"files")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    seal(cli.parse_args().root)
