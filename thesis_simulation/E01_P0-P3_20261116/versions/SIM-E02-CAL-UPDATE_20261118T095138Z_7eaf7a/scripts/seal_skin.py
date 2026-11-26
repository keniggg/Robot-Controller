"""Bind the vendor, SDK, bench plan and synthetic verification evidence."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
from pathlib import Path
import subprocess

from skin_study import P0, check_root, load, protection, require, save, sha

REPORTS=("厂家证据更新报告.md","SDK与上位机处理链只读分析.md",
         "电子皮肤台架整面与局部点按标定SOP.md","电子皮肤缺失参数与最小补证清单.md")
LINEAGE="skin_calibration_data_lineage.csv"
MANIFEST="skin_calibration_experiment_manifest.json"


def verify_hashed(p,h):
    require(p.is_file() and sha(p)==h,"Source hash mismatch: "+str(p))


def verify_setup(root):
    plan=root/"templates/trial_plan.csv"
    protocol=load(root/"configs/offline_evaluation_protocol.json")
    verify_hashed(root/protocol["standalone_analyzer"],protocol["analyzer_sha256"])
    verify_hashed(plan,protocol["trial_plan_sha256"])
    with plan.open(encoding="utf-8",newline="") as f:
        data=list(csv.DictReader(f))
    count=Counter(r["geometry"] for r in data)
    cells=Counter((r["side"],r["geometry"],r["site"],r["load_id"]) for r in data)
    require(count=={"whole":70,"point":120} and min(cells.values())==max(cells.values())==5,
            "Wrong fixture scope or repeat count")
    require(len({r["trial_id"] for r in data})==190 and
            all((r["side"],r["manufacturer_sample"]) in (("left","sample_1"),("right","sample_2")) for r in data),
            "Duplicated trial or inconsistent vendor side")
    cap=root/"tests/synthetic_demo/capture/capture_manifest.json"
    analysis=root/"tests/synthetic_demo/analysis/calibration_metrics.json"
    x=load(cap)
    result=load(analysis)
    require(x["scope"]=="synthetic_test" and not x["hardware_opened_by_recorder"] and
            result["source_scope"]=="synthetic_test" and not result["hardware_validated_by_analysis"]
            and not result["hardware_io"], "Synthetic receipt mis-scoped")
    verify_hashed(cap,result["source_capture_manifest_sha256"])
    verify_hashed(plan,result["source_trial_plan_sha256"])
    for name,digest in x["files"].items():
        verify_hashed(cap.parent/name,digest)
    log=root/"logs/test_cwd/review_cwd/verify.log"
    require(log.read_text(encoding="utf-8").startswith("PASS synthetic only"),"No verified synthetic check")
    return dict(planned_whole=count["whole"],planned_point=count["point"],executed_hardware_trials=0,
                synthetic_counts=x["counts"],synthetic_fixtures=7,synthetic_receipt=str(analysis.relative_to(root)),
                synthetic_only=True)


def sdk_evidence(root):
    audit=load(root/"audit/p1_sdk_source_audit.json")
    for path,entry in audit["files"].items():
        verify_hashed(Path(path),entry["sha256"])
    ui=audit["ui"]
    verify_hashed(Path(ui["archive_path"]),ui["archive_sha256"])
    history=audit["archived_device_and_sum_replay"]
    verify_hashed(Path(history["register_source"]),history["register_source_sha256"])
    return audit


def lineage(root,sdk,receipt):
    out=[]
    def add(artifact,source,h,role):
        out.append(dict(artifact=artifact,source=str(source),source_sha256=h,evidence_role=role))
    v=root/"audit/vendor_evidence.json"
    evidence=load(v)
    verify_hashed(root/evidence["source"],evidence["source_sha256"])
    add("reports/"+REPORTS[0],evidence["source"],evidence["source_sha256"],"manufacturer evidence relayed by user")
    add("reports/"+REPORTS[0],"audit/vendor_evidence.json",sha(v),"indexed statements and scope")
    for path,item in sdk["files"].items():
        add("reports/"+REPORTS[1],path,item["sha256"],item["role"])
    ui=sdk["ui"]
    add("reports/"+REPORTS[1],ui["archive_path"],ui["archive_sha256"],"static installed app archive")
    for path,item in ui["members"].items():
        add("reports/"+REPORTS[1],ui["archive_path"]+"!/"+path,item["sha256"],"read-only installed app member")
    for rel in ("templates/trial_plan.csv","configs/offline_evaluation_protocol.json","scripts/record_calibration.py",
                "scripts/plan_calibration.py","scripts/evaluate_calibration.py","audit/vendor_evidence.json",
                "audit/p1_sdk_source_audit.json"):
        for report in REPORTS[2:]:
            add("reports/"+report,rel,sha(root/rel),"planned bench test sources")
    cap="tests/synthetic_demo/capture/capture_manifest.json"
    for rel in (cap,"scripts/record_calibration.py","scripts/evaluate_calibration.py",
                "scripts/synthetic_calibration_fixture.py","templates/trial_plan.csv",
                "configs/offline_evaluation_protocol.json"):
        add(receipt["synthetic_receipt"],rel,sha(root/rel),"synthetic software check only")
    with (root/LINEAGE).open("x",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(out[0]))
        writer.writeheader()
        writer.writerows(out)


def seal(root):
    check_root(root)
    require(not (root/"SHA256SUMS").exists(),"Already sealed")
    for name in REPORTS:
        require((root/"reports"/name).is_file(),"Missing deliverable "+name)
    guarded=protection()
    require(guarded==load(root/"audit/protection_start.json"),"A protected file changed")
    save(root/"audit/protection_end.json",guarded)
    setup=verify_setup(root)
    sdk=sdk_evidence(root)
    lineage(root,sdk,setup)
    material=sorted(root.rglob("*"))
    require(not any(p.is_symlink() for p in material),"Unexpected shared link")
    files={str(p.relative_to(root)):sha(p) for p in material if p.is_file()}
    result=dict(status="PASS",scope="manufacturer evidence, software audit, bench preparation and synthetic software test",
                completed_utc=datetime.now(timezone.utc).isoformat(),real_device_calibration="BLOCKED",
                archived_P0=str(P0),actual_hardware_connected=False,actual_load_test_executed=False,
                actual_new_simulation_steps=0,SIM_E03_A_plan_changed=False,setup=setup,
                reports={name:files["reports/"+name] for name in REPORTS},data_lineage=LINEAGE,
                sdk_audit_record="audit/p1_sdk_source_audit.json",protected_sources_match=True,files=files)
    save(root/MANIFEST,result)
    files[MANIFEST]=sha(root/MANIFEST)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.writelines(f"{h}  {name}\n" for name,h in sorted(files.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"PASS evidence/preparation only, {len(files)} hashes verified, real device calibration remains BLOCKED.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
