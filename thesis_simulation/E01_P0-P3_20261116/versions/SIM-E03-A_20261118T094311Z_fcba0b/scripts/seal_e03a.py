"""Verify provenance, figures and calibrated-scope boundaries before sealing the release."""
import argparse
import csv
from pathlib import Path
import subprocess

from study import check_root, load, now, require, save, sha, targeted_protection

REPORTS=(
    "SIM-E03-A_实验协议与分组划分.md",
    "SIM-E03-A_因果接触状态估计原型验收报告.md",
    "SIM-E03-A_误判与事件延迟分析.md",
    "SIM-E03-A_复现说明.md",
)
FIGURE_MANIFEST="sim_e03a_figure_manifest.json"
LINEAGE="sim_e03a_figure_lineage.csv"
EXPERIMENT="sim_e03a_experiment_manifest.json"
CORE=(
    "audit/design_freeze.json","audit/p0_p1_data_audit.json","audit/p0_source_manifest.json",
    "audit/model_causality.json","audit/training_receipt_validation.json",
    "audit/reproduction_check/replay_verification.json",
    "configs/split_manifest.json","configs/feature_schema.json","configs/label_schema.json",
    "environment/runtime.json","results/training_manifest.json","results/prediction_manifest.json",
    "results/evaluation_summary.json","results/event_results.csv","results/failure_cases.csv","results/acceptance.json",
)


def ref_check(root,entry):
    p=root/entry["path"]
    require(sha(p)==entry["sha256"],"Digest mismatch: "+str(p))
    return p


def resumed_sources(root):
    p=load(root/"audit/p0_source_manifest.json")
    files=p["checked_files"]
    for f in files.values():
        ref_check(root,f)
    return p


def origins_for_figures(root,primary,source_info,split):
    group_lookup=split["trial_to_source_group"]
    source_paths=source_info["checked_files"]
    rows=[]
    for figure in primary["entries"]:
        for s in figure["scopes"]:
            trial,fold,condition=s["trial_id"],s["fold_id"],s["condition"]
            raw=source_info["trial_sources"][trial]
            streams=raw["tactile"][condition]
            obs=streams["delivered_packets"]
            lbl=raw["labels"]
            prediction=Path("predictions")/fold/condition/(trial+".jsonl")
            predicted=(root/prediction).is_file()
            row=dict(figure_id=figure["figure_id"],condition=condition,fold_id=fold,trial_id=trial,
                     source_group_id=group_lookup[trial],role=s.get("role","test"),
                     methods=" | ".join(s.get("methods",[])),numerical_source=figure["numeric"]["path"],
                     prediction_file=str(prediction) if predicted and s.get("role","test")=="test" else "",
                     model_directory=f"models/{fold}" if s.get("role","test")=="test" else "",
                     tactile_packets=obs,tactile_packets_sha256=source_paths[obs]["sha256"],
                     tactile_attempts=streams["attempt_clock"],
                     tactile_attempts_sha256=source_paths[streams["attempt_clock"]]["sha256"],
                     independent_labels=lbl,labels_sha256=source_paths[lbl]["sha256"],
                     public_robot_observation=raw["robot_state"] if "robot_diagnostic" in s.get("methods",[]) else "",
                     event_rules="configs/event_evaluation.json",selection_config="configs/training_protocol.json",
                     figure_script="scripts/figures_e03a.py")
            if row["prediction_file"]:
                row["prediction_sha256"]=sha(root/row["prediction_file"])
            else:
                row["prediction_sha256"]=""
            rows.append(row)
    require(rows,"No figure origins")
    return rows


def figure_protection(root,source_info):
    primary=load(root/"figures/figure_index.json")
    replica=load(root/"results/figure_rebuild/figure_index.json")
    require(len(primary["entries"])==len(replica["entries"])==7,"Missing figure pair")
    for a,b in zip(primary["entries"],replica["entries"]):
        require(a["figure_id"]==b["figure_id"] and a["sources"]==b["sources"] and a["scopes"]==b["scopes"],
                "Different plotting data or scope")
        for x,y in [(a["numeric"],b["numeric"]),*zip(a["outputs"],b["outputs"])]:
            r,s=ref_check(root,x),ref_check(root,y)
            require(r.name==s.name and x["sha256"]==y["sha256"],"Independent figure rebuild mismatch")
        for ref in a["sources"]:
            ref_check(root,ref)
    split=load(root/"configs/split_manifest.json")
    rows=origins_for_figures(root,primary,source_info,split)
    with (root/LINEAGE).open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    save(root/FIGURE_MANIFEST,dict(schema_version=1,pairs=7,exact_pdf_png_rebuild_count=14,exact_numeric_rebuild_count=7,
         indexes=primary,scope="preserved actual held-out inference",lineage_csv=LINEAGE,lineage_sha256=sha(root/LINEAGE)))


def seal(root):
    check_root(root)
    require(not (root/"SHA256SUMS").exists(),"Release already sealed")
    for name in CORE+tuple("reports/"+p for p in REPORTS):
        require((root/name).is_file() and (root/name).stat().st_size>0,"Missing artifact "+name)
    before=load(root/"audit/protected_inputs_start.json")
    end=targeted_protection()
    require(before==end,"Protected predecessor or production state changed")
    save(root/"audit/protected_inputs_end.json",end)
    config=load(root/"audit/design_freeze.json")
    require(config["before_training"] is True,"Unfrozen training")
    for path,digest in config["files"].items():
        ref_check(root,dict(path=path,sha256=digest))
    source=resumed_sources(root)
    figure_protection(root,source)
    outcome=load(root/"results/acceptance.json")
    m=sorted(root.rglob("*"))
    require(not any(p.is_symlink() for p in m),"Unmanaged symlink in release")
    files={str(p.relative_to(root)):sha(p) for p in m if p.is_file()}
    save(root/EXPERIMENT,dict(schema_version=1,release=root.name,completed_utc=now().isoformat(),
        accepted=outcome,status=outcome["status"],protected_history="targeted SHA256 verified before and after",
        targeted_source_file_count=len(source["checked_files"]),
        receipts={name:files[name] for name in CORE},
        reports={name:files["reports/"+name] for name in REPORTS},
        figures={name:files[name] for name in (FIGURE_MANIFEST,LINEAGE)},all_outputs_sha256=files))
    files[EXPERIMENT]=sha(root/EXPERIMENT)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.writelines(f"{d}  {p}\n" for p,d in sorted(files.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"{outcome['status']}: {len(files)} archived SHA256 entries validated; 14 figures and 7 numerical sources match.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
