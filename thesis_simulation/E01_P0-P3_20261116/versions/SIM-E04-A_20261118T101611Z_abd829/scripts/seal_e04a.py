"""Verify and seal the scoped SIM-E04-A release, including all figure lineages."""
import argparse
import csv
from pathlib import Path
import subprocess

from study_e04a import F, R, check_root, load, need, now, protected_state, save, sha

EXPERIMENT="sim_e04a_experiment_manifest.json"
FIGURES="sim_e04a_figure_manifest.json"
LINEAGE="sim_e04a_data_lineage.csv"
REPORT_NAMES=(
    "SIM-E04-A_离线夹持决策与质量门控验收报告.md",
    "SIM-E04-A_安全规则与拒识审计.md",
    "SIM-E04-A_下一阶段MuJoCo闭环实验设计.md",
    "SIM_E04_A/复现与接口说明.md",
)
CORE=[
    Path("audit/design_freeze.json"),Path("audit/independent_replay_check.json"),
    Path("audit/replay_repeat_validation.json"),Path("audit/p0_replay_source_manifest.json"),
    *(R/p for p in ("acceptance.json","replay_manifest.json","software_safety_tests.json",
                     "safety_summary.json","event_decision_audit.csv","risk_metrics_by_trial.csv",
                     "short_state_cases.csv","switch_candidates.csv","risk_indications.csv")),
]


def verify(path,hash_value):
    need(path.is_file() and sha(path)==hash_value,"Changed source or output: "+str(path))
    return path


def read_receipts(root):
    design=load(root/"audit/design_freeze.json")
    need(design["before_historical_replay"],"No before-run freeze")
    for path,h in design["files"].items():
        verify(root/path,h)
    source=load(root/"audit/p0_replay_source_manifest.json")
    for path,entry in source["input_sources"].items():
        verify(root/path,entry["sha256"])
    audit=load(root/R/"safety_summary.json")
    need(audit["physical_labels_joined_after_replay_hash_verification"],"Audit order not established")
    for path,h in audit["trace_sources"].items():
        verify(root/path,h)
    for path,h in audit["artifact_sha256"].items():
        verify(root/R/path,h)
    play=load(root/R/"replay_manifest.json")
    need(play["closed_loop_executed"] is play["training_executed"] is play["estimator_inference_executed"] is False,
         "Replay has an unauthorized training, inference or actuation flag")
    need(len(play["outputs"])==33 and play["current_motion_permits"]==0 and
         audit["all_invalid_positive_motion"]==0,
         "Historical advice crossed the motion gate")
    for entry in play["outputs"]:
        verify(root/entry["path"],entry["sha256"])
    tests=load(root/R/"software_safety_tests.json")
    need(len(tests["cases"])==tests["test_count"]==50 and all(item["pass"] and
         item["label"]=="software safety test" for item in tests["cases"]),"Test outcome or scope changed")
    need(any(item.get("motion_permitted") for item in tests["cases"]),
         "Software fixtures missed the permitted motion path")
    replay_check=load(root/"audit/independent_replay_check.json")
    need(replay_check["status"]=="PASS" and replay_check["independent_process_replayed_sequences"]==33,
         "Independent reproduction missing")
    return source,play,audit,tests


def figure_pairs(root,source):
    a=load(root/F/"figure_index.json")
    b=load(root/R/"figure_rebuild/figure_index.json")
    need(a["figure_count"]==b["figure_count"]==8,"Incomplete figure rebuild")
    i0={s["path"]:s for s in load(root/R/"replay_manifest.json")["outputs"]}
    i1={(s["trial_id"],s["condition"]):s for s in source["streams"]}
    lines=[]
    for x,y in zip(a["entries"],b["entries"]):
        need(x["figure_id"]==y["figure_id"] and x["scopes"]==y["scopes"] and x["sources"]==y["sources"],
             "Rebuild changed figure inputs")
        need(len(x["outputs"])==len(y["outputs"])==2,"Missing PNG or PDF")
        for left,right in ((x["numerical"],y["numerical"]),*zip(x["outputs"],y["outputs"])):
            p=verify(root/left["path"],left["sha256"])
            q=verify(root/right["path"],right["sha256"])
            need(p.name==q.name and left["sha256"]==right["sha256"],"Exact figure reconstruction changed "+p.name)
        for src in x["sources"]:
            verify(root/src["path"],src["sha256"])
        for target in x["outputs"]:
            for s in x["scopes"]:
                c,t=s["condition"],s["trial_id"]
                match=i1.get((t,c))
                pub=source["trials"][t] if match else {}
                replay_path=s["replay_path"]
                time=s["source_time_range_s"]
                lines.append(dict(figure_id=x["figure_id"],figure_file=target["path"],figure_sha256=target["sha256"],
                                  numeric_file=x["numerical"]["path"],numeric_sha256=x["numerical"]["sha256"],
                                  evidence_type="recorded_replay" if match else c,
                                  trial_id=t,source_group_id=s["source_group_id"],condition=c,
                                  start_timestamp_sim=time[0] if time else None,end_timestamp_sim=time[-1] if time else None,
                                  estimators=" | ".join(s["estimators"]),fold_id=s.get("fold_id"),
                                  replay_or_fixture_path=replay_path,
                                  replay_or_fixture_sha256=i0[replay_path]["sha256"] if match else sha(root/replay_path),
                                  sealed_estimate_path=match["prediction_path"] if match else None,
                                  sealed_estimate_sha256=match["prediction_sha256"] if match else None,
                                  tactile_observation_path=match["observation_path"] if match else None,
                                  delivery_decision_index=match["clock_path"] if match else None,
                                  public_observation_path=pub.get("camera_model_input"),
                                  public_observation_index=pub.get("regular_slot_index"),
                                  control_config="configs/control_decision_protocol.json",
                                  posthoc_config="configs/posthoc_audit_protocol.json",
                                  plotter="scripts/figures_e04a.py"))
    with (root/LINEAGE).open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(lines[0]))
        w.writeheader()
        w.writerows(lines)
    save(root/FIGURES,dict(schema_version=1,scope="recorded advisory replay, protocol illustration, software-only fixtures",
        figure_count=8,exact_png_pdf_rebuilds=16,exact_numerical_rebuilds=8,
        entries=a["entries"],lineage=LINEAGE,lineage_sha256=sha(root/LINEAGE)))


def seal(root):
    check_root(root)
    need(not (root/"SHA256SUMS").exists(),"Already sealed")
    for p in (*CORE,*(Path("reports")/r for r in REPORT_NAMES)):
        need((root/p).is_file() and (root/p).stat().st_size>0,"Missing result "+str(p))
    start=load(root/"audit/protection_start.json")
    protected=protected_state()
    need(start==protected,"Protected checkpoints, history, production, or calibration hash changed")
    save(root/"audit/protection_end.json",protected)
    source,replay,audit,tests=read_receipts(root)
    figure_pairs(root,source)
    status=load(root/R/"acceptance.json")
    need(status["status"]=="PASS" and status["E04B_started"] is False,"Wrong study acceptance")
    all_paths=sorted(root.rglob("*"))
    need(not any(x.is_symlink() for x in all_paths),"Unexpected shared link in sealer")
    files={str(p.relative_to(root)):sha(p) for p in all_paths if p.is_file()}
    save(root/EXPERIMENT,dict(schema_version=1,release=root.name,completed_utc=now().isoformat(),status=status["status"],
          results=status,real_calibration_P0="BLOCKED",production_sources_unchanged=True,
          targeted_replay_sources=len(source["input_sources"]),source_map_sha256=files[str(CORE[3])],
          reports={r:files[f"reports/{r}"] for r in REPORT_NAMES},
          key_outputs={str(p):files[str(p)] for p in CORE},
          figures={p:files[p] for p in (FIGURES,LINEAGE)},output_files_sha256=files))
    files[EXPERIMENT]=sha(root/EXPERIMENT)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.writelines(f"{digest}  {rel}\n" for rel,digest in sorted(files.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"PASS: {len(files)} archived hashes, 16 exact image rebuilds, 33 exact replay streams.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    seal(p.parse_args().root.resolve(strict=True))
