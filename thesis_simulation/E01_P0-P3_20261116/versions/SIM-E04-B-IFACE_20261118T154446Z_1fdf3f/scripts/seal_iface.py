"""Seal the isolated no-motion bridge preacceptance and its provenance."""
import argparse
import csv
from pathlib import Path
import subprocess

from study_iface import check_root, load, need, now, protection, save, sha

MANIFEST="sim_e04b_iface_manifest.json"
FIGURE_MANIFEST="sim_e04b_iface_figure_manifest.json"
LINEAGE="sim_e04b_iface_data_lineage.csv"
REPLAY=Path("results/archived_replay/replay_summary.json")
TEST=Path("results/software_tests.json")
STATIC=Path("results/mujoco_static_feedback_audit.json")
MODEL=Path("results/model_actuator_audit.json")
REPORTS=tuple("reports/SIM-E04-B-IFACE_"+s+".md" for s in (
    "P0模型与执行器审计","反馈桥接接口验收报告","安全监督与许可审计","后续闭环分阶段执行方案"))
EXTRA_REPORT="reports/SIM-E04-B-IFACE_离线复现与接口说明.md"


def check_hash(path,digest):
    need(path.is_file() and sha(path)==digest,"Source or output digest changed: "+str(path))
    return path


def verify_input_outputs(root):
    frozen=load(root/"audit/design_freeze.json")
    need(frozen["before_full_archived_replay"] is True and
         frozen["actuation_enabled"] is frozen["physics_stepping_enabled"] is False,
         "Invalid freeze or actuation mode")
    for rel,h in frozen["files"].items():
        check_hash(root/rel,h)
    state=load(root/STATIC)
    for p,h in state["historical_input_sha256"].items():
        check_hash(root/p,h)
    check_hash(root/state["state_jsonl"],state["state_jsonl_sha256"])
    model=load(root/MODEL)
    part=(root/model["copied_xml"]).parent
    for rel,h in model["bundle_files"].items():
        check_hash(part/rel,h)
    for p,h in model["source_files_sha256"].items():
        check_hash(root/p,h)
    replay=load(root/REPLAY)
    need(replay["stream_count"]==replay["independent_rebuild_matches"]==33 and
         replay["closed_loop_started"] is replay["hardware_connected"] is False and
         replay["actuator_write_count"]==0 and replay["physics_step_api_called_in_replay"] is False,
         "Incomplete immutable replay or exceeded no-motion envelope")
    for path,h in replay["verified_source_hashes"].items():
        check_hash(root/path,h)
    for item in replay["outputs"]:
        check_hash(root/item["path"],item["sha256"])
        need(item["sha256"]==item["second_replay_sha256"], "Replay repeat digest differs")
    for k in ("event_bridge_audit","m0_contact_loss_events"):
        check_hash(root/REPLAY.parent/(k+".csv"),replay[k+"_sha256"])
    return model,state,replay


def figure_receipts(root,replay,model,state):
    core=load(root/"figures/figure_index.json")
    second=load(root/"results/figure_rebuild/figure_index.json")
    need(core["figure_count"]==second["figure_count"]==7,"Figure set incomplete")
    replay_index={o["path"]:o for o in replay["outputs"]}
    out=[]
    for f,g in zip(core["entries"],second["entries"]):
        need(f["figure_id"]==g["figure_id"] and f["sources"]==g["sources"] and f["scopes"]==g["scopes"],
             "Figure readbacks differ in source")
        need(len(f["outputs"])==len(g["outputs"])==2,"PNG or PDF missing")
        for a,b in ((f["numerical"],g["numerical"]),*zip(f["outputs"],g["outputs"])):
            x,y=check_hash(root/a["path"],a["sha256"]),check_hash(root/b["path"],b["sha256"])
            need(x.name==y.name and a["sha256"]==b["sha256"],"Figures or numbers are not byte reproducible")
        for d in f["sources"]:
            check_hash(root/d["path"],d["sha256"])
        scopes=f["scopes"] or [dict(scope="implemented_architecture",source_file=None)]
        for sample in f["outputs"]:
            for c in scopes:
                m=replay_index.get(c.get("source_file"),{})
                span=c.get("range_s")
                for src in f["sources"]:
                    out.append(dict(
                        figure_id=f["figure_id"],artifact=sample["path"],artifact_sha256=sample["sha256"],
                        evidence_type=c["scope"],trial_id=c.get("trial_id"),source_group_id=c.get("source_group_id"),
                        estimator=c.get("estimator"),condition=c.get("condition"),fold_id=c.get("fold_id"),
                        start_timestamp_sim=span[0] if span else None,end_timestamp_sim=span[-1] if span else None,
                        replay_or_fixture=c.get("source_file"),
                        e04a_advice_path=m.get("e04a_advice_path"),e04a_advice_sha256=m.get("e04a_advice_sha256"),
                        estimator_inference_source=m.get("e03a_prediction_path"),estimate_sha256=m.get("e03a_prediction_sha256"),
                        static_feedback=state["state_jsonl"] if m else None,
                        static_feedback_sha256=state["state_jsonl_sha256"] if m else None,
                        model_bundle_sha256=model["bundle_sha256"],
                        numeric_source=f["numerical"]["path"],numeric_sha256=f["numerical"]["sha256"],
                        source=src["path"],source_sha256=src["sha256"],role=" | ".join(src["roles"]),
                        freeze="audit/design_freeze.json",script="scripts/figures_iface.py"))
    with (root/LINEAGE).open("x",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    save(root/FIGURE_MANIFEST,dict(schema_version=1,figures=core["entries"],plot_count=7,
        exact_png_pdf_rebuilds=14,exact_numerical_rebuilds=7,data_lineage=LINEAGE,
        data_lineage_sha256=sha(root/LINEAGE)))


def seal(root):
    check_root(root)
    need(not (root/"SHA256SUMS").exists(),"Release already sealed")
    for name in (*REPORTS,EXTRA_REPORT):
        need((root/name).is_file() and (root/name).stat().st_size>0,"Missing required report "+name)
    a=load(root/"audit/protection_start.json")
    b=protection()
    need(a==b,"Archived sources or original production changed")
    save(root/"audit/protection_end.json",b)
    model,static,replay=verify_input_outputs(root)
    figure_receipts(root,replay,model,static)
    v=load(root/"results/acceptance.json")
    need(v["status"]=="PASS" and v["bridge_interface"]=="BRIDGE_INTERFACE_PASS" and v["physical_closed_loop"]=="HOLD",
         "Bridge acceptance and physical execution status conflated")
    paths=sorted(root.rglob("*"))
    need(not any(p.is_symlink() or (p.is_file() and p.stat().st_nlink!=1) for p in paths),
         "Linked file in isolation boundary")
    files={str(p.relative_to(root)):sha(p) for p in paths if p.is_file()}
    save(root/MANIFEST,dict(status="PASS",release=root.name,completed_utc=now().isoformat(),
        scope=v,model_bundle_sha256=model["bundle_sha256"],runtime="local MuJoCo static forward only",
        prior_protection_equal=True,prior_protected_file_count=len(a["selected_archive_files"]),
        real_calibration_P0="BLOCKED",formal_C0_C4="HOLD",replay_manifest=str(REPLAY),
        figure_manifest=FIGURE_MANIFEST,data_lineage=LINEAGE,reports={n:files[n] for n in (*REPORTS,EXTRA_REPORT)},
        files=files))
    files[MANIFEST]=sha(root/MANIFEST)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.writelines(f"{h}  {p}\n" for p,h in sorted(files.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"BRIDGE_INTERFACE_PASS; PHYSICAL_CLOSED_LOOP=HOLD. Verified {len(files)} hashes and 14 figure rebuilds.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    seal(p.parse_args().root.resolve(strict=True))
