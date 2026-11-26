"""Build file-level and figure lineage and close the immutable VT-01 release."""
import argparse
from pathlib import Path
from time import time

from study_vt import csv_rows, dump, protected, read, read_rows, require, sha, storage

REQUIRED_REPORTS = (
    "P0_现有视触觉数据覆盖审计.md",
    "SIM-E03-B-VT-01_视触觉同步数据验收报告.md",
    "SIM-E03-B-VT-01_视觉与触觉质量指标定义.md",
    "SIM-E03-B-VT-01_腕部相机可观测性分析.md",
    "SIM-E03-B-VT-01_正式M0-M6数据准入评估.md",
    "P3_原入口及补充试次准入核验.md",
    "复现说明.md",
)


def item_paths(root):
    return sorted(p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file())


def seal(root):
    start=time()
    require(storage(root) == read(root/"audit/storage.json"),"SSD mount identity changed")
    require(protected() == read(root/"audit/protection_start.json"),"Prior sealed manifests or tracked production files changed")
    for name in REQUIRED_REPORTS:
        require((root/"reports"/name).stat().st_size > 100,"Some reports missing")
    figures=read(root/"figure_manifest.json")
    require(len(figures["figures"]) == 7,"The release requires seven complete figures")
    for f in figures["figures"]:
        require(len(f["artifacts"]) == 2,"PNG/PDF pairing incomplete")
        for forward in f["dependencies"]+f["artifacts"]:
            require(sha(root/forward["path"]) == forward["sha256"],"Figure data or asset changed")
    raw=read(root/"audit/paired_input_inventory.json")
    release_raw={r["copy"]:r for r in raw["copied_payloads"]}
    media={r["copy"]:r for r in figures["copied_media"]}
    groups={r["name"]:r for r in read(root/"results/pair_summary.json")}
    sources={}
    for r in groups.values():
        sources.setdefault(r["source_id"],r)
    visual_index=[]
    for r in groups.values():
        for v in read_rows(root/r["observation_path"]/"visual_events.jsonl"):
            visual_index.append({
                "sequence":r["name"],"source_id":r["source_id"],"source_group":r["source_group"],
                "condition":r["condition"],"frame_id":v["frame_id"],"source_step":v["source_step"],
                "source_time_s":v["source_time_s"],"delivery_time_s":v["delivery_time_s"],
                "rgb_asset":v["rgb"],"depth_asset":v["depth"],
                "prediction_mask_asset":v["prediction_mask"],
                "rgb_original":release_raw[v["rgb"]]["path"],"depth_original":release_raw[v["depth"]]["path"],
            })
    csv_rows(root/"datasets/visual_asset_index.csv",visual_index)
    figure_nodes={a["path"]:f for f in figures["figures"] for a in f["artifacts"]}
    figure_nodes.update({row["path"]:f for f in figures["figures"] for row in f["dependencies"]
                         if row["path"].startswith("figures/numeric/")})
    paths=item_paths(root)
    require(not any((root/leaf).is_symlink() for leaf in paths),"Release contains unresolved asset aliases")
    hashes={p:sha(root/p) for p in paths}
    configs={"pair":"configs/diagnostic_protocol.json","p3":"configs/p3_trial_gates.json"}
    lines=[]
    for p,h in hashes.items():
        branch=replaced=upstream=""
        script="document or recorded evidence"
        config=""
        sourceset=""
        if p in release_raw:
            inp=release_raw[p]
            require(inp["sha256"] == h,"Raw copied payload fails read-back")
            replaced=inp["path"]
            upstream=inp["sha256"]
            script="scripts/build_pairs.py (byte copy)"
            config=configs["pair"]
            sourceset="datasets/visual_asset_index.csv"
        elif p in media:
            inp=media[p]
            require(inp["sha256"] == h,"Copied media fails read-back")
            if str(root) in inp["path"]:
                rel=Path(inp["path"]).relative_to(root).as_posix()
                replaced=release_raw[rel]["path"]
            else:
                replaced=inp["path"]
            upstream=inp["sha256"]
            script="scripts/figures_vt.py (byte copy)"
            config=configs["pair"]
        elif p in figure_nodes:
            f=figure_nodes[p]
            replaced=" | ".join(x["path"] for x in f["dependencies"] if x["path"] != p)
            script="scripts/figures_vt.py"
            config=configs["pair"]
            sourceset="figure_manifest.json#"+f["id"]
        elif p.startswith("datasets/observations/"):
            e=groups[p.split("/")[2]]
            branch=e["name"]
            sourceset=e["source_group"]
            replaced="audit/paired_input_inventory.json | audit/frozen_observation_provenance.json"
            script="scripts/build_pairs.py"
            config=configs["pair"]
        elif p.startswith(("datasets/public_physics/","datasets/supervision/per_source/")):
            key=p.split("/")[2] if "/per_source/" in p else Path(p).stem
            e=sources[key] if key in sources else sources[p.split("/")[3]]
            branch=e["source_id"]
            sourceset=e["source_group"]
            replaced="audit/paired_input_inventory.json | audit/frozen_observation_provenance.json"
            script="scripts/build_pairs.py"
            config=configs["pair"]
        elif "historical" in p and not p.endswith(".py"):
            replaced="audit/historical_source_inventory.json"
            script="scripts/audit_vt_history.py"
        elif "r27_wrist_camera" in p or "wrist_camera_comparison" in p:
            replaced="results/r27_wrist_camera_summary.json"
            script="scripts/audit_vt01_r27_camera.py" if "r27_" in p else "scripts/compare_wrist_camera_geometry.py"
        elif p.startswith(("audit/p3_","results/p3_")):
            replaced="results/p3_admission.json"
            script="scripts/check_p3_admission.py"
            config=configs["p3"]
        elif p == "results/aggregate_coverage.json":
            replaced="datasets/source_group_registry.csv | results/pair_summary.json"
            script="scripts/verify_vt.py"
            config=configs["pair"]
        elif p.startswith("results/p5_"):
            replaced="results/pair_summary.json"
            script="scripts/p5_phase_table.py"
            config=configs["pair"]
        elif p.startswith("datasets/") or p.startswith("results/"):
            replaced="audit/paired_input_inventory.json"
            script="scripts/build_pairs.py"
            config=configs["pair"]
        # Preserve the source group on derived tables. Their raw-input digests
        # and trial settings are recorded by the named independent inventories.
        lines.append({"artifact":p,"sha256":h,"source_locator":replaced,
                      "source_sha256":upstream,"script":script,"configuration":config,
                      "stream_or_physical_source":branch,"group_or_detailed_index":sourceset})
    csv_rows(root/"data_lineage.csv",lines)
    hashes["data_lineage.csv"]=sha(root/"data_lineage.csv")
    dump(root/"experiment_manifest.json",{
        "task":"SIM-E03-B-VT-01","scope":"archival asynchronous sensor study",
        "status":"DATASET_PARTIAL","new_physical_trials":0,"new_physical_steps":0,
        "historical_trial_records":17,"nominal_carton_groups":11,"processed_streams":41,
        "decisions_independently_checked":sum(v["decisions_checked"] for v in
                  read(root/"results/aggregate_coverage.json")["verification"].values()),
        "native_live_yolo_completion_known":False,
        "confirmations":{"real_hardware_used":False,"training":False,"stop_hold_repeated":False,
            "model_or_prior_results_modified":False,"production_read_only":True,
            "historical_simulation_role":"actual archived MuJoCo clock and camera rasters",
            "supervision_excluded_from_runtime_observations":True,"formal_data_split":"HOLD"},
        "primary_reports":["reports/"+r for r in REQUIRED_REPORTS],
        "input_provenance":["audit/frozen_observation_provenance.json","audit/paired_input_inventory.json",
                            "audit/historical_source_inventory.json","results/p3_admission.json"],
        "artifact_sha256":hashes})
    hashes["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as handle:
        for path in sorted(hashes):
            handle.write(f"{hashes[path]}  {path}\n")
    print(f"Sealed {len(hashes)} file digests in {time()-start:.2f} s")


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    seal(parser.parse_args().root)
