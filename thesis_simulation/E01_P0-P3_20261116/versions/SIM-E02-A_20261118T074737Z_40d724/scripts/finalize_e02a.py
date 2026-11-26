"""Verify the reproducibility receipts and seal the independent release."""
import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import platform
import subprocess

from study import E01, P0, TRIALS, check_root, load, protected_state, save, sha

DATA = Path("datasets/SIM_E02_A")
RESULT = Path("results/SIM_E02_A")
CONFIG = Path("configs/abstract_tactile_v1.json")
REPORT = Path("reports/SIM-E02-A_抽象虚拟触觉与交互状态数据验收报告.md")
PLOTS = Path("figures/SIM_E02_A")


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def stamp(path, root):
    return dict(path=str(path.relative_to(root)) if root in path.parents else str(path), sha256=sha(path))


def references(root, names):
    return [stamp(root/name, root) for name in names]


def source_match(root, expected):
    p = root/expected["path"]
    require(sha(p) == expected["sha256"], "Incorrect declared source hash " + str(p))
    return p


def seal(root):
    check_root(root)
    require(not (root/"SHA256SUMS").exists(), "Release has already been sealed.")
    protected = protected_state()
    require(protected == load(root/"source_snapshot/protection_start.json"), "A protected input changed during this release.")
    capture_time = datetime.now(timezone.utc).isoformat()
    save(root/"source_snapshot/protection_end.json", protected)
    cfg = load(root/CONFIG)
    audit_file = root/RESULT/"interactions/interaction_audit.json"
    audit = load(audit_file)
    checked = load(root/RESULT/"interface_validation.json")
    require(checked["status"] == "PASS" and checked["leakage_case_count"] >= 15, "Interface check requirement")
    observation = load(root/"sim_e02a_observation_manifest.json")
    label_script = root/"scripts/extract_interaction_labels.py"
    figure_script = root/"scripts/rebuild_e02a_figures.py"
    physics_config = E01/"models/SIM_E01/carton_nominal/physics_config.json"
    original_model = E01/load(physics_config)["model"]["model_path"]
    for path in (physics_config, original_model):
        require(path.is_file(), "Missing frozen model dependency")
    label_manifest = dict(
        schema_version=1, scope="simulation-derived physical truth and independent offline research labels",
        processing_script=stamp(label_script, root), physics_configuration=stamp(physics_config, root),
        audit=stamp(audit_file, root), contact_rule=audit["contact_rule"], label_policy=audit["label_policy"],
        trials={})
    for trial in TRIALS:
        merged = audit["trials"][trial]
        label_manifest["trials"][trial] = {
            "inputs": [stamp(E01/p, root) for p in merged["source_sha256"]],
            "outputs": references(root,[DATA/"simulation_ground_truth"/(trial+".jsonl"),
                                       DATA/"research_labels"/(trial+".jsonl"),
                                       RESULT/"interactions"/(trial+"_events.json")]),
            "state_counts": merged["state_counts"], "dense_rows": merged["dense_rows"]}
        require(all(ref["sha256"] == merged["source_sha256"][str(Path(ref["path"]).relative_to(E01))]
                    for ref in label_manifest["trials"][trial]["inputs"]), "Incorrect audited label source")
    save(root/"sim_e02a_label_manifest.json", label_manifest)

    plot_index = load(root/PLOTS/"figure_index.json")
    rebuilt_index = load(root/RESULT/"figure_rebuild/figure_index.json")
    require(plot_index["count"] == rebuilt_index["count"] == 7, "Expected seven unique figures")
    lineage = []
    output_count = 0
    for primary, replica in zip(plot_index["figures"], rebuilt_index["figures"]):
        require(primary["figure_id"] == replica["figure_id"] and primary["sources"] == replica["sources"],
                "Figure rebuild changed logical source inputs")
        trial = primary["trial_id"]
        raw = E01/"datasets/SIM_E01/physics_truth"/trial/"steps.jsonl"
        require(str(raw) in [ref["path"] for ref in primary["sources"]], "Missing physical source lineage")
        require(len(primary["outputs"]) == len(replica["outputs"]) == 2, "Missing figure output format")
        for output, rebuilt in zip(primary["outputs"], replica["outputs"]):
            a = source_match(root, output)
            b = source_match(root, rebuilt)
            require(a.suffix == b.suffix and a.name == b.name and output["sha256"] == rebuilt["sha256"],
                    "Figure regeneration produced different bytes for " + a.name)
            output_count += 1
            for source in primary["sources"]:
                source_match(root, source)
                lineage.append(dict(artifact_id=primary["figure_id"], artifact_path=output["path"],
                                    artifact_sha256=output["sha256"], trial_id=trial,
                                    source_role=" | ".join(source["roles"]), source_path=source["path"],
                                    source_sha256=source["sha256"], figure_script=str(figure_script.relative_to(root)),
                                    abstract_config=str(CONFIG), physics_config=str(physics_config),
                                    physics_source=str(raw), model_file=str(original_model)))
    require(output_count==14, "Expected 14 exact image rebuilds")
    with (root/"sim_e02a_data_lineage.csv").open("x",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(lineage[0]))
        writer.writeheader()
        writer.writerows(lineage)
    save(root/"sim_e02a_figure_manifest.json",
         dict(schema_version=1, scope="simulation-derived and abstract synthetic tactile",
              exact_rebuild_files=output_count, model=stamp(original_model,root), primary=plot_index,
              rebuild_index=stamp(root/RESULT/"figure_rebuild/figure_index.json",root),
              lineage=stamp(root/"sim_e02a_data_lineage.csv",root)))

    require(observation["physical_channel_mapping_valid"] is False and
            observation["real_sensor_calibration_valid"] is False, "Scope flags changed")
    for branch in observation["artifacts"].values():
        for trial_info in branch.values():
            for row in trial_info["files"].values():
                source_match(root,row)
    for report in (root/REPORT,root/"reports/SIM_E02_A/复现与数据接口.md"):
        require(report.is_file() and report.stat().st_size>0,"Report incomplete")
    video_manifest = root/"videos/SIM_E02_A/nominal_01_video_manifest.json"
    video = load(video_manifest)
    require(video["frame_count"] == 308, "Visual preview omits regular source frames")
    for path, digest in video["files"].items():
        source_match(root,dict(path=path,sha256=digest))
    inventory = {
        str(p.relative_to(root)): sha(p) for p in sorted(root.rglob("*"))
        if p.is_file() and not p.is_symlink()
    }
    require(not any(p.is_symlink() for p in root.rglob("*")), "Release contains unmanaged symlink")
    save(root/"sim_e02a_experiment_manifest.json",dict(
        schema_version=1, release_id=root.name, completed_utc=capture_time,
        status="PASS", scope="SIM-E02-A abstract mechanism and interface only",
        calibration_P0_status="BLOCKED", calibration_valid=False, physical_channel_mapping_valid=False,
        independent_objects=1, frozen_trials=list(TRIALS), new_mujoco_steps=0,
        real_hardware_io=False, model_training=False, SIM_E03_started=False,
        frozen_config=stamp(root/CONFIG,root), random_seed=cfg["random_seed"],
        physics_model=stamp(original_model,root), physics_config=stamp(physics_config,root),
        original_release=dict(path=str(E01), protected=protected["e01"]),
        real_calibration_gate=dict(path=str(P0), protected=protected["p0"]),
        protected_inputs_matched=True, output_storage=load(root/"source_snapshot/storage_binding.json"),
        python_version=platform.python_version(), figures=7, exact_figure_rebuilds=output_count,
        evidence=references(root,[REPORT,RESULT/"interface_validation.json",RESULT/"observation_statistics.json",
                                  PLOTS/"figure_index.json", "source_snapshot/protection_start.json",
                                  "source_snapshot/protection_end.json","sim_e02a_observation_manifest.json",
                                  "sim_e02a_label_manifest.json","sim_e02a_figure_manifest.json",
                                  "sim_e02a_data_lineage.csv",video_manifest]),
        files=inventory))
    e = root/"sim_e02a_experiment_manifest.json"
    inventory[e.name]=sha(e)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        f.writelines(f"{digest}  {name}\n" for name,digest in sorted(inventory.items()))
    subprocess.run(["sha256sum","-c","--quiet","SHA256SUMS"],cwd=str(root),check=True)
    print(f"PASS. {len(inventory)} hashes validated; {output_count} figure files independently rebuilt and equal.")


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
