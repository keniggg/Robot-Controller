"""Verify SSD research evidence and seal it without modifying the guarded inputs."""
import argparse
import csv
import datetime
from pathlib import Path
import subprocess

from grip_release import CONFIG, ORDER, checked, dump, load, protection, require, sha, stored


def verify_ref(root, item):
    path = root / item["path"]
    checked(path, item["sha256"])
    return path


def make_lineage(root):
    figures = load(root / "figures/manifest.json")
    screenshots = load(root / "screenshots/manifest.json")
    source = root / "source/execution_manifest.json"
    config = root / CONFIG
    rows = []
    for item in figures["figures"]:
        numeric = item["numeric_source"]
        common = [numeric, item["evaluator"], item["protocol"], item["execution_source"], *item["inputs"]]
        for entry in [*common, item["plotter"], *item["outputs"].values()]:
            verify_ref(root, entry)
        for trial_id, identity in item["trial_sources"].items():
            for kind, artifact in {**item["outputs"], "numeric_source": numeric}.items():
                for upstream in common:
                    rows.append({
                        "kind": "figure_" + kind, "id": item["figure_id"], "trial": trial_id,
                        "artifact": artifact["path"], "artifact_sha256": artifact["sha256"],
                        "raw_source": upstream["path"], "raw_sha256": upstream["sha256"],
                        "processed_by": item["plotter"]["path"], "processor_sha256": item["plotter"]["sha256"],
                        "source_step_from": identity["step_range"][0], "source_step_to": identity["step_range"][-1],
                        "time_s_from": identity["time_range_s"][0], "time_s_to": identity["time_range_s"][-1],
                        "model_sha256": identity["model_sha256"], "run_id": identity["run_id"],
                    })
    require(screenshots["physics_steps_during_render"] == 0, "Screenshot program advanced dynamics")
    for item in screenshots["images"]:
        out = item["output"]
        script = item["processing_script"]
        for key in ("model", "source_scene", "protocol", "execution_source", "evaluation_receipt",
                    "processing_script", "source_trajectory", "output"):
            verify_ref(root, item[key])
        require(item["forward_state_invariant"], "Offline display changed integration state")
        for key in ("source_trajectory", "source_scene", "model", "evaluation_receipt"):
            dep = item[key]
            rows.append({
                "kind": "external_display", "id": item["phase_marker"], "trial": item["trial_id"],
                "artifact": out["path"], "artifact_sha256": out["sha256"], "raw_source": dep["path"],
                "raw_sha256": dep["sha256"], "processed_by": script["path"], "processor_sha256": script["sha256"],
                "source_step_from": item["source_step"], "source_step_to": item["source_step"],
                "time_s_from": item["source_time_s"], "time_s_to": item["source_time_s"],
                "model_sha256": item["model"]["sha256"], "run_id": item["source_run_id"],
            })
    with (root / "sim_e04b_grip01_data_lineage.csv").open("x", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=[*rows[0], "execution_manifest_sha256", "protocol_sha256"])
        writer.writeheader()
        values = {"execution_manifest_sha256": sha(source), "protocol_sha256": sha(config)}
        writer.writerows({**row, **values} for row in rows)
    return len(figures["figures"]), len(screenshots["images"]), len(rows)


def verify_original_and_trials(root, acceptance):
    for relative, digest in load(root / "source/execution_manifest.json")["configuration_hashes"].items():
        checked(root / relative, digest)
    for absolute, digest in load(root / "source/execution_manifest.json")["canonical_source_sha256"].items():
        checked(absolute, digest)
    for item in load(root / "source/original_inputs.json")["inputs"].values():
        checked(item["path"], item["sha256"])
    actually_run = sorted(path.parent.parent.name for path in (root / "runs").glob("*/physics/round_00")
                          if (path / "trajectory.jsonl").is_file())
    require(len(actually_run) <= 6 and set(actually_run) <= set(ORDER),
            "Bounded experiment exceeds the frozen trial identities")
    trials = acceptance["trials"]
    exact_rows, physical = 0, 0
    for trial in ORDER:
        if trials[trial]["status"] != "PASS":
            continue
        n = trials[trial]["physical_steps"]
        require(n == 4000 and trials[trial]["original_stability_guard_qualified"]
                and trials[trial]["native_isolation_passed"], "Original trial integrity is incomplete")
        raw = root / "runs" / trial / "physics"
        results = load(raw / "round_00/results.json")
        scene = load(raw / "scene/manifest.json")
        for relative, digest in scene["files"].items():
            checked(raw / "scene" / relative, digest)
        require(scene["model_sha256"] == load(root / CONFIG)["closure_model_sha256"], "Unapproved A model")
        checked(raw / "round_00/trajectory.jsonl", results["raw_trajectory"]["sha256"])
        iso = load(raw / "isolation_result.json")
        require(iso["passed"] and not iso["boundary_attempts"] and not iso["source_changed"]
                and iso["seccomp"]["installed"] and not iso["seccomp"]["network_syscalls_permitted"],
                "Original hardware/network exclusion evidence is missing")
        observer = load(raw / "research/observer_summary.json")
        require(observer["source_zero_available"] is False and observer["ground_truth_in_consumer"] is False
                and observer["visual_target_localization_available"] is False, "Incompatible research scope")
        for file, digest in observer["artifacts"].items():
            checked(raw / "research" / file, digest)
        for absolute, digest in observer["source_hashes"].items():
            checked(absolute, digest)
        gate = load(root / "evaluation" / (trial + "_gate.json"))
        checked(root / "evaluation" / (trial + ".json"), gate["evaluation_sha256"])
        replay = root / "evaluation" / ("offline_" + trial)
        checked(replay / "online_offline_match.json", gate["offline_match_sha256"])
        match = load(replay / "online_offline_match.json")
        require(match["rows"] == match["exact_online_r0"] == match["exact_online_advice"] == 800
                and match["prefix_exact_matches"] == match["prefix_advice_exact_matches"] == 400
                and match["status"] == "PASS", "Online/offline observation receipt mismatch")
        for file, digest in match["offline_artifacts"].items():
            checked(replay / file, digest)
        exact_rows += match["rows"]
        physical += n
    return exact_rows, physical


def main(root):
    require(stored(root) == load(root / "audit/storage.json"), "Bound storage changed")
    names = ("接口实现与变更说明", "在线因果链验证", "夹指停止与保持结果", "失败与局限", "复现命令")
    reports = [f"reports/SIM-E04-B-GRIP-01_{name}.md" for name in names]
    require(all((root / p).is_file() for p in reports), "A required report is missing")
    start = load(root / "audit/protection_start.json")
    after = protection()
    require(start == after, "Earlier evidence or production tracked files drifted")
    dump(root / "audit/protection_end.json", after)
    acceptance = load(root / "evaluation/acceptance.json")
    online_rows, steps = verify_original_and_trials(root, acceptance)
    pictures, screenshots, lineage = make_lineage(root)
    complete = acceptance["passed"] == len(ORDER)
    require((pictures == 4 and screenshots == 16) if complete else pictures <= 4,
            "Incomplete per-trial screenshot/plot provenance")
    require(acceptance["full_scene_permit"] == "BLOCKED" and acceptance["hardware_connected"] is False,
            "Qualification scope changed")
    paths = sorted(root.rglob("*"))
    require(not any(p.is_symlink() or (p.is_file() and p.stat().st_nlink != 1) for p in paths),
            "Unexpected link inside SSD release")
    files = {str(p.relative_to(root)): sha(p) for p in paths if p.is_file()}
    name = "sim_e04b_grip01_manifest.json"
    dump(root / name, {
        "kind": "SIM-E04-B-GRIP-01",
        "version": root.name, "scope": acceptance,
        "verified_physical_steps_at_passed_stages": steps, "verified_online_offline_pairs": online_rows,
        "source1562_with_declared_research_patches": True, "protected_inputs_verified": len(after["sources"]),
        "protected_production_tracked_state_match": True, "plots": pictures, "screenshots": screenshots,
        "lineage_rows": lineage, "reports": reports, "sha256_files": files,
        "sealed_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
    })
    files[name] = sha(root / name)
    with (root / "SHA256SUMS").open("x", encoding="utf-8") as stream:
        stream.writelines(f"{h}  {path}\n" for path, h in sorted(files.items()))
    subprocess.run(["sha256sum", "-c", "--quiet", "SHA256SUMS"], cwd=root, check=True)
    print(f"{acceptance['status']} | {steps} steps | {online_rows} exact pairs | {len(files)} hashes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    main(parser.parse_args().root.resolve(strict=True))
