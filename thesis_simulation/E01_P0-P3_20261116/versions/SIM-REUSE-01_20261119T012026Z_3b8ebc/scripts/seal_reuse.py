"""Verify original sources, finite results and release provenance before sealing."""
import argparse
import csv
import datetime as dt
from pathlib import Path
import subprocess

from setup_reuse import baseline, mount_info, read, sha, verify, write

REPORTS = [
    "现有仿真源码复用审计", "原系统与毕业设计研究模块映射",
    "碰撞检查与历史模型语义核验", "有限仿真复用验证结果", "下一步研究模块实际接入方案",
]
SOURCES = [
    ("read_only_plan", "logs/plan_stdout.log", "audit/execution_source_manifest.json", "scripts/verify_reuse.py"),
    ("native_original", "native_runs/native_moveit/results.json", "audit/regression_inputs.json", "scripts/verify_reuse.py"),
    ("native_original", "native_runs/fixed_close/physics/round_00/results.json",
     "native_runs/fixed_close/physics/round_00/trajectory.jsonl", "scripts/verify_reuse.py"),
    ("native_original", "native_runs/fixed_close/physics/round_00/trajectory.jsonl",
     "audit/regression_inputs.json", "scripts/verify_reuse.py"),
    ("native_original", "native_runs/fixed_close/physics/rgbd/frames.jsonl",
     "native_runs/fixed_close/physics/scene/manifest.json", "scripts/verify_reuse.py"),
    ("original_software_fixture", "audit/stop_contract.json", "native_runs/stop_contract_headers/stdout.log", "scripts/complete_stop_check.py"),
    ("original_software_fixture_failure", "audit/stop_contract.json", "native_runs/stop_contract/stdout.log", "scripts/check_original_stop.py"),
    ("aperture_cancel_scope", "audit/reuse_limits.json", "audit/stop_contract.json", "scripts/audit_reuse_limits.py"),
    ("visual_scope", "audit/reuse_limits.json", "native_runs/fixed_close/physics/rgbd/frames.jsonl", "scripts/audit_reuse_limits.py"),
    ("assembly_static_diagnostic", "audit/collision_pair_dispositions.csv", "audit/assembly_semantics.json", "scripts/audit_assembly_semantics.py"),
    ("source_lineage", "audit/thesis_file_lineage.csv", "audit/github_core_source_comparison.csv", "scripts/audit_thesis_source_lineage.py"),
    ("historical_offline_shadow", "research/archived_shadow/result.json",
     "audit/thesis_file_lineage_summary.json", "scripts/reuse_research_replay.py"),
    ("projected_public_feedback", "research/native_shadow/result.json",
     "native_runs/fixed_close/physics/round_00/trajectory.jsonl", "scripts/reuse_research_replay.py"),
    ("abstract_tactile_sensor", "research/native_sensor/abstract_tactile_observations.jsonl",
     "native_runs/fixed_close/physics/round_00/trajectory.jsonl", "scripts/reuse_native_tactile.py"),
    ("abstract_tactile_sensor", "research/native_sensor/public_joint_feedback.jsonl",
     "native_runs/fixed_close/physics/round_00/trajectory.jsonl", "scripts/reuse_native_tactile.py"),
    ("native_shadow", "research/native_tactile_shadow/shadow_decisions.jsonl",
     "research/native_sensor/sensor_emission_result.json", "scripts/reuse_native_tactile.py"),
    ("native_shadow", "research/native_tactile_shadow/r0_estimates.jsonl",
     "research/native_sensor/abstract_tactile_observations.jsonl", "scripts/reuse_native_tactile.py"),
    ("software_fixture", "audit/research_tactile_boundary_tests.json",
     "research/native_sensor/sensor_emission_result.json", "scripts/test_native_tactile_boundary.py"),
]


def ensure(condition, detail):
    if not condition:
        raise RuntimeError(detail)


def external(root):
    sources = read(root / "audit/source_copy_lineage.json")
    actual = read(root / "audit/execution_source_manifest.json")
    headers = read(root / "audit/stop_fixture_source_manifest.json")["stop_fixture_additional_frozen_headers"]
    for path, row in {**sources, **headers}.items():
        verify(Path(path), row["sha256"])
    for path, digest in actual["canonical_source_sha256"].items():
        verify(Path(path), digest)
    for label, item in read(root / "audit/regression_inputs.json")["inputs"].items():
        verify(Path(item["path"]), item["sha256"])
    for module, item in actual["declared_overrides"].items():
        verify(root / "accepted_sources" / module, item["accepted_sha256"])
        verify(Path(item["current_archive"]), item["current_sha256"])
    for artifact in ("research/archived_shadow/result.json", "research/native_tactile_shadow/result.json"):
        paths = read(root / artifact)
        for path, digest in paths.get("sources_sha256", paths.get("research_source_sha256", {})).items():
            verify(Path(path), digest)
    return {"live_source_file_hashes_verified": len(sources), "extra_original_cpp_headers_verified": len(headers),
            "accepted_subset_shared_exact_files": actual["shared_selected_files_exact"]}


def provenance(root):
    lineage = []
    for scope, output, source, script in SOURCES:
        lineage.append([scope, output, sha(root / output), source, sha(root / source), script, sha(root / script)])
    for screenshot in read(root / "figures/sim_reuse01_figure_manifest.json")["entries"]:
        out, source = screenshot["path"], screenshot["source"]
        verify(root / out, screenshot["sha256"])
        verify(root / source, screenshot["source_sha256"])
        ensure(screenshot["sha256"] == screenshot["source_sha256"], "Screenshot copy altered input")
        script = "scripts/summarize_reuse.py"
        lineage.append([screenshot["type"], out, screenshot["sha256"], source,
                        screenshot["source_sha256"], script, sha(root / script)])
    with (root / "sim_reuse01_data_lineage.csv").open("x", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(("scope", "artifact", "artifact_sha256", "input", "input_sha256", "script", "script_sha256"))
        writer.writerows(lineage)
    return len(lineage)


def seal(root):
    mount = mount_info(root)
    ensure(mount == read(root / "audit/storage.json"), "SSD binding changed")
    ensure(not (root / "SHA256SUMS").exists(), "Release is already sealed")
    reports = ["reports/SIM-REUSE-01_" + name + ".md" for name in REPORTS]
    ensure(all((root / p).is_file() and (root / p).stat().st_size for p in reports), "Missing mandated report")
    before = read(root / "audit/protection_start.json")
    after = baseline()
    ensure(before == after, "Live tracked states or an earlier research manifest drifted")
    write(root / "audit/protection_end.json", after)
    source_scope = external(root)
    n_rows = provenance(root)
    status = read(root / "audit/acceptance.json")
    ensure(status["status"] == "ORIGINAL_COMPONENT_REUSE_PASS" and status["new_research_closed_loop"] == "HOLD"
           and not status["hardware_connected"] and status["research_command_count"] == 0
           and status["physical_trials"] == 1, "Acceptance does not support the documented scope")
    sensor = status["offline_native_abstract_sensor"]
    ensure(sensor["motion_permissions"] == sensor["actuator_writes"] == 0
           and sensor["ground_truth_labels_read"] is False and sensor["full_native_trace_opened_by_consumer"] is False,
           "Research shadow failed isolation")
    limits = read(root / "audit/reuse_limits.json")
    files = sorted(root.rglob("*"))
    ensure(not any(p.is_symlink() or (p.is_file() and p.stat().st_nlink != 1) for p in files),
           "Unexpected symlink/hardlink in release")
    contained = {str(p.relative_to(root)): sha(p) for p in files if p.is_file()}
    manifest = "sim_reuse01_manifest.json"
    write(root / manifest, {
        "kind": "SIM-REUSE-01",
        "version": root.name,
        "sealed_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "acceptance": status, "scope_limits": limits, "hardware_deployment": False,
        "worktree_and_archive_manifest_unchanged": True,
        "source_scope": source_scope, "report_paths": reports,
        "lineage": "sim_reuse01_data_lineage.csv", "lineage_rows": n_rows,
        "image_manifest": "figures/sim_reuse01_figure_manifest.json",
        "files": contained,
    })
    contained[manifest] = sha(root / manifest)
    with (root / "SHA256SUMS").open("x", encoding="utf-8") as handle:
        handle.writelines(f"{h}  {p}\n" for p, h in sorted(contained.items()))
    subprocess.run(["sha256sum", "-c", "--quiet", "SHA256SUMS"], cwd=root, check=True)
    print(f"{len(contained)} hashes verified; {n_rows} data lineage rows; original validated, research HOLD.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    seal(p.parse_args().root.resolve(strict=True))
