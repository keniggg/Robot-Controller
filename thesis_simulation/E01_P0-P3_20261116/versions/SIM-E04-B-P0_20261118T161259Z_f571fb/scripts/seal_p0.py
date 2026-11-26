"""Seal the BLOCKED motion-preacceptance release and verify its complete lineage."""
import argparse
import csv
from pathlib import Path
import subprocess

from study_p0 import ATTACHMENT, IFACE, PROJECT, check_root, load, now, protection, require, save, sha

REPORTS = tuple("reports/SIM-E04-B-P0_" + suffix + ".md" for suffix in (
    "独立运动许可预验收报告", "模型与执行器约束复核", "连续碰撞检查报告",
    "速度与动态约束分析", "P1动态停止试验方案", "离线复现说明",
))
MANIFEST = "sim_e04b_p0_manifest.json"
FIGURES = "sim_e04b_p0_figure_manifest.json"
LINEAGE = "sim_e04b_p0_data_lineage.csv"


def verify(path, digest):
    require(path.is_file() and sha(path) == digest, "Digest verification failed: " + str(path))


def figure_lineage(root):
    index = load(root / "figures/figure_index.json")
    rerun = load(root / "results/figure_rebuild/figure_index.json")
    require(len(index["entries"]) == len(rerun["entries"]) == index["count"] == rerun["count"] == 8,
            "Eight recorded figures and eight rebuilds required")
    rows = []
    for first, second in zip(index["entries"], rerun["entries"]):
        f_id = first["figure_id"]
        require(first["figure_id"] == second["figure_id"] and first["scope"] == second["scope"] and
                first["source_files"] == second["source_files"] and first["plot_settings"] == second["plot_settings"],
                "Figure rebuild provenance mismatch")
        for source in first["source_files"]:
            verify(root / source["path"], source["sha256"])
        both = [(first["numeric_source"], second["numeric_source"])]
        both += [(first["outputs"][ext], second["outputs"][ext]) for ext in ("png", "pdf")]
        for original, restored in both:
            verify(root / original["path"], original["sha256"])
            verify(root / restored["path"], restored["sha256"])
            require(original["sha256"] == restored["sha256"], "Non-reproducible figure source or render: " + f_id)
            for source in first["source_files"]:
                rows.append({
                    "figure_id": f_id, "scope": first["scope"], "artifact": original["path"],
                    "artifact_sha256": original["sha256"], "rebuild_path": restored["path"],
                    "numeric_source": first["numeric_source"]["path"],
                    "numeric_sha256": first["numeric_source"]["sha256"],
                    "upstream": source["path"], "upstream_sha256": source["sha256"],
                    "configuration": "audit/design_freeze.json", "processing_script": first["script"],
                })
    original_inputs = [
        ("frozen_robot", IFACE / "results/model_actuator_audit.json", "results/model_constraint_audit.json",
         "scripts/model_kin_audit.py"),
        ("historical_public_state", IFACE / "results/mujoco_static_public_states.jsonl",
         "kinematics/scenario_request.json", "scripts/model_kin_audit.py"),
        ("user_task", ATTACHMENT, "source_snapshot/task.md", "scripts/study_p0.py"),
        ("user_task", ATTACHMENT, "configs/p1_stop_plan.json", "scripts/report_p0.py"),
        ("frozen_robot_runtime", PROJECT / "project/vendor/mujoco-3.2.3/mujoco/__init__.py",
         "results/model_constraint_audit.json", "scripts/model_kin_audit.py"),
    ]
    for scope, source, target, script in original_inputs:
        rows.append({
            "figure_id": "", "scope": scope, "artifact": target, "artifact_sha256": sha(root / target),
            "rebuild_path": "", "numeric_source": "", "numeric_sha256": "",
            "upstream": str(source), "upstream_sha256": sha(source),
            "configuration": "audit/design_freeze.json", "processing_script": script,
        })
    for scope, upstreams, target, script in (
        ("collision_result", ["configs/collision_scene.json", "kinematics/scenario_request.json",
                              "models/carton_proxy/model.xml", "audit/environment.json"],
         "collision/frozen_scene_audit.json", "scripts/collision_audit.py"),
        ("kinematics_result", ["kinematics/scenario_request.json", "models/carton_proxy/model.xml"],
         "kinematics/scenario_result.json", "scripts/model_kin_audit.py"),
        ("preflight_record", ["certificates/preflight_request.json", "certificates/preflight_evidence.json",
                              "kinematics/scenario_result.json", "results/dynamics_analysis.json",
                              "configs/collision_scene.json"],
         "certificates/preflight_record.json", "scripts/certificate_audit.py"),
    ):
        for upstream in upstreams:
            rows.append({
                "figure_id": "", "scope": scope, "artifact": target, "artifact_sha256": sha(root / target),
                "rebuild_path": "", "numeric_source": "", "numeric_sha256": "",
                "upstream": upstream, "upstream_sha256": sha(root / upstream),
                "configuration": "audit/design_freeze.json", "processing_script": script,
            })
    with (root / LINEAGE).open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    save(root / FIGURES, {
        "plot_count": 8, "png_and_pdf": 16, "exact_independent_render_rebuilds": 16,
        "exact_independent_numeric_rebuilds": 8, "figures": index["entries"], "lineage": LINEAGE,
        "lineage_sha256": sha(root / LINEAGE),
    })


def seal(root):
    mount = check_root(root)
    require(mount == load(root / "audit/storage_binding.json")["device"], "Storage identity changed")
    require(not (root / "SHA256SUMS").exists(), "A P0 release cannot be resealed")
    require(all((root / p).is_file() and (root / p).stat().st_size > 0 for p in REPORTS), "Report missing")
    accepted = load(root / "results/acceptance.json")
    require(accepted["status"] == "BLOCKED" and accepted["physical_closed_loop"] == "HOLD" and
            accepted["p1_ready"] is False and accepted["motion_certificate_generation"] == "unavailable",
            "Physical gate violated")
    for count in ("mj_step_calls", "data_ctrl_writes", "actuator_target_writes", "hardware_communications",
                  "issued_positive_motion_certificates", "software_fixture_physical_trials"):
        require(accepted[count] == 0, "Unexpected motion activity: " + count)
    baseline = load(root / "audit/protection_start.json")
    end = protection()
    require(end == baseline, "A protected source changed")
    save(root / "audit/protection_end.json", end)
    design = load(root / "audit/design_freeze.json")
    for relative, digest in design["files"].items():
        verify(root / relative, digest)
    models = load(root / "results/model_constraint_audit.json")
    for relative, digest in models["bundle_files"].items():
        verify(root / "models/carton_proxy" / relative, digest)
    figure_lineage(root)
    files = sorted(root.rglob("*"))
    require(not any(p.is_symlink() or (p.is_file() and p.stat().st_nlink != 1) for p in files),
            "Symlink or hardlink in new result directory")
    hashed = {str(p.relative_to(root)): sha(p) for p in files if p.is_file()}
    save(root / MANIFEST, {
        "version": root.name, "sealed_at_utc": now().isoformat(), "ssd_device": mount,
        "acceptance": accepted, "model_package_hash": models["bundle_sha256"],
        "evidence_scope": "static software and geometry checks, no physical motion",
        "prior_sources_identical": True, "prior_protected_file_count": len(baseline["archived_files"]),
        "design_freeze_sha256": hashed["audit/design_freeze.json"],
        "figure_manifest": FIGURES, "data_lineage": LINEAGE, "reports": list(REPORTS),
        "files_sha256": hashed,
    })
    hashed[MANIFEST] = sha(root / MANIFEST)
    with (root / "SHA256SUMS").open("x", encoding="utf-8") as stream:
        for p, digest in sorted(hashed.items()):
            stream.write(f"{digest}  {p}\n")
    subprocess.run(["sha256sum", "-c", "--quiet", "SHA256SUMS"], cwd=root, check=True)
    print(f"BLOCKED; {len(hashed)} hashes verified, 8 figure data and 16 renders reproduced")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    seal(parser.parse_args().root.resolve(strict=True))
