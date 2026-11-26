"""Freeze the original component entry in a new, single-SSD research subtree."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import uuid

SSD = Path("/home/zhuyupei/ssd_data")
VERSIONS = SSD / "大论文/E01_P0-P3_20261116/versions"
MAINT = SSD / "实验记录/Robot-Controller/maintenance"
PROD = Path("/home/zhuyupei/alicia_wa_full")
WORKTREE = PROD / ".worktrees/protocol-v3-upgrade"
SMOKE_HISTORY = MAINT / "simulation_dynamic_execution_20261106T012653Z/close_stage_r27"
CURRENT_CLOCK = MAINT / "simulation_supplement_completion_20261109T041430Z"
NATIVE_BUILD = MAINT / "simulation_cuda_campaign_20261107T093118Z/native_build_r217/results.json"
BASE_SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write(path, value):
    with path.open("x", encoding="utf-8") as handle:
        json.dump(value, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write("\n")


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def verify(path, expected):
    if sha(path) != expected:
        raise ValueError("Input hash mismatch: " + str(path))


def mount_info(root):
    if (root.parent != VERSIONS or root.parent.resolve() != VERSIONS
            or not root.name.startswith("SIM-REUSE-01_")):
        raise ValueError("Select a new release in the thesis SSD versions directory")
    info, = json.loads(subprocess.check_output(
        ["findmnt", "-J", "-T", str(VERSIONS), "-o", "TARGET,SOURCE,FSTYPE,UUID,MAJ:MIN"]
    ))["filesystems"]
    if info["target"] != str(SSD) or info["uuid"] != BASE_SSD_UUID or info["fstype"] != "ext4":
        raise RuntimeError("SSD storage identity differs")
    return info


def git(path, *args):
    return subprocess.check_output(["git", "--no-optional-locks", "-C", str(path), *args])


def baseline():
    states = {}
    for tree in [PROD, WORKTREE, PROD / ".worktrees/carton-segmentation-grasp-gate"]:
        states[str(tree)] = {
            "head": git(tree, "rev-parse", "HEAD").decode().strip(),
            "status_sha256": hashlib.sha256(git(tree, "status", "--porcelain=v1", "-uno")).hexdigest(),
            "tracked_diff_sha256": hashlib.sha256(git(tree, "diff", "--no-ext-diff", "--binary", "HEAD", "--")).hexdigest(),
        }
    saved = {}
    for release in sorted(VERSIONS.iterdir()):
        if release.name.startswith("SIM-") and not release.name.startswith("SIM-REUSE-01"):
            for manifest in [release / "SHA256SUMS", *release.glob("*manifest.json")]:
                if manifest.is_file():
                    saved[str(manifest)] = sha(manifest)
    return {"live_worktrees": states, "earlier_release_manifests": saved}


def copy_selected(source, target, records):
    selected_trees = [
        "simulation_validation", "tools", "src", "devel/lib/python3/dist-packages",
        ".runtime/mujoco-3.2.3",
    ]
    extra = [
        ".runtime/integrated_offline_guard.py", ".runtime/integrated_import_audit.py",
        ".runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf",
    ]
    files = {source / p for p in extra}
    for name in selected_trees:
        for walk, dirs, names in os.walk(source / name):
            dirs[:] = [d for d in sorted(dirs) if d not in {"_vendor", "__pycache__", ".git"}
                        and not (Path(walk) / d).is_symlink()]
            for file in sorted(names):
                p = Path(walk) / file
                if p.is_symlink() or file.endswith((".pyc", ".pyo")):
                    continue
                if name == "src" and not (p.suffix.lower() in {
                        ".py", ".xml", ".yaml", ".yml", ".srv", ".msg", ".urdf", ".xacro",
                        ".srdf", ".stl", ".dae", ".obj", ".mtl", ".png", ".jpg", ".txt", ".launch"
                } and (p.suffix.lower() not in {".png", ".jpg", ".stl", ".dae", ".obj", ".mtl"}
                       or "alicia_d_descriptions" in p.parts)):
                    continue
                files.add(p)
    for path in sorted(files):
        dst = target / path.relative_to(source)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, dst, follow_symlinks=False)
        key, digest = str(path), sha(path)
        verify(dst, digest)
        records[key] = {"copy": str(dst), "sha256": digest, "source_kind": "current_local_byte_identical"}


def prepare(root):
    mount = mount_info(root)
    if shutil.disk_usage(VERSIONS).free < 2 * 1024**3:
        raise RuntimeError("The verified SSD has less than the 2 GiB bounded output allowance")
    root.mkdir(exist_ok=False)
    for name in ["audit", "scripts", "logs", "reports", "research", "native_runs", "private_publication"]:
        (root / name).mkdir()
    write(root / "audit/storage.json", mount)
    write(root / "audit/protection_start.json", baseline())
    tree = root / "source_snapshot/.worktrees/protocol-v3-upgrade"
    copies = {}
    copy_selected(WORKTREE, tree, copies)
    # Change only the path selection in the copied storage configuration.
    # Original validator, device UUID/type, publication ownership and worker are unchanged.
    original_storage = WORKTREE / ".runtime/experiment_storage.json"
    copied_storage = tree / ".runtime/experiment_storage.json"
    settings = read(original_storage)
    for key, rel in {"experiment_root": "", "archive_root": "archive_placeholder",
                     "ros_log_root": "ros", "maintenance_root": "native_runs"}.items():
        settings["backends"]["ssd"][key] = str(root / rel)
    write(copied_storage, settings)
    guarded = {v["copy"]: v["sha256"] for v in copies.values()}
    guarded[str(copied_storage)] = sha(copied_storage)
    write(root / "audit/copied_source_manifest.json", {
        "schema": 1, "kind": "simulation_validation_source_manifest",
        "canonical_source_sha256": guarded, "production_unchanged": True,
        "local_worktree": str(WORKTREE), "local_head": git(WORKTREE, "rev-parse", "HEAD").decode().strip(),
        "scope": "bounded fixed-close, source reading and native planning component; external GPU vendor omitted",
    })
    write(root / "audit/source_copy_lineage.json", copies)
    write(root / "audit/storage_copy_adjustment.json", {
        "original": str(original_storage), "original_sha256": sha(original_storage),
        "copy": str(copied_storage), "copy_sha256": sha(copied_storage), "changed_keys":
        ["ssd.experiment_root", "ssd.archive_root", "ssd.ros_log_root", "ssd.maintenance_root"],
        "worker_or_guard_changes": False, "hardware_or_service_configuration_changed": False,
    })
    archived = read(SMOKE_HISTORY / "plan.json")
    accepted = read(SMOKE_HISTORY / "physics/round_00/results.json")
    if not (accepted["termination"] == "completed" and accepted["trajectory_component"]["passed"]):
        raise ValueError("historical component did not pass")
    inputs = {name: archived[name] for name in
              ["static_manifest", "static_zip", "motion_stage", "nominal_camera_registration"]}
    for item in inputs.values():
        verify(Path(item["path"]), item["sha256"])
    archived_manifest = read(Path(inputs["static_manifest"]["path"]))
    for rel, digest in archived_manifest["files"].items():
        verify(Path(inputs["static_manifest"]["path"]).parent / rel, digest)
    stage_config = read(Path(inputs["motion_stage"]["path"]))
    for key in ("geometry_proof", "baseline", "checkpoint", "configuration", "source",
                "original_physics_evaluator", "source_preparation"):
        item = stage_config[key]
        verify(Path(item["path"]), item["sha256"])
        inputs[key] = item
    native = read(NATIVE_BUILD)
    for field in ("binary", "source", "native_parameters", "vendor_sources", "original_parameter_header",
                  "generated_parameter_header", "generated_kdl_source", "transport_seed_patch"):
        item = native[field]
        verify(Path(item["path"]), item["sha256"])
        inputs["moveit_" + field] = item
    for key, path in (
            ("moveit_build", NATIVE_BUILD),
            ("accepted_component_result", SMOKE_HISTORY / "physics/round_00/results.json"),
            ("accepted_component_plan", SMOKE_HISTORY / "plan.json"),
            ("accepted_1583_plan", CURRENT_CLOCK / "link_r1581/experiments/clock_full_r1583/plan.json"),
    ):
        inputs[key] = {"path": str(path), "sha256": sha(path)}
    # Reuse the original finite budget, phase and model from the accepted fixed-close component.
    settings = {
        "inputs": inputs, "rounds": 1, "round_sim_sec": archived["round_sim_sec"],
        "max_wall_sec": archived["max_wall_sec"], "profile": archived["profile"],
        "historically_accepted_trial": str(SMOKE_HISTORY), "frozen_model_sha256": accepted["model"]["sha256"],
        "required_start_model_sha256": stage_config["model_sha256"],
        "physical_command_source": "original fixed-close component only",
        "autonomous_task_graph": False, "research_actuation": False, "pcpu_affinity_available": sorted(os.sched_getaffinity(0)),
        "cpu_count_selected": 2, "fixed_closure_run_id": "mujoco-" + uuid.uuid4().hex,
    }
    write(root / "audit/regression_inputs.json", settings)
    print(f"{root} | {len(copies)} files return identical SHA256 | {settings['profile']} | {settings['round_sim_sec']} s")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    prepare(p.parse_args().root)
