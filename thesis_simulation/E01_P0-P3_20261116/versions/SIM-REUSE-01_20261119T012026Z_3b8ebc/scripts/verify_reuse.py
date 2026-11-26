"""Drive the original guarded A entries and retain separate, immutable receipts."""
import argparse
import os
from pathlib import Path
import subprocess
import time

from setup_reuse import CURRENT_CLOCK, SMOKE_HISTORY, mount_info, read, sha, verify, write

PYTHON = "/usr/bin/python3"


def command_environment():
    return {
        "PATH": "/usr/bin:/bin", "LANG": "C.UTF-8", "LC_ALL": "C.UTF-8",
        "PYTHONDONTWRITEBYTECODE": "1", "PYTHONNOUSERSITE": "1",
        "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1",
    }


def launch(root, tree, label, argv):
    write(root / "logs" / (label + "_command.json"), {
        "argv": argv, "cwd": str(tree), "environment": command_environment()
    })
    began = time.monotonic()
    with (root / "logs" / (label + "_stdout.log")).open("x") as stdout, \
         (root / "logs" / (label + "_stderr.log")).open("x") as stderr:
        checked = subprocess.run(argv, cwd=tree, env=command_environment(),
                                 stdout=stdout, stderr=stderr, check=False,
                                 stdin=subprocess.DEVNULL)
    write(root / "logs" / (label + "_exit.json"), {
        "returncode": checked.returncode, "wall_sec": time.monotonic() - began,
    })
    if checked.returncode:
        raise RuntimeError(f"Original entry {label} failed with exit {checked.returncode}")


def isolated(cli, root, cpus, mode, label, payload):
    return [*cli, "simulation_validation.isolation", mode, "--output",
            str(root / "native_runs" / label), "--source-manifest",
            str(root / "audit/execution_source_manifest.json"), "--cpus", cpus,
            "--timeout-sec", "120", "--", *payload]


def review_isolation(path):
    receipt = read(path / "isolation_result.json")
    if (not receipt["passed"] or receipt["boundary_attempts"] or receipt["import_violations"]
            or not receipt["seccomp"]["installed"] or receipt["seccomp"]["network_syscalls_permitted"]):
        raise RuntimeError("Original guarded worker did not prove isolation")
    return receipt


def dispatch(root, operation):
    mount_info(root)
    tree = root / "source_snapshot/.worktrees/protocol-v3-upgrade"
    settings = read(root / "audit/regression_inputs.json")
    manifest = root / "audit/execution_source_manifest.json"
    for path, digest in read(manifest)["canonical_source_sha256"].items():
        verify(Path(path), digest)
    for item in settings["inputs"].values():
        verify(Path(item["path"]), item["sha256"])
    historical = settings["inputs"]
    src = settings["profile"]
    available = sorted(os.sched_getaffinity(0))
    count = settings["cpu_count_selected"]
    offset = count if operation == "native" and len(available) >= 2 * count else 0
    cpus = ",".join(str(i) for i in available[offset:offset + count])
    cli = [PYTHON, "-B", "-s", "-m"]
    flags = [
        "--static-scene", str(Path(historical["static_manifest"]["path"]).parent),
        "--static-zip", historical["static_zip"]["path"], "--profile", src, "--rounds", "1",
        "--round-sim-sec", str(settings["round_sim_sec"]), "--max-wall-sec", str(settings["max_wall_sec"]),
        "--qualify-stability", "--telemetry-rgbd",
        "--nominal-camera-registration", historical["nominal_camera_registration"]["path"],
        "--motion-stage", historical["motion_stage"]["path"],
    ]
    argv = [*cli, "simulation_validation.a_physics_run", operation if operation != "preflight" else "plan",
            "--output", str(root / "native_runs/fixed_close"),
            "--source-manifest", str(manifest), "--publication-root", str(root),
            "--publication-pointer", str(root / "private_publication/current.json"), "--cpus", cpus, *flags]

    if operation == "preflight":
        launch(root, tree, "plan", argv)
        plan = read(root / "logs/plan_stdout.log")
        if not (plan["operation"] == "plan" and plan["rounds"] == 1 and plan["round_sim_sec"] == 8.0
                and plan["qualification_enabled"] and not plan["hardware_connected"]
                and not plan["auto_retry"] and not plan["virtual_execution"]
                and plan["production_graph_config"] is None):
            raise RuntimeError("Unexpected guarded component plan")
        args = ["-m", "simulation_validation.a_physics_worker", "--audit-only", "--headless",
                "--run-id", settings["fixed_closure_run_id"], *flags]
        launch(root, tree, "model_and_trajectory_preflight",
               isolated(cli, root, cpus, "run", "model_preflight", args))
        out = root / "native_runs/model_preflight"
        review_isolation(out)
        audit = read(out / "audit_result.json")
        produced = read(out / "scene/manifest.json")
        if not (audit["layout"] == [15, 14, 8] and audit["real_mj_step_calls"] == 0
                and audit["actuators_within_bounds"] and audit["target_free"]
                and produced["model_sha256"] == settings["required_start_model_sha256"]):
            raise RuntimeError("Model or starting checkpoint did not qualify")
    elif operation == "native":
        parameters = read(CURRENT_CLOCK / "link_r1581/experiments/clock_full_r1583/plan.json")["production_graph_config"]
        verify(Path(parameters["path"]), parameters["sha256"])
        historical_pose = SMOKE_HISTORY / "physics/round_00/results.json"
        args = ["-m", "simulation_validation.native_core_probe", "--build-result",
                historical["moveit_build"]["path"], "--parameters", parameters["path"],
                "--round-result", str(historical_pose)]
        launch(root, tree, "native_moveit", isolated(cli, root, cpus, "run", "native_moveit", args))
        review_isolation(root / "native_runs/native_moveit")
    else:
        review_isolation(root / "native_runs/model_preflight")
        review_isolation(root / "native_runs/native_moveit")
        probe = read(root / "native_runs/native_moveit/results.json")
        model = read(root / "native_runs/model_preflight/audit_result.json")
        if not (probe["passed"] and model["real_mj_step_calls"] == 0 and model["actuators_within_bounds"]):
            raise RuntimeError("Original one-shot physical regression prerequisites failed")
        launch(root, tree, "fixed_close", argv)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("operation", choices=["preflight", "native", "run"])
    args = parser.parse_args()
    dispatch(args.root.resolve(strict=True), args.operation)
