"""Exercise the exact original cancellation and in-process stop fixtures."""
import argparse
import os
from pathlib import Path

from verify_reuse import PYTHON, isolated, launch, review_isolation
from setup_reuse import mount_info, write

CASES = [
    "test_actual_original_double_services_and_exact_action_cancellation_without_motion",
    "test_spline_sampling_and_noetic_stop_never_need_physics_state",
    "test_original_stop_from_moving_desired_preserves_velocity_and_bound",
]


def run(root):
    mount_info(root)
    tree = root / "source_snapshot/.worktrees/protocol-v3-upgrade"
    cpus = ",".join(str(i) for i in sorted(os.sched_getaffinity(0))[:2])
    tests = "simulation_validation/test_virtual_execution.py"
    argv = ["-m", "pytest", "-q", "-p", "no:cacheprovider", "--basetemp", "/tmp/reuse-stop-fixtures"]
    argv.extend(tests + "::" + case for case in CASES)
    launch(root, tree, "stop_contract", isolated([PYTHON, "-B", "-s", "-m"], root, cpus,
                                                "run", "stop_contract", argv))
    out = root / "native_runs/stop_contract"
    review_isolation(out)
    log = (out / "stdout.log").read_text(encoding="utf-8")
    if "3 passed" not in log:
        raise RuntimeError("Incomplete STOP fixture results")
    write(root / "audit/stop_contract.json", {
        "status": "PASS", "tests": CASES, "count": len(CASES), "scope": "original software fixtures",
        "plant_dynamic_stop_measured": False, "physical_steps": 0,
        "binding_source": "audit/execution_source_manifest.json",
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    run(parser.parse_args().root.resolve(strict=True))
