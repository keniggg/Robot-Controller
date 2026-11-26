"""Supply omitted original C++ headers in the SSD copy and rerun software fixtures."""
import argparse
import os
from pathlib import Path
import shutil

from check_original_stop import CASES
from setup_reuse import WORKTREE, mount_info, read, sha, verify, write
from verify_reuse import PYTHON, isolated, launch, review_isolation


def complete(root):
    mount_info(root)
    primary = root / "audit/execution_source_manifest.json"
    run_manifest = read(primary)
    historical = Path(run_manifest["source_manifest_path"])
    verify(historical, run_manifest["source_manifest_sha256"])
    recorded = read(historical)["canonical_source_sha256"]
    tree = root / "source_snapshot/.worktrees/protocol-v3-upgrade"
    added = {}
    for directory in ("src/real-arm/alicia_d_driver/include", "devel/include/alicia_d_driver"):
        for header in sorted((WORKTREE / directory).rglob("*")):
            if header.is_symlink() or not header.is_file():
                continue
            copy = tree / header.relative_to(WORKTREE)
            copy.parent.mkdir(parents=True, exist_ok=True)
            if copy.exists():
                raise RuntimeError("Refusing to overwrite an existing copy of " + str(copy))
            digest = sha(header)
            if str(header) in recorded:
                verify(header, recorded[str(header)])
            shutil.copy2(header, copy)
            verify(copy, digest)
            added[str(header)] = {"copy": str(copy), "sha256": digest, "in_source1562": str(header) in recorded}
            run_manifest["canonical_source_sha256"][str(copy)] = digest
    run_manifest["stop_fixture_additional_frozen_headers"] = added
    supplemental = root / "audit/stop_fixture_source_manifest.json"
    write(supplemental, run_manifest)

    cpus = ",".join(str(i) for i in sorted(os.sched_getaffinity(0))[:2])
    filename = "simulation_validation/test_virtual_execution.py"
    payload = ["-m", "pytest", "-q", "-p", "no:cacheprovider", "--basetemp", "/tmp/reuse-stop-fixtures"]
    payload.extend(filename + "::" + case for case in CASES)
    stage = "stop_contract_headers"
    command = isolated([PYTHON, "-B", "-s", "-m"], root, cpus, "run", stage, payload)
    command[command.index("--source-manifest") + 1] = str(supplemental)
    launch(root, tree, stage, command)
    output = root / "native_runs" / stage
    review_isolation(output)
    if "3 passed" not in (output / "stdout.log").read_text(encoding="utf-8"):
        raise RuntimeError("Incomplete original STOP fixture validation")
    write(root / "audit/stop_contract.json", {
        "status": "PASS", "tests": CASES, "count": 3, "physical_steps": 0,
        "scope": "original software fixtures",
        "first_attempt": "native_runs/stop_contract/stdout.log",
        "first_attempt_outcome": "1 failed during fixture compilation due to isolated copy missing original headers; 2 passed",
        "remediation": "copy and hash-bind original C++ header bytes; no source or test logic change",
        "retest": "native_runs/stop_contract_headers/stdout.log",
        "plant_dynamic_stop_measured": False,
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    complete(parser.parse_args().root.resolve(strict=True))
