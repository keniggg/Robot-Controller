"""Prepare and run the original R27 launcher with a frozen, opt-in GRIP derivative."""
import argparse
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

SSD = Path("/home/zhuyupei/ssd_data")
VERSIONS = SSD / "大论文/E01_P0-P3_20261116/versions"
BASE = VERSIONS / "SIM-REUSE-01_20261119T012026Z_3b8ebc"
ROOT_REPO = Path("/home/zhuyupei/alicia_wa_full")
PART = Path("source_snapshot/.worktrees/protocol-v3-upgrade")
ATTACH = Path("/home/zhuyupei/.codex/attachments/caa23e90-05aa-4133-aecd-2a38d49f6302/已粘贴的文本.txt")
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
HIST_COMMAND = "logs/fixed_close_command.json"
HIST_BOUND = "audit/execution_source_manifest.json"
CONFIG = "configs/protocol.json"
MODULES = ["a_physics_run.py", "a_physics_worker.py", "close_stage_component.py"]
DEPENDENCIES = [
    BASE / HIST_COMMAND, BASE / HIST_BOUND, BASE / "SHA256SUMS", BASE / "audit/regression_inputs.json",
    BASE / "audit/acceptance.json", BASE / "audit/reuse_limits.json",
    BASE / "native_runs/fixed_close/physics/round_00/results.json",
    BASE / "native_runs/fixed_close/physics/round_00/trajectory.jsonl",
    BASE / "native_runs/fixed_close/physics/scene/model.xml",
    BASE / "native_runs/fixed_close/physics/isolation_result.json",
    BASE / "research/native_tactile_shadow/result.json",
    *sorted((BASE / "reports").glob("*.md")),
    *sorted(VERSIONS.glob("SIM-E04-B-P0_*/SHA256SUMS")),
    *sorted(VERSIONS.glob("SIM-E02-CAL-UPDATE_*/SHA256SUMS")),
    ATTACH,
]
ORDER = ("G0", "G1", "G2", "G3", "G4")


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def dump(path, document):
    with Path(path).open("x", encoding="utf-8") as handle:
        json.dump(document, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write("\n")


def checked(path, digest):
    require(Path(path).is_file() and sha(path) == digest, "Source changed: " + str(path))


def stored(root):
    require(root.parent == VERSIONS and root.name.startswith("SIM-E04-B-GRIP-01_")
            and root.parent.resolve() == VERSIONS, "Noncanonical SSD research output")
    device, = json.loads(subprocess.check_output(
        ["findmnt", "-J", "-T", str(VERSIONS), "-o", "TARGET,SOURCE,FSTYPE,UUID,MAJ:MIN"]
    ))["filesystems"]
    require(device["target"] == str(SSD) and device["uuid"] == SSD_UUID and device["fstype"] == "ext4",
            "SSD is not the verified backend")
    return device


def protection():
    entries = {str(path): sha(path) for path in DEPENDENCIES}
    git = {}
    for repo in (ROOT_REPO, ROOT_REPO / ".worktrees/protocol-v3-upgrade"):
        prefix = ["git", "--no-optional-locks", "-C", str(repo)]
        git[str(repo)] = {
            "head": subprocess.check_output(prefix + ["rev-parse", "HEAD"], text=True).strip(),
            "tracked_diff_sha256": hashlib.sha256(subprocess.check_output(
                prefix + ["diff", "--no-ext-diff", "--binary", "HEAD", "--"]
            )).hexdigest(),
        }
    return {"sources": entries, "production_tracked": git}


def initialize(root):
    mount = stored(root)
    require(shutil.disk_usage(VERSIONS).free >= 1024**3, "Insufficient verified SSD space")
    root.mkdir(exist_ok=False)
    for name in ("audit", "source", "source/patches", "source/baseline", "scripts", "configs",
                 "runs", "evaluation", "figures", "screenshots", "reports", "logs", "tests"):
        (root / name).mkdir()
    dump(root / "audit/storage.json", mount)
    dump(root / "audit/protection_start.json", protection())
    scope = load(BASE / "audit/acceptance.json")
    require(scope["status"] == "ORIGINAL_COMPONENT_REUSE_PASS", "Source R27 reuse receipt differs")
    rel_manifest = dict(line.split("  ", 1)[::-1] for line in (BASE / "SHA256SUMS").read_text().splitlines())
    for path in DEPENDENCIES:
        if BASE in path.parents:
            entry = str(path.relative_to(BASE))
            if entry != "SHA256SUMS":
                checked(path, rel_manifest[entry])
    base_cmd = load(BASE / HIST_COMMAND)
    require(Path(base_cmd["cwd"]) == BASE / PART, "Archived working directory differs")
    shutil.copyfile(BASE / HIST_COMMAND, root / "source/archived_fixed_close_command.json")
    shutil.copyfile(ATTACH, root / "source/task.txt")
    shutil.copytree(BASE / PART, root / PART, ignore=shutil.ignore_patterns("__pycache__"))
    historic = load(BASE / HIST_BOUND)
    files = {}
    for original, digest in historic["canonical_source_sha256"].items():
        relative = Path(original).relative_to(BASE / PART)
        checked(root / PART / relative, digest)
        files[str(relative)] = digest
    dump(root / "source/source1562_scope.json", {
        "archived_execution_source_manifest": str(BASE / HIST_BOUND),
        "archived_execution_source_manifest_sha256": sha(BASE / HIST_BOUND),
        "archived_source_number": 1562, "inherited_byte_verified_count": len(files),
        "inherited_files": files, "declared_patch_modules": MODULES,
    })
    for name in MODULES:
        shutil.copyfile(BASE / PART / "simulation_validation" / name, root / "source/baseline" / name)
    inputs = load(BASE / "audit/regression_inputs.json")
    for item in inputs["inputs"].values():
        checked(item["path"], item["sha256"])
    dump(root / "source/original_inputs.json", inputs)
    old = load(BASE / "native_runs/fixed_close/physics/round_00/results.json")["trajectory_component"]
    require(old["first_contact"]["simulation_time_sec"] > 1.0
            and old["preparation_samples"] == old["close_samples"] == 400,
            "Recorded timing does not support G1")
    dump(root / CONFIG, {
        "version": 1, "object": "r27 component object", "scope": "simulation-derived abstract tactile only",
        "physics_dt_s": .002, "sample_every_steps": 5, "rounds": 1, "round_sim_sec": 8.0,
        "max_wall_sec": 45.0, "guards": "original unchanged instability, position, support, collision, watchdog",
        "closure_model_sha256": inputs["required_start_model_sha256"],
        "motion_stage_sha256": inputs["inputs"]["motion_stage"]["sha256"],
        "initial_phase_steps": 400, "closing_steps": 400,
        "hold_source": "retain last guard-accepted actual ctrl for both fingers",
        "evaluation": {"gap_speed_m_s": .0001, "side_speed_m_s": .0001, "dwell_s": .05,
                       "stop_deadline_s": 1.0, "hold_s": 1.0,
                       "definition": "predeclared engineering observation only; not hardware limits"},
        "trials": {
            "G0": {"trigger": "shadow", "delay_steps": 0, "drop_source_ticks": [], "fault_stop": False},
            "G1": {"trigger": "scheduled", "request_step": 500, "delay_steps": 0, "drop_source_ticks": [],
                   "fault_stop": False, "historical_first_contact_s": old["first_contact"]["simulation_time_sec"]},
            "G2": {"trigger": "advice", "delay_steps": 0, "drop_source_ticks": [], "fault_stop": False},
            "G3": {"trigger": "advice", "delay_steps": 15, "drop_source_ticks": [], "fault_stop": True,
                   "assumed_condition": True},
            "G4": {"trigger": "advice", "delay_steps": 0, "drop_source_ticks": list(range(85, 108)),
                   "fault_stop": True, "assumed_condition": True},
        },
    })
    for trial in ORDER:
        dump(root / f"configs/{trial}.json", {"trial_id": trial, "protocol_sha256": sha(root / CONFIG)})
    print(root)


def freeze(root):
    require(stored(root) == load(root / "audit/storage.json"), "SSD identity changed")
    prior = load(root / "source/source1562_scope.json")["inherited_files"]
    tree = root / PART
    config = tree / ".runtime/experiment_storage.json"
    value = load(config)
    source_before = sha(config)
    for key, rel in {"experiment_root": "", "archive_root": "archive_placeholder",
                     "ros_log_root": "ros", "maintenance_root": "runs"}.items():
        value["backends"]["ssd"][key] = str(root / rel)
    config.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    patches = {}
    allowed = {"simulation_validation/" + x for x in MODULES} | {".runtime/experiment_storage.json"}
    for relative, digest in prior.items():
        installed = tree / relative
        next_digest = sha(installed)
        if next_digest != digest:
            require(relative in allowed, "Unexpected source1562 difference: " + relative)
            base = BASE / PART / relative
            checked(base, digest)
            key = installed.name + ".patch"
            patch = "".join(difflib.unified_diff(
                base.read_text().splitlines(keepends=True), installed.read_text().splitlines(keepends=True),
                fromfile="source1562_reuse/" + relative, tofile="GRIP-01/" + relative
            ))
            (root / "source/patches" / key).write_text(patch, encoding="utf-8")
            patches[relative] = dict(baseline_sha256=digest, actual_sha256=next_digest, patch="source/patches/" + key)
    require(set(patches) == allowed and source_before == prior[".runtime/experiment_storage.json"],
            "Patch boundary unexpectedly changed")
    current = {str(tree / relative): sha(tree / relative) for relative in prior}
    for added in sorted((tree / "simulation_validation").glob("grip01_*.py")):
        current[str(added)] = sha(added)
    specs = {str(p.relative_to(root)): sha(p) for p in sorted((root / "configs").glob("*.json"))}
    dump(root / "source/execution_manifest.json", {
        "schema": 1, "kind": "simulation_validation_source_manifest", "source1562_plus_research_patch": True,
        "canonical_source_sha256": current, "configuration_hashes": specs, "patches": patches,
        "unpatched_inherited_files": len(prior) - len(patches), "production_unchanged": True,
    })


def commands(root, trial):
    base_cmd = load(root / "source/archived_fixed_close_command.json")
    args = list(base_cmd["argv"])
    require(args[:6] == ["/usr/bin/python3", "-B", "-s", "-m", "simulation_validation.a_physics_run", "run"],
            "Historical original entry differs")
    for key, value in {
        "--output": root / "runs" / trial,
        "--source-manifest": root / "source/execution_manifest.json",
        "--publication-root": root,
        "--publication-pointer": root / "runs" / ("private_" + trial) / "current.json",
    }.items():
        args[args.index(key) + 1] = str(value)
    args += ["--grip01-case", str(root / f"configs/{trial}.json")]
    return args, base_cmd["environment"]


def process(root, trial, operation):
    require(stored(root) == load(root / "audit/storage.json"), "SSD identity changed")
    require(trial in ORDER, "Unknown or unapproved study trial")
    manifest = load(root / "source/execution_manifest.json")
    for name, digest in manifest["configuration_hashes"].items():
        checked(root / name, digest)
    for item in load(root / "source/original_inputs.json")["inputs"].values():
        checked(item["path"], item["sha256"])
    prefix = ORDER[:ORDER.index(trial)]
    for dep in prefix:
        require(load(root / "evaluation" / (dep + "_gate.json"))["passed"],
                "Dependent stage failed or unverified: " + dep)
    argv, env = commands(root, trial)
    require(set(map(int, argv[argv.index("--cpus") + 1].split(","))) <= os.sched_getaffinity(0),
            "Original CPU assignment unavailable")
    publication = root / "runs" / ("private_" + trial)
    publication.mkdir(exist_ok=(operation == "run"))
    if operation == "plan":
        argv[5] = "plan"
    else:
        plan = load(root / f"logs/{trial}_plan_stdout.log")
        require(plan["operation"] == "plan" and plan["rounds"] == 1 and plan["round_sim_sec"] == 8.0
                and plan["max_wall_sec"] == 45.0 and plan["qualification_enabled"] is True
                and plan["grip01_case"]["sha256"] == sha(root / f"configs/{trial}.json"),
                "Guarded original plan not valid")
    label = trial + "_" + operation
    dump(root / f"logs/{label}_command.json", {"argv": argv, "cwd": str(root / PART), "environment": env})
    started = time.monotonic()
    with (root / f"logs/{label}_stdout.log").open("x") as out, (root / f"logs/{label}_stderr.log").open("x") as err:
        res = subprocess.run(argv, cwd=root / PART, env=env, stdout=out, stderr=err,
                             check=False, stdin=subprocess.DEVNULL)
    dump(root / f"logs/{label}_exit.json", {"returncode": res.returncode, "wall_s": time.monotonic() - started})
    print(label, res.returncode, flush=True)
    return res.returncode


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("operation", choices=["initialize", "freeze", "plan", "run"])
    p.add_argument("--trial", choices=ORDER)
    a = p.parse_args()
    if a.operation in ("initialize", "freeze"):
        (initialize if a.operation == "initialize" else freeze)(a.root)
    else:
        sys.exit(process(a.root, a.trial, a.operation))
