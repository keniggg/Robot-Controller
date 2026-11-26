"""Initialize and protect the SSD research-only P0 release."""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys

SSD = Path("/home/zhuyupei/ssd_data")
PROJECT = SSD / "大论文/E01_P0-P3_20261116"
VERSIONS = PROJECT / "versions"
PRODUCTION = Path("/home/zhuyupei/alicia_wa_full")
IFACE = VERSIONS / "SIM-E04-B-IFACE_20261118T154446Z_1fdf3f"
E04A = VERSIONS / "SIM-E04-A_20261118T101611Z_abd829"
E03A = VERSIONS / "SIM-E03-A_20261118T094311Z_fcba0b"
E02B = VERSIONS / "SIM-E02-B_20261118T082354Z_1ba6ab"
ATTACHMENT = Path("/home/zhuyupei/.codex/attachments/e91e0da6-52db-4c7d-b054-afd02f1ac0a0/已粘贴的文本.txt")
BUNDLE_SHA = "8ca4b71d7babe06a29414deaabdc3388550678127aafec7ab1cdf30aadff4b73"
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def now():
    return dt.datetime.now(dt.timezone.utc)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, data):
    with Path(path).open("x", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write("\n")


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def storage():
    fields = ["TARGET", "SOURCE", "FSTYPE", "UUID", "MAJ:MIN"]
    raw = subprocess.check_output(["findmnt", "-J", "-T", str(VERSIONS), "-o", ",".join(fields)])
    target, = json.loads(raw)["filesystems"]
    require(Path(target["target"]) == SSD and target["uuid"] == SSD_UUID, "SSD mount identity changed")
    return target


def check_root(root):
    require(root.parent == VERSIONS and root.name.startswith("SIM-E04-B-P0_"),
            "Release must be a new SSD independent version")
    return storage()


def git_digest(args):
    result = subprocess.run(["git", "--no-optional-locks", "-C", str(PRODUCTION), *args],
                            check=True, stdout=subprocess.PIPE)
    return hashlib.sha256(result.stdout).hexdigest()


def listed_hashes(release):
    result = {}
    for line in (release / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, path = line.split("  ", 1)
        result[path] = digest
    return result


def protection():
    protected = {str(ATTACHMENT): sha(ATTACHMENT)}
    for release, criterion in (
        (IFACE, lambda p: True),
        (E04A, lambda p: not p.startswith("videos/")),
        (E03A, lambda p: p.startswith("models/") or "manifest" in p),
        (E02B, lambda p: p.startswith("models/") or "manifest" in p),
    ):
        protected[str(release / "SHA256SUMS")] = sha(release / "SHA256SUMS")
        for relative, expected in listed_hashes(release).items():
            if criterion(relative):
                path = release / relative
                require(sha(path) == expected, "Prior hash mismatch: " + str(path))
                protected[str(path)] = expected
    prior = load(IFACE / "results/model_actuator_audit.json")
    for path, expected in prior["source_files_sha256"].items():
        require(sha(path) == expected, "Model source lineage changed: " + path)
        protected[path] = expected
    return {
        "archived_files": dict(sorted(protected.items())),
        "production_head": subprocess.check_output(
            ["git", "--no-optional-locks", "-C", str(PRODUCTION), "rev-parse", "HEAD"], text=True
        ).strip(),
        "production_tracked_status_sha256": git_digest(["status", "--porcelain=v1", "-uno"]),
        "production_worktree_diff_sha256": git_digest(["diff", "--no-ext-diff", "--binary", "HEAD", "--"]),
    }


def initialize(root):
    device = check_root(root)
    free = shutil.disk_usage(VERSIONS).free
    require(free > 100 * 1024**2, "Insufficient space for the model and audit")
    root.mkdir(exist_ok=False)
    for directory in ("scripts", "safety", "kinematics", "collision", "certificates", "tests",
                      "configs", "results", "audit", "figures/thesis_png", "figures/thesis_pdf",
                      "figures/source", "reports", "logs", "source_snapshot", "models"):
        (root / directory).mkdir(parents=True)
    save(root / "audit/storage_binding.json", {
        "backend": "ssd", "device": device, "root": str(root), "available_bytes": free,
        "checked_at_utc": now().isoformat(), "isolated_release": True,
    })
    start = protection()
    save(root / "audit/protection_start.json", start)
    model = load(IFACE / "results/model_actuator_audit.json")
    require(model["bundle_sha256"] == BUNDLE_SHA, "Unexpected frozen model hash")
    model_dir = root / model["copied_xml"]
    model_dir = model_dir.parent
    source = (IFACE / model["copied_xml"]).parent
    for relative, digest in model["bundle_files"].items():
        destination = model_dir / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        require(sha(source / relative) == digest, "Frozen asset mismatch")
        shutil.copyfile(source / relative, destination)
        require(sha(destination) == digest and destination.stat().st_nlink == 1, "Invalid model copy")
    shutil.copyfile(ATTACHMENT, root / "source_snapshot/task.md")
    save(root / "audit/environment.json", {
        "python": sys.version, "executable": sys.executable, "platform": platform.platform(),
        "available_cpu_count": len(os.sched_getaffinity(0)),
        "load_average": list(os.getloadavg()), "numerical_threads_per_worker": 1,
    })
    print(f"{root} | {len(start['archived_files'])} protected read-only files")


def freeze(root):
    check_root(root)
    files = {}
    for base in ("scripts", "safety", "tests", "configs", "models", "source_snapshot"):
        for path in sorted((root / base).rglob("*")):
            if path.is_file():
                require(not path.is_symlink(), "Unexpected link in freeze")
                files[str(path.relative_to(root))] = sha(path)
    save(root / "audit/design_freeze.json", {"files": files, "checked_at_utc": now().isoformat(),
         "physical_stepping": False, "actuator_write": False, "hardware_connections": False})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["initialize", "freeze"])
    parser.add_argument("--root", required=True, type=Path)
    args = parser.parse_args()
    (initialize if args.action == "initialize" else freeze)(args.root)
