"""Freeze the historical input scope before starting any CARTON-02 analysis."""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import uuid

BASE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
PRIOR = BASE / "versions/CARTON-01_20261118T012933Z_fba230"
P3R = BASE / "versions/P3-R_20261117_161035Z_f0056b"
REPO = Path("/home/zhuyupei/alicia_wa_full")
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def mount(path):
    state = json.loads(subprocess.check_output(
        ["findmnt", "-J", "-T", str(path), "-o", "TARGET,SOURCE,FSTYPE,UUID,OPTIONS"],
        cwd="/tmp", text=True))["filesystems"][0]
    if (state["uuid"] != SSD_UUID or state["fstype"] != "ext4"
            or state["target"] != "/home/zhuyupei/ssd_data" or "rw" not in state["options"].split(",")):
        raise RuntimeError("SSD identity or writable mount check failed")
    return state


def repo_state():
    env = dict(os.environ, GIT_OPTIONAL_LOCKS="0")
    return {key: subprocess.check_output(["git", "-C", str(REPO), *command], env=env, cwd="/tmp", text=True)
            for key, command in [
                ("commit", ["rev-parse", "HEAD"]),
                ("status", ["status", "--porcelain=v1", "--untracked-files=normal"]),
            ]}


def freeze(root, attachment):
    protected = {}

    def add(path, scope, expected=None):
        path = Path(path)
        actual = sha(path)
        if expected is not None and actual != expected:
            raise ValueError(f"Historical hash mismatch: {path}")
        protected[str(path)] = {"scope": scope, "sha256": actual, "bytes": path.stat().st_size}

    prior_manifest = read_json(PRIOR / "carton_experiment_manifest.json")
    for path, expected in sorted(prior_manifest["files"].items()):
        add(PRIOR / path, "CARTON-01 manifest member", expected)
    for filename in ("carton_experiment_manifest.json", "SHA256SUMS"):
        add(PRIOR / filename, "CARTON-01 chain root")
    for project_root, scope in ((BASE, "P0-P3 parent anchor"), (P3R, "P3-R anchor")):
        files = [project_root / name for name in ("experiment_manifest.json", "figure_manifest.json", "data_lineage.csv")]
        for pattern in ("*.md", "*.json"):
            files.extend(sorted((project_root / "reports").glob(pattern)))
        for path in files:
            add(path, scope)
    selected = BASE / "camera_history/inventory/selected_copy_manifest.json"
    add(selected, "selected historic input provenance")
    for row in read_json(selected)["files"]:
        add(row["source_path"], "Historical RGB-D raw/source", row["sha256"])
        add(BASE / row["copy_path"], "P0-P3 frozen RGB-D copy", row["sha256"])
    for path in [
        BASE / "project/simulation/reference_scene/model.xml",
        BASE / "camera_history/quality_analysis/history_masks/rectification_support.npz",
        BASE / "source_snapshot/active_worktree/carton_segment_model/best.pt",
        REPO / "src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp",
    ]:
        add(path, "additional input anchor")
    source = root / "source_snapshot"
    shutil.copyfile(attachment, source / "任务原文.txt")
    write_json(source / "frozen_inputs.json", {"prior": str(PRIOR), "parent": str(BASE),
        "P3R": str(P3R), "count": len(protected), "sources": protected, "repository": repo_state()})


def verify(root):
    mounted = mount(root)
    saved = read_json(root / "source_snapshot/storage_binding.json")
    keys = ("target", "source", "fstype", "uuid")
    if any(saved["mount"][k] != mounted[k] for k in keys):
        raise RuntimeError("Storage binding changed")
    if shutil.disk_usage(root).free < 1024 ** 3:
        raise RuntimeError("Insufficient free space within verified SSD")
    if root.resolve().parent != BASE / "versions" or not root.name.startswith("CARTON-02_"):
        raise ValueError("CARTON-02 SSD root required")
    return saved


def main(attachment):
    now = dt.datetime.now(dt.timezone.utc)
    versions = BASE / "versions"
    mnt = mount(versions)
    if shutil.disk_usage(versions).free < 2 * 1024 ** 3:
        raise RuntimeError("Insufficient free space on SSD")
    root = versions / ("CARTON-02_" + now.strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:6])
    root.mkdir()
    for child in ("source_snapshot", "reports", "logs", "scripts", "results", "figures", "screenshots",
                  "datasets", "annotations"):
        (root / child).mkdir()
    write_json(root / "source_snapshot/storage_binding.json", {"selected_backend": "ssd", "mount": mnt,
        "root": str(root), "free_bytes": shutil.disk_usage(root).free, "created_utc": now.isoformat(),
        "host_platform": platform.platform(), "CPU_affinity_count": len(os.sched_getaffinity(0)),
        "load_average": os.getloadavg(), "disk_usage": shutil.disk_usage(root)._asdict()})
    shutil.copyfile(__file__, root / "scripts/scope.py")
    print(str(root), flush=True)
    freeze(root, attachment)
    print(read_json(root / "source_snapshot/frozen_inputs.json")["count"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--attachment", type=Path, required=True)
    main(p.parse_args().attachment)
