"""Storage, provenance and common I/O for the VT-01 diagnostic release."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

SSD = Path("/home/zhuyupei/ssd_data")
VERSIONS = SSD / "大论文/E01_P0-P3_20261116/versions"
REPO = Path("/home/zhuyupei/alicia_wa_full")
PUBLISHED = {
    "E02B": "SIM-E02-B_20261118T082354Z_1ba6ab",
    "E03A": "SIM-E03-A_20261118T094311Z_fcba0b",
    "E01": "SIM-E01-01_20261118T043732Z_87707d",
    "GRIP": "SIM-E04-B-GRIP-01_20261119T015908Z_784150",
    "REUSE": "SIM-REUSE-01_20261119T012026Z_3b8ebc",
    "CARTON01": "CARTON-01_20261118T012933Z_fba230",
    "CARTON02": "CARTON-02_20261118T022156Z_a42072",
    "CARTON03": "CARTON-03_20261118T031827Z_1f0e8b",
    "E04A": "SIM-E04-A_20261118T101611Z_abd829",
}
SRC = {label: VERSIONS / name for label, name in PUBLISHED.items()}
UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def read_rows(path):
    with Path(path).open(encoding="utf-8") as handle:
        for row in handle:
            if row.strip():
                yield json.loads(row)


def dump(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")


def csv_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def storage(root):
    require(root.parent == VERSIONS and root.name.startswith("SIM-E03-B-VT-01_"), "Unexpected output scope")
    rows = subprocess.check_output(["findmnt", "-J", "-T", str(VERSIONS), "-o", "TARGET,SOURCE,FSTYPE,UUID,MAJ:MIN"])
    device, = json.loads(rows)["filesystems"]
    require(device["target"] == str(SSD) and device["uuid"] == UUID and device["fstype"] == "ext4",
            "The selected SSD mount is unavailable")
    return device


def protected():
    sources = {}
    for label, src in SRC.items():
        for path in (src / "SHA256SUMS", *sorted(src.glob("*manifest.json"))):
            if path.is_file():
                sources[str(path)] = sha(path)
    worktrees = {}
    for tree in (REPO, REPO / ".worktrees/protocol-v3-upgrade"):
        command = ["git", "--no-optional-locks", "-C", str(tree)]
        worktrees[str(tree)] = {
            "head": subprocess.check_output(command + ["rev-parse", "HEAD"], text=True).strip(),
            "tracked_diff_sha256": hashlib.sha256(subprocess.check_output(
                command + ["diff", "--binary", "--no-ext-diff", "HEAD", "--"]
            )).hexdigest(),
        }
    return {"prior_manifests": sources, "production": worktrees}


class Frozen:
    def __init__(self):
        self.inventories = {}
        self.available = {}

    def confirm(self, path):
        path = Path(path).resolve(strict=True)
        if str(path) in self.available:
            return self.available[str(path)]
        found = [p for p in SRC.values() if p in path.parents]
        if found:
            release = found[0]
            if release not in self.inventories:
                sums = release / "SHA256SUMS"
                self.inventories[release] = dict(line.split("  ", 1)[::-1] for line in sums.read_text().splitlines())
            archived = self.inventories[release].get(str(path.relative_to(release)))
        else:
            archived = None
        digest = sha(path)
        require(archived is None or archived == digest, "Frozen input content changed: " + str(path))
        value = {"path": str(path), "sha256": digest, "archive_digest_compared": archived is not None}
        self.available[str(path)] = value
        return value

    def path(self, label, rel):
        path = SRC[label] / rel
        self.confirm(path)
        return path


def init(root):
    mount = storage(root)
    require(shutil.disk_usage(VERSIONS).free >= 8 * 1024**3, "Insufficient SSD space for source data")
    root.mkdir(exist_ok=False)
    for name in ("datasets", "configs", "scripts", "results", "audit", "reports", "figures",
                 "figures/thesis_png", "figures/thesis_pdf", "screenshots", "videos", "logs"):
        (root / name).mkdir()
    dump(root / "audit/storage.json", mount)
    dump(root / "audit/protection_start.json", protected())
    provenance = "configs/control_decision_protocol.json"
    frozen = Frozen()
    old = read(frozen.path("E04A", provenance))
    dump(root / "configs/diagnostic_protocol.json", {
        "schema": 1, "scope": "archived observations, diagnostic candidate assessment only",
        "visual_time_age_candidate_s": old["timing"]["visual_max_source_age_s"],
        "tactile_age_s": old["timing"]["tactile_max_source_age_s"],
        "clock_prior_source": frozen.confirm(SRC["E04A"] / provenance),
        "visual_age_sweep_s": [0.06, 0.20, 0.40, 1.0, 4.0],
        "age_sweep_scope": "descriptive same-source history; not current detections or final parameters",
        "decision_interval_s": old["timing"]["decision_tick_s"],
        "positive_visual_depth_score_candidate": 0.5,
        "depth_score_prior_source": frozen.confirm(SRC["E02B"] / "reports/SIM-E02-B_动态YOLO正负例验证.md"),
        "no_new_final_weights_or_visual_thresholds": True,
        "offline_prediction_completion_not_observed": True,
        "ground_truth_in_features": False,
        "legacy_render_content_retained": True,
    })
    print(root)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True, type=Path)
    init(p.parse_args().root)
