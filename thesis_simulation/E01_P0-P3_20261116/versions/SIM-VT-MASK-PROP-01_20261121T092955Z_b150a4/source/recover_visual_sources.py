"""Recover the visual consumer and precise source bytes from formal CONTACT evidence."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import shutil


PARENT = "SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508"
RAW = "raw/contact_attempt_001"
VISION = RAW + "/vision"
CONFIG = "configs/observation_vision.json"
COPIED_DEPS = {
    "tracker": "tracking_algorithms.py",
    "tracker_config": "tracking_frozen.json",
    "quality": "quality_gate.py",
    "quality_config": "quality_protocol.json",
    "detector_code": "run_perception.py",
    "detector_wrapper": "yolov8_detector.py",
    "archived_detector_registry": "frozen_frame_and_roi_plan.json",
}
EXECUTED = ("tracker", "quality", "detector_code", "detector_wrapper")


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def write(path, record):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def checksums(parent):
    return dict((p, h) for h, p in
                (line.split("  ", 1) for line in
                 (parent / "SHA256SUMS").read_text(encoding="utf-8").splitlines()))


def source_imports(path):
    out = []
    for stmt in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(stmt, ast.Import):
            out.extend({"line": stmt.lineno, "name": x.name, "type": "import"} for x in stmt.names)
        if isinstance(stmt, ast.ImportFrom):
            out.append({"line": stmt.lineno, "name": stmt.module, "level": stmt.level, "type": "from"})
    return sorted(out, key=lambda row: row["line"])


def recover(root, parent):
    versions = parent.parent
    listed = checksums(parent)
    receipts = {}
    mapped = {}
    snapshot = root / "source_snapshot/frozen_visual"
    snapshot.mkdir(parents=True, exist_ok=True)
    audit = root / "audit"
    audit.mkdir(parents=True, exist_ok=True)

    def bind_parent(relative):
        path = (parent / relative).resolve(strict=True)
        assert parent in path.parents and sha(path) == listed[relative], relative
        receipts[relative] = {"version": parent.name, "relative_path": relative, "sha256": listed[relative]}
        return path

    cfgp = bind_parent(CONFIG)
    raw_boot = bind_parent(RAW + "/combined_bootstrap.json")
    import_receipt = bind_parent(RAW + "/imports.3.json")
    isolate = bind_parent(RAW + "/isolation_result.json")
    runtime_seal = read(isolate)
    execution = read(import_receipt)
    cfg, boot = read(cfgp), read(raw_boot)
    assert runtime_seal["passed"] and execution["complete"] and not execution["violations"]
    assert boot["vision_config_sha256"] == sha(cfgp)
    execs = {x["path"]: x for x in execution["sources"]
             if x["label"] == "exec" and x.get("expected_sha256") == x["sha256"]}
    important = (
        bind_parent(VISION + "/vision_summary.json"),
        bind_parent(VISION + "/sequence_reset.json"),
        bind_parent("audit/contact_attempt_001_source_manifest.json"),
    )
    execution_manifest = read(important[2])
    locked = execution_manifest["canonical_source_sha256"]
    adapter = bind_parent("source/worktree/simulation_validation/observation_pilot_vision.py")
    assert execs[str(adapter)]["sha256"] == sha(adapter)
    shutil.copyfile(adapter, snapshot / adapter.name)
    for label, relative in COPIED_DEPS.items():
        claim = cfg["dependencies"][label]
        origin = Path(claim["path"]).resolve(strict=True)
        assert versions in origin.parents and claim["sha256"] == sha(origin) == locked[str(origin)], label
        if label in EXECUTED:
            assert str(origin) in execs and execs[str(origin)]["sha256"] == claim["sha256"], label
        target = snapshot / relative
        shutil.copyfile(origin, target)
        assert sha(target) == claim["sha256"]
        mapped[label] = {
            "snapshot_path": target.relative_to(root).as_posix(), "sha256": claim["sha256"],
            "original_path_relative_versions": origin.relative_to(versions).as_posix(),
            "actual_import_path": str(origin) if label in EXECUTED else None,
            "scope": "frozen executed byte identity" if label in EXECUTED else "frozen configuration identity",
        }
    for p in (cfgp, raw_boot, import_receipt, isolate, *important[:2]):
        target = snapshot / p.name
        shutil.copyfile(p, target)
        assert sha(target) == sha(p)
    mapped["adapter"] = {"snapshot_path": (snapshot / adapter.name).relative_to(root).as_posix(),
                         "sha256": sha(adapter), "original_path_relative_versions": adapter.relative_to(versions).as_posix(),
                         "actual_import_path": str(adapter), "scope": "frozen executed byte identity"}
    for relative in (VISION + "/frames.jsonl", VISION + "/detections.jsonl", VISION + "/tracking_q1.jsonl",
                     RAW + "/observation_result.json", "supervision/visible_frames.jsonl"):
        bind_parent(relative)
    own = {}
    for label in ("tracker", "quality"):
        deps = source_imports(root / mapped[label]["snapshot_path"])
        assert {x["name"] for x in deps} <= {"dataclasses", "math", "cv2", "numpy"}, label
        own[label] = deps
    replay_runtime = {}
    for module in ("numpy", "cv2"):
        runtime = boot["module_origins"][module]
        assert sha(Path(runtime["file"])) == runtime["sha256"]
        replay_runtime[module] = runtime
    original_only = {key: boot["module_origins"][key] for key in ("mujoco", "torch", "ultralytics")}
    receipt = {
        "status": "PASS", "source_scope": "sealed CONTACT actual execution bound to config, module exec audit and worker boot",
        "source_records": mapped, "parent_receipts": receipts,
        "parent_checksums_sha256": sha(parent / "SHA256SUMS"),
        "owned_recursive_dependencies": {"scope": "no project-level imports in tracker or gate; original consumer, historical detector handoff and wrapper copied", "static_imports": own},
        "bootstrap_runtime_identity": replay_runtime, "archived_only_not_loaded_for_replay": original_only,
        "python_executable": boot["python_executable"], "python_version": boot["python_version"],
        "vision_config_original_sha256": sha(cfgp),
        "input_data_location": {"versions_root": str(versions), "version": parent.name,
                                "raw_relative": RAW, "vision_relative": VISION},
        "original_detector_checkpoint": {"sha256": cfg["dependencies"]["weights"]["sha256"], "replay_loads_weights": False},
        "no_new_yolo_calls": True, "no_new_render": True, "no_new_physics": True,
    }
    write(audit / "visual_source_recovery.json", receipt)
    print(json.dumps({k:receipt[k] for k in ("status","owned_recursive_dependencies","bootstrap_runtime_identity")}, ensure_ascii=False))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True, type=Path)
    p.add_argument("--parent", type=Path)
    a = p.parse_args()
    root = a.root.resolve(strict=True)
    recover(root, (a.parent or root.parent / PARENT).resolve(strict=True))
