"""Inventory versioned thesis code and trace the original A inputs per file."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

PREFIXES = ("P3-R", "CARTON-01", "SIM-E01-01", "SIM-E02-A", "SIM-E02-B",
            "SIM-E03-A", "SIM-E04-A", "SIM-E04-B-IFACE", "SIM-E04-B-P0")
ORIGINAL = {
    "simulation_validation/a_physics_run.py": "original finite runner and launch/qualification gate",
    "simulation_validation/a_physics_worker.py": "original guarded MuJoCo step, feedback, contact and RGB-D recording",
    "simulation_validation/a_dynamic_model.py": "original A dynamic derivation, robot layout, actuators and support",
    "simulation_validation/a_model_semantics.py": "original A robot/SRDF exclusions and physics profiles",
    "simulation_validation/virtual_execution.py": "original executor trajectory handling, action cancel, STOP and HOLD",
    "simulation_validation/virtual_feedback.py": "original ROS-local virtual post-step feedback contract",
    "simulation_validation/native_moveit.py": "original MoveIt/FCL planning connection",
    "simulation_validation/experiment_runner.py": "original isolation/time/resource/report orchestration",
    "simulation_validation/trajectory_component.py": "original recorded trajectory admission and interpolation",
    "simulation_validation/closure_phase.py": "original finger closure/endpoint/advisory path",
    "simulation_validation/virtual_rgbd.py": "original virtual RGB-D and camera registration",
    "simulation_validation/live_telemetry.py": "original live RGB-D/render telemetry and clocks",
    "simulation_validation/sensor_process.py": "original separated sensor process and source times",
    "simulation_validation/production_sensor_graph.py": "original composition of virtual execution/feedback and RGB-D",
    "simulation_validation/windows_render_worker.py": "original Windows render consumer",
    "simulation_validation/windows_viewer.py": "original Windows viewer model and display",
    "simulation_validation/render_broker.py": "original rendering relay",
    "tools/mujoco_digital_twin_server.py": "original sim kernel utilities and original planning/collision utilities",
}

CATEGORIES = {
    "P3-R": "thesis pilot/replay/render code",
    "SIM-E01-01": "thesis open-loop measured visual observation and guarded research replay code",
    "SIM-E02-A": "thesis abstract tactile and label/capture adapter code",
    "SIM-E02-B": "thesis enlarged replay, sensor/label partition, visual stress and audit code",
    "SIM-E03-A": "thesis R0/M0/M1 feature-only inference and offline training/audit code",
    "SIM-E04-A": "thesis symbolic grip advisory and post-hoc audit code",
    "SIM-E04-B-IFACE": "thesis static feedback, independent supervisor and shadow journal code",
    "SIM-E04-B-P0": "thesis separate kinematics/collision/rate/permit preflight code",
}


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for block in iter(lambda: fp.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def test(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def record(root, name):
    options = sorted((root / "versions").glob(name + "_*"))
    test(len(options) == 1, "Expected a unique version for " + name)
    return options[0]


def xml_key(node):
    return (node.tag, tuple(sorted(node.attrib.items())), (node.text or "").strip(),
            tuple(xml_key(child) for child in node))


def model_sections(original, derived):
    ref, research = [ET.parse(m).getroot() for m in (original, derived)]
    results = {}
    for tag in ["compiler", "option", "default", "contact", "actuator", "equality"]:
        results[tag] = [xml_key(el) for el in ref.findall(tag)] == [xml_key(el) for el in research.findall(tag)]
    source = ref.find("worldbody")
    other = research.find("worldbody")
    results["world_except_diagnostic_target"] = (
        [xml_key(n) for n in source if n.get("name") != "diagnostic_target"] ==
        [xml_key(n) for n in other if n.get("name") != "diagnostic_target"])
    results["diagnostic_target_changed"] = (
        xml_key(source.find("body[@name='diagnostic_target']")) !=
        xml_key(other.find("body[@name='diagnostic_target']")))
    return results


def generate(project, worktree, out):
    project = project.resolve(strict=True)
    worktree = worktree.resolve(strict=True)
    thesis = {p: record(project, p) for p in PREFIXES}
    hist = project / "project/simulation/reference_scene"
    receipt = read(hist / "manifest.json")
    archived_control = read(thesis["P3-R"] / "inputs/dynamic_controls/input_manifest.json")
    original_scene_path = Path(receipt["configuration_criteria"]["path"]).parent / "scene/model.xml"
    source_root = project / "source_snapshot/active_worktree"
    asset_e01 = Path("models/SIM_E01/carton_nominal")
    asset_e02b = Path("models/SIM_E02_B/carton_proxy")
    robot_reference = hist / "model.xml"
    e01 = thesis["SIM-E01-01"]
    e02a = thesis["SIM-E02-A"]
    e02b = thesis["SIM-E02-B"]
    e03 = thesis["SIM-E03-A"]
    e04 = thesis["SIM-E04-A"]
    ifc = thesis["SIM-E04-B-IFACE"]
    p0 = thesis["SIM-E04-B-P0"]
    rows = []
    files_assigned = set()
    hash_cache = {}

    def hash_file(path):
        path = path.resolve(strict=True)
        if path not in hash_cache:
            hash_cache[path] = digest(path)
        return hash_cache[path]

    def row(stage, artifact, kind, role, source=None, evidence=None, expected=None):
        artifact = artifact.resolve(strict=True)
        test(artifact not in files_assigned, "Duplicate file row " + str(artifact))
        files_assigned.add(artifact)
        h = hash_file(artifact)
        found, state = "", "no upstream file for this research code"
        if source is not None:
            if source.is_file():
                found = hash_file(source)
                if expected is not None:
                    test(found == expected, "Frozen source receipt mismatch " + str(source))
                state = "byte-identical" if found == h else "different bytes"
            else:
                state = "unavailable"
        if kind == "EXACT_ASSET_OR_CODE_COPY":
            test(found == h, "Expected exact copy drifted: " + str(artifact))
        if project in artifact.parents:
            name = str(artifact.relative_to(project))
        elif worktree in artifact.parents:
            name = str(artifact.relative_to(worktree))
        else:
            name = str(artifact)
        rows.append(dict(stage=stage, file=name, absolute_path=str(artifact), sha256=h,
                         relationship=kind, role=role, upstream=str(source) if source else "",
                         upstream_sha256=found or expected or "", comparison=state,
                         evidence_path=str(evidence) if evidence else ""))

    row("reference A", robot_reference, "EXACT_ASSET_OR_CODE_COPY",
        "robot A model from the actual historical r1583 physics output",
        original_scene_path, hist / "manifest.json", receipt["files"]["model.xml"])
    for name, expected in receipt["files"].items():
        candidate = hist / name
        if name == "model.xml":
            continue
        row("reference A", candidate, "EXACT_ASSET_OR_CODE_COPY",
            "recorded original scene asset or initial-render artifact",
            original_scene_path.parent / name, hist / "manifest.json", expected)
    row("reference A", hist / "manifest.json", "EXACT_ASSET_OR_CODE_COPY",
        "original manifest, bounded scope not complete end-to-end grasp",
        original_scene_path.parent / "manifest.json")
    row("P3-R", thesis["P3-R"] / "inputs/dynamic_controls/actuator_inputs.npz",
        "HISTORICAL_VALUES_ADAPTED", "extract 9324 original position-command ticks and one initialization",
        Path(archived_control["source_path"]), thesis["P3-R"] / "inputs/dynamic_controls/input_manifest.json",
        archived_control["source_sha256"])
    row("P3-R", thesis["P3-R"] / "inputs/dynamic_controls/input_manifest.json",
        "THESIS_PROVENANCE", "hash and index binding for extracted trajectory")
    row("P3-R", project / "project/simulation/run_pilot.py", "THESIS_CODE",
        "new study-specific wrapper for archived-state or actual bounded replay")
    row("P3-R", project / "project/simulation/extract_replay.py", "THESIS_CODE",
        "new extraction wrapper for historical data")
    row("P3-R", project / "project/simulation/visibility.py", "THESIS_CODE",
        "study-specific offline visibility metrics")

    row("SIM-E01-01", e01 / asset_e01 / "model.xml", "A_MODEL_DERIVATIVE",
        "inherits robot and camera; research carton geometry, inertia and appearance", robot_reference,
        e01 / asset_e01 / "physics_config.json", receipt["model_sha256"])
    row("SIM-E02-B", e02b / asset_e02b / "model.xml", "EXACT_ASSET_OR_CODE_COPY",
        "compiled model reused exactly from SIM-E01, new trial controls are separate",
        e01 / asset_e01 / "model.xml")
    row("SIM-E04-B-IFACE", ifc / "models/carton_proxy/model.xml", "EXACT_ASSET_OR_CODE_COPY",
        "same carton simulation model compiled for static state readback only", e02b / asset_e02b / "model.xml")
    row("SIM-E04-B-P0", p0 / "models/carton_proxy/model.xml", "EXACT_ASSET_OR_CODE_COPY",
        "static model and collision asset bundle preserved", ifc / "models/carton_proxy/model.xml")
    for name in sorted((hist / "assets").iterdir()):
        partial = Path("assets") / name.name
        for key, root, sub, parent in [
            ("SIM-E01-01", e01, asset_e01, hist),
            ("SIM-E02-B", e02b, asset_e02b, e01 / asset_e01),
            ("SIM-E04-B-IFACE", ifc, Path("models/carton_proxy"), e02b / asset_e02b),
            ("SIM-E04-B-P0", p0, Path("models/carton_proxy"), ifc / "models/carton_proxy"),
        ]:
            value = root / sub / partial
            if value.exists():
                row(key, value, "EXACT_ASSET_OR_CODE_COPY", "unchanged original A STL geometry", parent / partial)
    for name in ("visible_surface.obj", "source_rgb_texture.png", "surface_evidence.npz",
                 "provenance.json", "static_reference_scene.xml"):
        row("SIM-E01-01", e01 / asset_e01 / name, "EXACT_ASSET_OR_CODE_COPY", "prior research carton appearance",
            thesis["CARTON-01"] / "models/carton" / name)
        row("SIM-E02-B", e02b / asset_e02b / name, "EXACT_ASSET_OR_CODE_COPY", "prior research carton appearance",
            e01 / asset_e01 / name)
    row("SIM-E01-01", e01 / asset_e01 / "frozen_controls.npz", "HISTORICAL_VALUES_ADAPTED",
        "original trajectory-derived stage holds and carton probe closure with study scope",
        thesis["P3-R"] / "inputs/dynamic_controls/actuator_inputs.npz", e01 / asset_e01 / "physics_config.json")
    row("SIM-E02-B", e02b / asset_e02b / "frozen_controls.npz", "EXACT_ASSET_OR_CODE_COPY",
        "SIM-E01 freeze carries into guarded research variants", e01 / asset_e01 / "frozen_controls.npz")
    snapshot_yolo = ("src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/"
                     "vision/yolov8_detector.py")
    row("CARTON-01/SIM-E01/e02B", thesis["CARTON-01"] / "source_snapshot/yolov8_detector.py",
        "EXACT_ASSET_OR_CODE_COPY", "original YOLO detector wrapper used by thesis",
        source_root / snapshot_yolo, e01 / "scripts/run_perception.py",
        "4323749c24eeb044df4ecbd14c379c156fc0c4382c2a392f76ea723ee00df619")
    row("SIM-E01/e02B", source_root / "carton_segment_model/best.pt",
        "DIRECT_ARCHIVED_CODE_OR_WEIGHT", "original trained single-class carton segmenter checkpoint",
        worktree / "carton_segment_model/best.pt", e01 / "scripts/run_perception.py")
    test(hash_file(source_root / "carton_segment_model/best.pt") ==
         "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6", "Unexpected original checkpoint")
    row("SIM-E02-B", e02b / "scripts/physics_fov_checked.py",
        "EXACT_ASSET_OR_CODE_COPY", "inherits thesis simulation function, no native Robot-Controller entry import",
        e01 / "scripts/physics_fov_checked.py")
    row("SIM-E02-B", e02b / "scripts/multimodal_b.py", "THESIS_ADAPTER_REUSING_THESIS_CODE",
        "uses abstract tactile v1 functions; separates contacts used offline from model-input and clocks",
        e02a / "scripts/build_observations.py", e02b / "reports/SIM-E02-B_多模态时序数据完整性报告.md")
    row("SIM-E03-A", e03 / "scripts/prepare_e03a_data.py", "THESIS_ADAPTER_REUSING_THESIS_DATA",
        "extract seven feature inputs and separate labels from sealed SIM-E02-B streams",
        e02b / "scripts/multimodal_b.py", e03 / "audit/p0_source_manifest.json")
    row("SIM-E04-A", e04 / "scripts/shadow_replay.py", "THESIS_ADAPTER_REUSING_THESIS_DATA",
        "causal E03 predictions and E02B public robot recording; symbolic advice only",
        e03 / "scripts/train_replay.py", e04 / "audit/p0_replay_source_manifest.json")
    row("SIM-E04-B-IFACE", ifc / "scripts/replay_iface.py", "THESIS_ADAPTER_REUSING_THESIS_DATA",
        "verbatim frozen advice and public state as-of join for shadow receipt",
        e04 / "scripts/shadow_replay.py", ifc / "results/archived_replay/replay_summary.json")
    for code, semantic in ORIGINAL.items():
        candidate = worktree / code
        if candidate.is_file():
            row("Robot-Controller", candidate, "ORIGINAL_CODE_AUDITED_NOT_CALLED_BY_THESIS_RUNS",
                semantic, source_root / code, project / "source_snapshot/original_repo_manifest.json")
    for key, role in CATEGORIES.items():
        root = thesis[key]
        for folder in ("scripts", "bridge", "safety"):
            for artifact in sorted((root / folder).rglob("*")):
                if artifact.suffix in {".py", ".sh", ".cpp"} and artifact.resolve() not in files_assigned:
                    row(key, artifact, "THESIS_CODE", role)
    for key, pattern in [("SIM-E03-A", "models/fold_*/R0.json"), ("SIM-E03-A", "models/fold_*/*.pt"),
                         ("SIM-E04-A", "configs/control_decision_protocol.json"),
                         ("SIM-E04-B-IFACE", "configs/*protocol.json"),
                         ("SIM-E04-B-P0", "configs/*json")]:
        for artifact in sorted(thesis[key].glob(pattern)):
            row(key, artifact, "THESIS_FROZEN_PROTOCOL_OR_MODEL", "research output or decision protocol")
    sections = model_sections(robot_reference, e01 / asset_e01 / "model.xml")
    test(all(sections.values()), "Claimed preserved structural MJCF sections changed")
    out.mkdir(parents=True, exist_ok=True)
    with (out / "thesis_file_lineage.csv").open("x", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    counts = dict(Counter(row["relationship"] for row in rows))
    with (out / "thesis_file_lineage_summary.json").open("x", encoding="utf-8") as fp:
        json.dump(dict(
            rows=len(rows), counts=counts, model_sections=sections,
            original_scene_sha256=hash_file(robot_reference),
            carton_mjcf_sha256=hash_file(e01 / asset_e01 / "model.xml"),
            original_ros_native_execution_called_in_sim_e01_e04=False,
            historical_control_source=archived_control, input_semantics="read-only exact/preserved byte comparison",
            historical_scene_capture_kind=receipt["capture_kind"],
            original_full_task_success=receipt["complete_task_end_to_end"],
        ), fp, ensure_ascii=False, indent=2); fp.write("\n")
    print("Source origin audit", len(rows), "unique files,", counts)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--project", type=Path, required=True)
    p.add_argument("--worktree", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    generate(a.project, a.worktree, a.output)
