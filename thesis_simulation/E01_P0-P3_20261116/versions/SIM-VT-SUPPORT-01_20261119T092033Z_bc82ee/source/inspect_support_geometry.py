#!/usr/bin/env python3
"""Compare frozen support-plane geometry and archived native FCL output at zero integration steps."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

import numpy as np

RAW_BODY_PAIR_FILTER = (
    "https://github.com/google-deepmind/mujoco/blob/3.2.3/"
    "src/engine/engine_collision_driver.c#L135-L150"
)


def hash_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def ref(path):
    return {"path": str(path.resolve(strict=True)), "sha256": hash_file(path)}


def read_json(path):
    return json.loads(path.read_bytes())


def verified(item):
    path = Path(item["path"])
    if item["sha256"] != hash_file(path):
        raise ValueError(f"Frozen reference differs for {path}")
    return path


def stl_triangles(path):
    blob = path.read_bytes()
    count, = struct.unpack_from("<I", blob, 80)
    if len(blob) != 84 + 50 * count:
        raise ValueError("Expected exact binary STL triangle layout")
    row = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(blob, dtype=row, count=count, offset=84)["vertices"].astype(np.float64)


def unit_plane(plane, transform):
    normal = transform[:3, :3] @ plane[:3]
    normal /= np.linalg.norm(normal)
    origin = transform[:3, 3] - normal * plane[3] / np.linalg.norm(plane[:3])
    return normal, origin


def archive_geometry(bind):
    fcl = bind / "plans/native_fcl_01/native"
    fcl_diagnostic = bind / "plans/fcl_pair_diagnostic"
    provenance_path = fcl / "provenance.json"
    diagnostic_provenance_path = fcl_diagnostic / "diagnostic_provenance.json"
    provenance = read_json(provenance_path)
    diagnostic_provenance = read_json(diagnostic_provenance_path)
    urdf_path = verified(diagnostic_provenance["robot"])
    srdf_path = verified(diagnostic_provenance["srdf"])
    original_urdf_path = verified(provenance["robot"])
    original_base_path = verified(provenance["assets"]["base_link.STL"])
    robot = ET.parse(urdf_path).getroot()
    raw_robot = ET.parse(original_urdf_path).getroot()
    base = robot.find("link[@name='base_link']")
    collision, = base.findall("collision")
    origin = collision.find("origin")
    mesh = collision.find("geometry/mesh")
    pose = {field: [float(value) for value in origin.get(field).split()] for field in ("xyz", "rpy")}
    scale = np.array([float(value) for value in mesh.get("scale", "1 1 1").split()])
    asset = urlparse(mesh.get("filename"))
    if asset.scheme != "file" or asset.netloc or pose != {"xyz": [0., 0., 0.], "rpy": [0., 0., 0.]}:
        raise ValueError("Expected archive's originally checked identity collision origin and file URI")
    mesh_path = Path(unquote(asset.path))
    original_collision = raw_robot.find("link[@name='base_link']/collision")
    if original_collision.find("origin").attrib != origin.attrib:
        raise ValueError("Runtime base collision origin differs from original URDF")
    srdf = ET.parse(srdf_path).getroot()
    virtual_joint = srdf.find("virtual_joint[@child_link='base_link']")
    if virtual_joint.attrib != {"name": "world_joint", "type": "fixed",
                                 "parent_frame": "world", "child_link": "base_link"}:
        raise ValueError("World/base fixed joint scope changed")
    base_acm = [row.attrib for row in srdf.findall("disable_collisions") if "base_link" in row.attrib.values()]
    if any(joint.find("child[@link='base_link']") is not None for joint in robot.findall("joint")):
        raise ValueError("base_link unexpectedly has URDF parent")
    query_log = fcl / "queries.jsonl"
    with query_log.open() as stream:
        row, = [json.loads(line) for line in stream]
    query = row["request"]
    support, = [item for item in query["objects"] if item["type"] == "plane"]
    target, = [item for item in query["objects"] if item["type"] == "box"]
    plane = np.array(support["plane"])
    transform = np.array(support["transform"]).reshape(4, 4)
    normal, plane_origin = unit_plane(plane, transform)
    if not (np.array_equal(normal, [0., 0., 1.]) and np.array_equal(plane_origin, [0., 0., 0.])):
        raise ValueError("Expected matched carton ground plane")
    if not np.array_equal(scale, [1., 1., 1.]):
        raise ValueError("Expected no base collision scaling")
    diagnostic_query = verified(diagnostic_provenance["query"])
    diagnostic_result = verified(diagnostic_provenance["result"])
    if read_json(diagnostic_query)["support_plane"] != support["plane"]:
        raise ValueError("Contact diagnostic query uses a different support plane")
    diagnostic_state, = read_json(diagnostic_result)["states"]
    return {
        "source_refs": [ref(path) for path in [
            provenance_path, diagnostic_provenance_path, original_urdf_path,
            urdf_path, srdf_path, original_base_path, mesh_path, query_log,
            diagnostic_query, diagnostic_result,
        ]],
        "mesh_path": mesh_path,
        "original_base_path": original_base_path,
        "native_query": query,
        "native_result": row["result"],
        "target": target,
        "support": support,
        "world_normal": normal,
        "world_origin": plane_origin,
        "collision_origin": pose,
        "collision_scale": scale.tolist(),
        "virtual_joint": virtual_joint.attrib,
        "base_acm": base_acm,
        "diagnostic_state": diagnostic_state,
    }


def raw_mesh_audit(path, normal, origin, diagnostic_state):
    triangles = stl_triangles(path)
    vertices = triangles.reshape(-1, 3)
    signed = (vertices - origin) @ normal
    lowest = float(signed.min())
    low_mask = signed == lowest
    depths = [float(row["depth_m"]) for row in diagnostic_state["contacts"]]
    ratio = lowest.as_integer_ratio()
    low_z32 = np.float32(lowest)
    return {
        "triangle_count": int(len(triangles)),
        "vertex_count_with_multiplicity": int(len(vertices)),
        "axis_aligned_min_m": vertices.min(axis=0).tolist(),
        "axis_aligned_max_m": vertices.max(axis=0).tolist(),
        "lowest_signed_distance_m": lowest,
        "lowest_float_as_hex": lowest.hex(),
        "lowest_float32_little_endian_hex": struct.pack("<f", low_z32).hex(),
        "lowest_float_as_integer_ratio": list(ratio),
        "lowest_layer_unique_vertices": int(len(np.unique(vertices[low_mask], axis=0))),
        "lowest_layer_vertices_with_multiplicity": int(np.count_nonzero(low_mask)),
        "triangles_all_vertices_at_lowest_level": int(np.count_nonzero(np.all(low_mask.reshape(-1, 3), axis=1))),
        "lowest_layer_xy_bounds_m": [vertices[low_mask, :2].min(axis=0).tolist(),
                                      vertices[low_mask, :2].max(axis=0).tolist()],
        "next_signed_value_m": float(signed[~low_mask].min()),
        "vertex_count_strictly_below_plane": int(np.count_nonzero(signed < 0.)),
        "vertex_count_exactly_on_plane": int(np.count_nonzero(signed == 0.)),
        "triangle_count_straddling_plane": int(np.count_nonzero(
            (signed.reshape(-1, 3).min(axis=1) < 0.) & (signed.reshape(-1, 3).max(axis=1) > 0.))),
        "archived_fcl_depths_m": depths,
        "archived_fcl_pair_set": sorted({(row["first"], row["second"]) for row in diagnostic_state["contacts"]}),
        "max_abs_fcl_depth_minus_raw_mesh_overlap_m": float(max(abs(depth + lowest) for depth in depths)),
        "conclusion": "Significant digits and low layer quantify overlap in the archived mesh. Nominal design or export intent requires independent evidence.",
    }


def mujoco_snapshot(scene, mj):
    model_path = scene / "model.xml"
    manifest_path = scene / "manifest.json"
    frames_path = scene / "frames.json"
    manifest = read_json(manifest_path)
    if manifest["model_sha256"] != hash_file(model_path):
        raise ValueError("Manifest model mismatch")
    for relative in ("assets/base_link.STL", "frames.json", "model.xml"):
        if manifest["files"][relative] != hash_file(scene / relative):
            raise ValueError(f"Frozen scene file mismatch: {relative}")
    initial_frame, = read_json(frames_path)
    if initial_frame["real_mj_step_calls"] or initial_frame["simulation_time_sec"] != 0.:
        raise ValueError("Expected exact zero-step frame")
    model = mj.MjModel.from_xml_path(str(model_path))
    data = mj.MjData(model)
    mj.mj_setState(model, data, np.array(initial_frame["state"]), manifest["state_spec"])
    mj.mj_forward(model, data)
    if data.time != 0. or np.any(data.warning.number):
        raise ValueError("Forward advanced time or produced warnings")
    return model, data, [ref(path) for path in (model_path, manifest_path, frames_path, scene / "assets/base_link.STL")]


def mujoco_geometry(mj, model, data, scene, fcl):
    base_mesh = model.mesh("base_link").id
    mesh_geoms = np.flatnonzero((model.geom_dataid == base_mesh) & (model.geom_type == mj.mjtGeom.mjGEOM_MESH))
    base_collision, = [int(index) for index in mesh_geoms if model.geom_contype[index] or model.geom_conaffinity[index]]
    base_display, = [int(index) for index in mesh_geoms if not model.geom_contype[index] and not model.geom_conaffinity[index]]
    support = model.geom("detected_support_plane").id
    target = model.geom("target_obb").id
    origin = data.geom_xpos[support]
    normal = data.geom_xmat[support].reshape(3, 3)[:, 2]
    if not (np.array_equal(origin, fcl["world_origin"]) and np.array_equal(normal, fcl["world_normal"])):
        raise ValueError("MuJoCo and MoveIt support geometry differ")
    target_pose = np.asarray(fcl["target"]["transform"]).reshape(4, 4)
    if not (np.allclose(data.geom_xpos[target], target_pose[:3, 3], atol=1e-15, rtol=0.)
            and np.allclose(data.geom_xmat[target].reshape(3, 3), target_pose[:3, :3], atol=1e-15, rtol=0.)
            and np.array_equal(2 * model.geom_size[target], fcl["target"]["size"])):
        raise ValueError("MuJoCo and MoveIt carton geometric inputs differ")
    actuator_q = data.qpos[model.jnt_qposadr[model.actuator_trnid[:, 0]]]
    if not (np.array_equal(actuator_q[:6], fcl["native_query"]["start"])
            and actuator_q[7] == fcl["native_query"]["right_finger_position_m"]):
        raise ValueError("MuJoCo and MoveIt initial joint inputs differ")
    start = int(model.mesh_vertadr[base_mesh])
    end = start + int(model.mesh_vertnum[base_mesh])
    compiled = (
        model.mesh_vert[start:end].astype(float) @ data.geom_xmat[base_collision].reshape(3, 3).T
        + data.geom_xpos[base_collision]
    )
    signed = (compiled - origin) @ normal
    witness = np.zeros(6)
    geom_distance = float(mj.mj_geomDistance(model, data, base_collision, support, .01, witness))
    xml = ET.parse(scene / "model.xml").getroot()
    active_contacts = []
    for contact in data.contact:
        active_contacts.append({
            "geom_ids": [int(contact.geom1), int(contact.geom2)],
            "geom_names": [model.geom(geom).name for geom in [contact.geom1, contact.geom2]],
            "signed_distance_m": float(contact.dist),
            "normal_first_to_second": contact.frame[:3].tolist(),
            "contact_point_world_m": contact.pos.tolist(),
        })
    roles = {}
    for role, index in {"display_base": base_display, "collision_base": base_collision,
                        "support_plane": support, "target_box": target}.items():
        body = int(model.geom_bodyid[index])
        roles[role] = {
            "geom_id": index, "body_id": body, "body": model.body(body).name,
            "weld_id": int(model.body_weldid[body]), "mocap_id": int(model.body_mocapid[body]),
            "body_dof_count": int(model.body_dofnum[body]),
            "contype": int(model.geom_contype[index]), "conaffinity": int(model.geom_conaffinity[index]),
        }
    return {
        "roles": roles,
        "plane_origin_world_m": origin.tolist(),
        "plane_normal_world": normal.tolist(),
        "joint_inputs_match_native": True,
        "carton_inputs_match_native": True,
        "collision_bitmasks_permit_base_support": bool(
            model.geom_contype[base_collision] & model.geom_conaffinity[support]
            or model.geom_contype[support] & model.geom_conaffinity[base_collision]),
        "same_weld_filter_applies": roles["collision_base"]["weld_id"] == roles["support_plane"]["weld_id"],
        "source_same_weld_filter": RAW_BODY_PAIR_FILTER,
        "explicit_exclusions": [element.attrib for element in xml.findall("contact/exclude")],
        "ordered_numerical_contacts": active_contacts,
        "compiled_mesh_vertex_count": len(compiled),
        "compiled_mesh_vertices_below_plane": int(np.count_nonzero(signed < 0.)),
        "compiled_mesh_min_signed_distance_m": float(signed.min()),
        "compiled_mesh_lowest_vertex_world_m": compiled[int(np.argmin(signed))].tolist(),
        "mj_geomDistance_base_support_diagnostic_m": geom_distance,
        "mj_geomDistance_witness_base_then_plane_world_m": witness.reshape(2, 3).tolist(),
        "base_support_contact_in_forward": any(set(row["geom_ids"]) == {base_collision, support} for row in active_contacts),
        "warnings": data.warning.number.tolist(),
        "sim_time_s": float(data.time),
        "mj_forward_calls": 1,
        "mj_step_calls": 0,
        "render_calls": 0,
    }


def audit_historical(root, current_base, native_source):
    scene = root / "physics/scene"
    model_path = scene / "model.xml"
    base_path = scene / "assets/base_link.STL"
    native = root / "physics/production_graph/native_moveit"
    support = ET.parse(model_path).find(".//body[@name='detected_support']")
    queries = native / "queries.jsonl"
    provenance = native / "provenance.json"
    detail = read_json(provenance)
    counts, objects = Counter(), Counter()
    with queries.open() as stream:
        for line in stream:
            row = json.loads(line)
            request = row["request"]
            counts[request["operation"]] += 1
            objects.update((item["type"], item["id"]) for item in request.get("objects", []))
    return {
        "source_refs": [ref(path) for path in [root / "plan.json", model_path, base_path, queries, provenance]],
        "base_mesh_byte_identical_to_carton": hash_file(base_path) == hash_file(current_base),
        "native_robot_srdf_build_match_carton": all(
            detail[name]["sha256"] == native_source[name]["sha256"] for name in ("robot", "srdf", "build")),
        "mujoco_support_body": support.attrib,
        "mujoco_support_plane": support.find("geom").attrib,
        "native_total_query_count": sum(counts.values()),
        "native_operation_counts": dict(counts),
        "native_object_counts": [{"type": t, "id": ident, "count": n} for (t, ident), n in sorted(objects.items())],
        "same_native_plane_pass_documented": False if not objects else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", required=True, type=Path)
    parser.add_argument("--historical", required=True, type=Path)
    parser.add_argument("--runtime", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    os.environ["MUJOCO_GL"] = "disable"
    sys.path.insert(0, str(args.runtime))
    import mujoco as mj
    if mj.__version__ != "3.2.3":
        raise ValueError("Expected MuJoCo 3.2.3")
    scene = args.bind / "models/worker_preflight_03/scene"
    archived_fcl = archive_geometry(args.bind)
    raw = scene / "assets/base_link.STL"
    if len({hash_file(path) for path in (raw, archived_fcl["mesh_path"], archived_fcl["original_base_path"])}) != 1:
        raise ValueError("URDF and MJCF base_link mesh hashes differ")
    model, data, scene_refs = mujoco_snapshot(scene, mj)
    native_source = read_json(args.bind / "plans/native_fcl_01/native/provenance.json")
    result = {
        "kind": "carton_cross_engine_support_geometry",
        "mujoco_version": mj.__version__,
        "frozen_mujoco_sources": scene_refs,
        "frozen_fcl_sources": archived_fcl["source_refs"],
        "support": archived_fcl["support"],
        "root_fixed_world_joint": archived_fcl["virtual_joint"],
        "base_collision_urdf_origin": archived_fcl["collision_origin"],
        "base_collision_urdf_scale": archived_fcl["collision_scale"],
        "base_srdf_acm": archived_fcl["base_acm"],
        "urdf_mjcf_base_mesh_byte_identical": True,
        "independent_raw_stl_plane_geometry": raw_mesh_audit(
            raw, archived_fcl["world_normal"], archived_fcl["world_origin"], archived_fcl["diagnostic_state"]),
        "mujoco": mujoco_geometry(mj, model, data, scene, archived_fcl),
        "fcl_archive_native": archived_fcl["native_result"],
        "fcl_archive_pair_probe": archived_fcl["diagnostic_state"],
        "historical_r1583": audit_historical(args.historical, raw, native_source),
        "design_status": "Archived representation crosses the plane, CAD mounting datum and export bias unknown",
        "active_motion_authority": False,
    }
    with args.out.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
