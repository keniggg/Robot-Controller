"""Check an explicitly named, historical work-face patch against the frozen proxy STL.

This compares geometry only. It does not choose a pad center, link either robot's
control coordinates, or calculate a configured operational net gap.
"""
import argparse
import ast
from collections import Counter
import hashlib
import json
from pathlib import Path
from struct import unpack_from
from xml.etree import ElementTree

import numpy as np


DEFAULT_ROOT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
CARTON = Path("versions/SIM-E02-B_20261118T082354Z_1ba6ab/models/SIM_E02_B/carton_proxy/assets")
FROZEN = Path("source_snapshot/active_worktree/src")
CAD = FROZEN / "arm-mujoco/synriard"
PAD_SOURCE = FROZEN / "alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/gripper_geometry.py"
REFERENCE_URDF = CAD / "urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf"
NUMPY_DTYPE = np.dtype([("normal", "<f4", (3,)), ("triangle", "<f4", (3, 3)), ("attribute", "<u2")])
EXPECTED_SHA256 = {
    CARTON / "Link7.STL": "ff006151147d25c431d868fc6a0f46b96275690d30526d13c741ffe51ac6fcea",
    CARTON / "Link8.STL": "fd49b1a4c9ecf39854d0de1ee3645239aae2427cca6ce7a24b195bf041c6098e",
    CAD / "meshes/Alicia_D_v5_6/gripper_50mm/Link7.STL": "d546b7ab908c74281a41261412089a2f83f7519c2444739afe8ffff46450d19d",
    CAD / "meshes/Alicia_D_v5_6/gripper_50mm/Link8.STL": "5e5b548734269b731c1d60502c742e3d70d5a97a1e8316db523e2232b4c5043b",
    REFERENCE_URDF: "7e08a01f1a6cf3b45ed78a26d3a9f5939e2bb6bc33f6bc01032db097882edaeb",
    PAD_SOURCE: "db32861eed9abf727777a769f1c95bbcc661458abaafce2d8b44dd6dc9c5c4fb",
}
INNER_PLANE_BAND_M = 1e-9
POLYGON_COORDINATE_PRECISION_M = 1e-7


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def exact_stl(data):
    count, = unpack_from("<I", data, 80)
    require(len(data) == 84 + 50 * count and count > 0, "Expected unmodified binary STL")
    rows = np.frombuffer(data, dtype=NUMPY_DTYPE, offset=84)
    facets = rows["triangle"].astype(float)
    require(np.isfinite(facets).all(), "Non-finite STL coordinate")
    return facets, rows["normal"].astype(float), rows["attribute"].astype(int)


def inner_triangles(mesh):
    facets, normals, _ = mesh
    low_z = facets[:, :, 2].min()
    in_plane = np.max(np.abs(facets[:, :, 2] - low_z), axis=1) < INNER_PLANE_BAND_M
    require(in_plane.any() and np.allclose(normals[in_plane], (0., 0., -1.), atol=1e-5, rtol=0.),
            "Candidate triangles do not match the outward inner normal")
    return facets[in_plane]


def key(triangle):
    return tuple(sorted(tuple(point) for point in triangle))


def bounds(triangles):
    return [triangles.min(axis=(0, 1)).tolist(), triangles.max(axis=(0, 1)).tolist()]


def historical_polygon(content):
    aim = ("ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M", "ANALYTICAL_FINGER_CONTACT_PATCH_TOOL_XZ_M")
    output = {}
    for node in ast.parse(content).body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in aim:
                output[name] = np.asarray(ast.literal_eval(node.value.args[0]), dtype=float)
    return tuple(output[name] for name in aim)


def verify_historical_boundary(triangles, root, link, center, polygon):
    joint = next(j for j in root.findall("joint") if j.find("child").get("link") == link)
    reference_origin = joint.find("origin")
    translation = np.fromstring(reference_origin.get("xyz"), sep=" ")
    roll, pitch, yaw = np.fromstring(reference_origin.get("rpy"), sep=" ")
    require(pitch == yaw == 0., "Unexpected v5.6 rotation")
    tool_origin = root.find("./joint[@name='Grasp2tool']/origin")
    require(tool_origin.get("rpy") == "0 0 0", "Unexpected v5.6 tool conversion")
    tool = np.fromstring(tool_origin.get("xyz"), sep=" ")
    geom = root.find(f"./link[@name='{link}']/collision")
    require(geom.find("origin").get("xyz") == geom.find("origin").get("rpy") == "0 0 0",
            "Unexpected historical collision mesh transform")
    require(geom.find("geometry/mesh").get("scale", "1 1 1") == "1 1 1", "Unexpected historical scale")
    rotation = np.array([[1., 0., 0.], [0., np.cos(roll), -np.sin(roll)], [0., np.sin(roll), np.cos(roll)]])
    incidence = Counter()
    # Normalize only for building the boundary graph. Whole-triangle identity
    # between the selected carton and reference regions uses exact floats.
    for triangle in np.round(triangles, 11):
        points = [tuple(v) for v in triangle]
        incidence.update(tuple(sorted((points[i], points[(i + 1) % 3]))) for i in range(3))
    require(set(incidence.values()) == {1, 2}, "Invalid reference triangulated patch")
    exterior = [edge for edge, count in incidence.items() if count == 1]
    vertices = sorted({point for edge in exterior for point in edge})
    xz = (np.asarray(vertices) @ rotation.T + translation - tool - center)[:, [0, 2]]
    error = np.linalg.norm(xz[:, None, :] - polygon[None, :, :], axis=2)
    indexes = error.argmin(axis=1)
    require(len(vertices) == len(polygon) == len(set(indexes)), "Historical patch vertex correspondence isn't unique")
    maximum = float(max(error.min(axis=1).max(), error.min(axis=0).max()))
    require(maximum <= POLYGON_COORDINATE_PRECISION_M, "Historical patch coordinates do not match")
    actual_edges = {tuple(sorted((int(indexes[vertices.index(a)]), int(indexes[vertices.index(b)]))))
                    for a, b in exterior}
    polygon_edges = {tuple(sorted((j, (j + 1) % len(polygon)))) for j in range(len(polygon))}
    require(actual_edges == polygon_edges, "Historical patch topology does not match")
    return {
        "historical_polygon_vertices": len(polygon),
        "matched_boundary_edges": len(actual_edges),
        "maximum_tool_xz_residual_m": maximum,
        "historical_side_by_link6_y_at_urdf_zero": "positive" if translation[1] > 0 else "negative",
        "boundary_ordered_in_raw_mesh_coords_m": [list(vertices[list(indexes).index(i)]) for i in range(len(indexes))],
    }


def run(root):
    inputs = {}
    for relative, digest in EXPECTED_SHA256.items():
        raw = (root / relative).read_bytes()
        require(hashlib.sha256(raw).hexdigest() == digest, f"Changed frozen input {relative}")
        inputs[relative] = raw
    center, polygon = historical_polygon(inputs[PAD_SOURCE])
    urdf = ElementTree.fromstring(inputs[REFERENCE_URDF])
    compare = []
    for carton_link, ref_link in (("Link7", "Link8"), ("Link8", "Link7")):
        carton_rel = CARTON / (carton_link + ".STL")
        ref_rel = CAD / "meshes/Alicia_D_v5_6/gripper_50mm" / (ref_link + ".STL")
        carton_mesh = exact_stl(inputs[carton_rel])
        reference_mesh = exact_stl(inputs[ref_rel])
        carton = inner_triangles(carton_mesh)
        reference = inner_triangles(reference_mesh)
        carton_ids, ref_ids = {key(v) for v in carton}, {key(v) for v in reference}
        require(len(carton) == len(reference) == len(carton_ids) == len(ref_ids) == 24 and carton_ids == ref_ids,
                "Local patch differs in exact STL vertex coordinates")
        result = verify_historical_boundary(reference, urdf, ref_link, center, polygon)
        result.update({
            "carton_link": carton_link, "historical_v5_6_link": ref_link,
            "exact_undirected_triangles_matched": len(carton_ids),
            "carton_local_patch_plane_z_m": float(carton[0, 0, 2]),
            "carton_local_pad_bounds_m": bounds(carton),
            "carton_whole_mesh_bounds_m": bounds(carton_mesh[0]),
            "historical_whole_mesh_bounds_m": bounds(reference_mesh[0]),
            "carton_stl_triangles": len(carton_mesh[0]),
            "carton_stl_nonzero_attribute_triangles": int(np.count_nonzero(carton_mesh[2])),
        })
        compare.append(result)
    return {
        "scope": "read-only exact local mesh comparison; historical face definition names patch; no work point or trial",
        "sources_relative_to_thesis_root": {p.as_posix(): h for p, h in EXPECTED_SHA256.items()},
        "historical_selection": "ANALYTICAL_FINGER_CONTACT_PATCH_TOOL_XZ_M; usable planar inner contact patch",
        "historical_translation_reference": "ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M; common whole-finger CAD AABB reference, no individual work centers",
        "coordinate_precision_m_for_rounded_historical_polygon_comparison": POLYGON_COORDINATE_PRECISION_M,
        "inner_plane_band_m_for_finding_triangles_before_explicit_patch_identity": INNER_PLANE_BAND_M,
        "working_surface_geometric_correspondence": "exact local region after matching the opposite asset names by physical side, no full-model substitution",
        "carton_application_authorization_or_individual_work_centers": None,
        "selected_carton_cross_section_or_operational_net_gap": None,
        "pairs": compare,
        "most_relevant_limit": "No individual working centers, operational section or gap formula is inferred from the historical AABB center.",
        "new_mujoco_steps": 0, "new_dynamic_trials": 0, "new_inference_calls": 0, "new_renders": 0,
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--thesis-root", type=Path, default=DEFAULT_ROOT)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    result = run(args.thesis_root)
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")
