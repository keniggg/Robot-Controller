"""Independently cross-check the fresh solver readback against sealed mapping inputs."""
from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path
import struct

from gripper_state_mapping import DEFAULT, FINGERS, PINNED, audit_real, load_inputs


def vector_bytes(values):
    return struct.pack("<{}d".format(len(values)), *values)


def verify(receipt_file, mapping_inputs):
    r_bytes = Path(receipt_file).read_bytes()
    r = json.loads(r_bytes)
    originals = load_inputs(mapping_inputs)
    m = audit_real(mapping_inputs)
    snap = json.loads(originals["settle03_snapshot.json"])
    old = json.loads(originals["settle03_restore.json"])
    fresh_cad = r["cad_collision_mesh_projection_gap_m"]
    archived_cad = m["restored_cad_aperture_m"]
    # Positive finite binary64 values put raw ordered bit patterns in numeric
    # order. This is an audit of display/calculation reproducibility only.
    def float_bits(v):
        return struct.unpack("<Q", struct.pack("<d", v))[0]
    cad_ulp_diff = abs(float_bits(fresh_cad) - float_bits(archived_cad))
    checks = {
        "full_source_and_fresh_readback_match_float64_bits": (
            vector_bytes(snap["state"]) ==
            vector_bytes(r["source_integrated_state"]) ==
            vector_bytes(r["readback_integrated_state"])
        ),
        "same_step_source_and_clock": (
            (snap["source_run_id"], snap["source_step"], snap["source_simulated_seconds"]) ==
            (r["source_run_id"], r["source_step"], r["simulation_time_s"])
        ),
        "source_model_scene_fixture": (
            (r["model_sha256"], r["scene_sha256"], r["fixture_sha256"]) ==
            (PINNED["frozen_model.xml"], snap["scene"]["sha256"], snap["fixture"]["sha256"])
        ),
        "qualifying_window_unchanged": r["source_window"] == snap["window"],
        "all_qpos_qvel_ctrl": all(
            vector_bytes(r["persistent_state"][k]) == vector_bytes(snap[k])
            for k in ("qpos", "qvel", "ctrl")),
        "no_authority_or_new_steps": (not r["execution_authority"] and
            r["physics_integrations"] == 0 and r["forward_calls"] == 1 and not r["cold_start_guard_called"]),
        "carton_world_geometry_same_as_prior_revalidation": (
            r["carton_free_joint"]["current_world_geom"] == old["native_projection"]["diagnostic_target"]),
        "raw_finger_coordinate_exact_and_separate_from_cad": (
            r["signed_joint_separation_coordinate_m"] == m["nominal_joint_travel_difference_m"] and
            r["signed_joint_separation_coordinate_m"] != fresh_cad),
        "derived_cad_projection_replicated_to_8_binary64_ulp": (
            0.0 < fresh_cad < 1.0 and 0.0 < archived_cad < 1.0 and cad_ulp_diff <= 8),
        "same_solved_support": (
            r["upward_support_force_n"] == old["recomputed"]["support_force_up_n"] and
            r["support_depth_m"] == old["recomputed"]["support_penetration_m"]),
    }
    for name in FINGERS:
        j = r["robot_joints"][name]
        k = m["frozen_mapping_contract"]["joints"][name]
        d = m["diagnostics"][name]
        checks[name+"_same_binding"] = (
            j["joint_id"] == k["id"] and j["qpos_address"] == k["qpos_address"] and
            j["qvel_address"] == k["qvel_address"] and j["body"] == k["body"] and
            j["actuator_id"] == k["actuator_index"] and j["unit"] == k["unit"]
        )
        checks[name+"_same_signed_state_and_command"] = tuple(j[x] for x in (
            "qpos","qvel","ctrl","actuator_force")) == tuple(d[x] for x in (
            "unchanged_value_m","qvel_m_s","control_reference_m","restored_force_n"))
        checks[name+"_same_model_and_control_bounds_and_local_axis"] = tuple(j[x] for x in (
            "joint_range","actuator_ctrl_range","joint_axis_body","joint_offset_body_m")) == tuple(k[x] for x in (
            "joint_range","control_range_m","joint_axis_local","joint_origin_body_m"))
    return {
        "scope": "offline comparison between independent fresh restore and hashed archive",
        "fresh_receipt_sha256": hashlib.sha256(r_bytes).hexdigest(),
        "archived_snapshot_sha256": PINNED["settle03_snapshot.json"],
        "archived_previous_restore_sha256": PINNED["settle03_restore.json"],
        "checks": checks,
        "derived_cad_projection": {
            "archived_m": archived_cad, "fresh_m": fresh_cad, "difference_m": fresh_cad - archived_cad,
            "binary64_ulp_distance": cad_ulp_diff, "maximum_ulp_distance_for_derived_readback_only": 8,
            "used_as_joint_limit_or_collision_tolerance": False,
        },
        "passes": sum(checks.values()), "total": len(checks),
        "status": "PASS" if all(checks.values()) else "MISMATCH",
        "native_authority": False,
    }


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("restore", type=Path)
    p.add_argument("--inputs", type=Path, default=DEFAULT)
    args = p.parse_args()
    result = verify(args.restore, args.inputs)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(0 if result["status"] == "PASS" else 1)
