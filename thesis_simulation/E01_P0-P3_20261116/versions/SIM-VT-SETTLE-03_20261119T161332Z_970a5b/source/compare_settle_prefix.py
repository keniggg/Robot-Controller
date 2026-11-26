#!/usr/bin/env python3
"""Confirm the original 17-step physical prefix on common fields without re-running physics."""
import argparse
import hashlib
import json
from pathlib import Path

PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-SETTLE-01_20261119T104528Z_adc61f")
FIELDS = ("target_pos_m", "target_quaternion_wxyz", "target_linear_velocity_m_s",
          "target_angular_velocity_rad_s", "target_qacc_world_m_s2", "support_force_up_n",
          "support_penetration_m", "robot_qpos", "robot_qvel", "opening_m",
          "actuator_position_reference", "actuator_force", "active_support", "constraint_count",
          "warning_counts", "unexpected_pairs", "simulated_seconds")


def trace(path, expected):
    payload = path.read_bytes()
    digest = hashlib.sha256(payload).hexdigest()
    if digest != expected:
        raise ValueError(f"Unmatched hashed physical trace: {path}")
    return [json.loads(row) for row in payload.splitlines()], digest


def analyze(root):
    old_path = PARENT/"settling/preparation/trajectory.jsonl"
    scope = Path("characterization/physical/trajectory.jsonl")
    new_summary = json.loads((root/"characterization/physical/settling_result.json").read_text())
    old, old_hash = trace(old_path, "2f21c544b8d15fb5560dcdbc779e9333e8d4bce100a3e1b7fa8313b76e1b6d7f")
    new, new_hash = trace(root/scope, new_summary["trajectory"]["sha256"])
    if len(old) != 18 or len(new) < len(old):
        raise ValueError("Full historical physical prefix unavailable")
    fields = {name: [a["step"] for a, b in zip(old,new) if a["step"] != b["step"] or a[name] != b[name]]
              for name in FIELDS}
    initial_ref = new[0]["actuator_position_reference"]
    return dict(
        purpose="reproducibility on common archived physical values, excluding process times and changed guard policy",
        historical={"path":str(old_path), "sha256":old_hash},
        characterization={"path":str(scope),"sha256":new_hash},
        historical_nominal_row_included=True, samples_compared=len(old), physical_increments_compared=len(old)-1,
        all_common_fields_equal=all(not d for d in fields.values()),
        unequal_steps_by_field=fields,
        new_physical_steps=len(new)-1,
        new_changed_reference_steps=[r["step"] for r in new if r["actuator_position_reference"]!=initial_ref],
        new_max_arm_tracking_error_rad=max(abs(q-c) for r in new for q,c in zip(r["robot_qpos"][:6],initial_ref[:6])),
        new_max_finger_tracking_error_m=max(abs(q-c) for r in new for q,c in zip(r["robot_qpos"][6:],initial_ref[6:])),
        new_opening_m={"start":new[0]["opening_m"],"end":new[-1]["opening_m"],
                       "min":min(r["opening_m"] for r in new),"max":max(r["opening_m"] for r in new)},
    )


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--root",type=Path,required=True)
    args = arg.parse_args()
    print(json.dumps(analyze(args.root),ensure_ascii=False,indent=2))
