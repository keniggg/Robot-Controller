"""Read-only, hash-bound extraction for the finite phase-one case inventory.

This module does not import ROS, run production algorithms, open bags, change
clocks, or create transport substitutes. Algorithms and isolation belong to the
separate runner. Historical failures remain failures when current code passes.
"""
import hashlib
import json
import math
from pathlib import Path
import struct


class CatalogError(ValueError):
    pass


def read_reference(reference):
    path = Path(reference['path'])
    if path.suffix == '.bag':
        raise CatalogError('bag scanning is outside this finite cached-input loader')
    if not path.is_file() or path.is_symlink():
        raise CatalogError('input file missing or a symbolic link: ' + str(path))
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != reference['sha256']:
        raise CatalogError('input SHA256 differs: ' + str(path))
    if 'size_bytes' in reference and len(raw) != reference['size_bytes']:
        raise CatalogError('input size differs: ' + str(path))
    return raw


def read_json(reference):
    return json.loads(read_reference(reference))


def load_catalog(path=None):
    path = Path(path) if path else Path(__file__).with_name('cases.json')
    value = json.loads(path.read_text())
    if value.get('schema') != 1 or not isinstance(value.get('cases'), list):
        raise CatalogError('unsupported case inventory')
    records = [case['record_id'] for case in value['cases']]
    if len(records) != len(set(records)):
        raise CatalogError('duplicate historical attempts')
    return value


def verify_record(case):
    manifest = read_json(case['manifest_ref'])
    outcome = read_json(case['artifact_refs']['recorder_outcome'])
    authorization = read_json(case['artifact_refs']['authorization'])
    if not (manifest.get('record_id') == case['record_id']
            and manifest.get('state') == 'complete'
            and manifest.get('result') == 'failure'
            and manifest.get('recorder_closed') is True
            and outcome.get('interrupted') is False
            and outcome.get('bag_closed') is True
            and authorization.get('physical_grasp_verified') is False):
        raise CatalogError('original closed failure evidence differs')
    return manifest


def load_geometry(case):
    """Return actual frozen arrays as lists, plus the equivalent plane point.

    The plane point is algebraically -d*n/(n.n). It is a coordinate on the
    recorded plane, not an invented measured support point. Callers must retain
    the declared partial-stage coverage, including optional fused/model inputs.
    """
    audit = read_json(case['replay_geometry_ref'])
    geometry = audit['replay_geometry']
    points = geometry['object_points_base_m']
    if len(points) != geometry['object_points_count']:
        raise CatalogError('point count differs')
    flat = []
    for point in points:
        if len(point) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in point):
            raise CatalogError('nonfinite or malformed measured points')
        flat.extend(point)
    # Original producer digest is NumPy little-endian float64 contiguous bytes.
    digest = hashlib.sha256(struct.pack('<' + 'd' * len(flat), *flat)).hexdigest()
    if digest != geometry['object_points_sha256']:
        raise CatalogError('recorded measured point digest differs')
    normal = geometry['support_normal_base']
    norm2 = sum(float(x) ** 2 for x in normal)
    if len(normal) != 3 or not math.isfinite(norm2) or norm2 <= 0:
        raise CatalogError('recorded support normal invalid')
    offset = geometry['support_offset_m']
    if not math.isfinite(offset):
        raise CatalogError('recorded support offset invalid')
    return dict(object_points_base=points,
                obb_center_base=geometry['obb_center_base_m'],
                R_base_obb=geometry['R_base_obb'],
                obb_size_xyz_m=geometry['obb_size_xyz_m'],
                support_point_base=[-float(offset) * float(x) / norm2 for x in normal],
                support_normal_base=normal,
                source_stamp_ns=audit['snapshot_stamp_ns'],
                bag_receive_ns=case['geometry_timestamps']['bag_receive_ns'],
                original_geometry=geometry)


def load_tabletop_config_fields(case):
    """Only explicit recorded parameters; the adapter handles bound defaults."""
    snapshot = read_json(case['params_ref'])
    params = snapshot['parameters']
    values = {}
    for field in ('max_inner_gap_m', 'angle_step_deg', 'angle_dedup_deg',
                  'jaw_clearance_each_side_m', 'opening_fit_clearance_each_side_m',
                  'width_projection_trim_fraction', 'min_contact_band_points',
                  'contact_band_fraction', 'max_candidates', 'approach_tilt_degrees'):
        primary = '/grasp_6d/remote/tabletop_geometry_candidates/' + field
        alternate = '/grasp_6d/remote/gripper_geometry/' + field
        if primary in params:
            values[field] = params[primary]
        elif alternate in params:
            values[field] = params[alternate]
    return values


def retained_task_state(case):
    """Return the original retained message, never synthesize a ROS header.

    This message may be the terminal slot-release state rather than the first
    FAILED publication. Missing reception time remains null in the inventory.
    """
    outcome = read_json(case['artifact_refs']['recorder_outcome'])
    result = outcome.get('task_result')
    if not result:
        return None
    return result.get('evidence', {}).get('message')
