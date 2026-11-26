"""Derive and check one finite research fixture from archived geometric sources."""
import argparse
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path


PROJECT = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
HISTORY = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
BIND = PROJECT / 'SIM-VT-CARTON-BIND-01_20261119T083830Z_b870d6'
SUPPORT = PROJECT / 'SIM-VT-SUPPORT-01_20261119T092033Z_bc82ee'
R1583 = (HISTORY / 'simulation_supplement_completion_20261109T041430Z'
         / 'link_r1581/experiments/clock_full_r1583')
BOX_SOURCE = HISTORY / 'simulation_regular_boxes_20261104_r1/sensor_pilot_r1/private_scene_truth.json'
MODEL = BIND / 'models/worker_preflight_03/scene/model.xml'
BASE = MODEL.parent / 'assets/base_link.STL'
STATE = BIND / 'configs/initial_scene.json'
SUPPORT_EVIDENCE = SUPPORT / 'results/historical_support_identity.json'
THICKNESS_M = 0.040


def reference(path):
    return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def checked(path, expected):
    result = reference(path)
    if result['sha256'] != expected:
        raise ValueError(f'archive identity mismatch for {path}')
    return result


def mesh_bounds(path):
    raw = path.read_bytes()
    triangle_count = struct.unpack_from('<I', raw, 80)[0]
    if len(raw) != 84 + 50 * triangle_count:
        raise ValueError('unexpected binary STL length')
    lower = [math.inf] * 3
    upper = [-math.inf] * 3
    for triangle in struct.iter_unpack('<12fH', raw[84:]):
        for offset in (3, 6, 9):
            for axis in range(3):
                value = triangle[offset + axis]
                if not math.isfinite(value):
                    raise ValueError('nonfinite STL vertex')
                lower[axis] = min(value, lower[axis])
                upper[axis] = max(value, upper[axis])
    return lower, upper


def read_model_domains():
    root = ET.parse(MODEL).getroot()
    old_support = root.find('./worldbody/body[@name="detected_support"]')
    plane = old_support.find('./geom[@name="detected_support_plane"]')
    if (old_support.get('pos') != '0 0 0' or old_support.get('quat', '1 0 0 0') != '1 0 0 0'
            or plane.get('type') != 'plane'):
        raise ValueError('unexpected archived support geometry')
    carton = root.find('./worldbody/body[@name="diagnostic_target"]/geom[@name="target_obb"]')
    half_carton = [float(value) for value in carton.get('size').split()]
    if [2 * value for value in half_carton] != [0.0784, 0.02571, 0.0125]:
        raise ValueError('carton dimensions differ')
    return half_carton, [float(value) for value in plane.get('friction').split()]


def support_box(role, name, xy_bounds, friction):
    lo = [xy_bounds[0][0], xy_bounds[1][0], -THICKNESS_M]
    hi = [xy_bounds[0][1], xy_bounds[1][1], 0.0]
    full = [b - a for a, b in zip(lo, hi)]
    center = [(a + b) / 2.0 for a, b in zip(lo, hi)]
    return {'role': role, 'body': name, 'type': 'box', 'center_m': center,
            'quat_wxyz': [1, 0, 0, 0], 'min_m': lo, 'max_m': hi,
            'full_size_m': full, 'half_size_m': [x / 2.0 for x in full],
            'contype': 1, 'conaffinity': 1, 'friction': friction}


def derive():
    inputs = {
        'prior_carton_model': checked(MODEL, 'e2821dfa90f275170b9acef6eb8cd2cf41e436f9d12b4a1df5171b83af205dc0'),
        'base_collision_stl': checked(BASE, '32310d1b2a556da303235b6bb322cac9854ab942554993df50bc81dfc6e3751f'),
        'prior_carton_initial_state': reference(STATE),
        'synthetic_xy_sampling_source': reference(BOX_SOURCE),
        'prior_cross_engine_support_provenance': reference(SUPPORT_EVIDENCE),
        'r1583_model': checked(R1583 / 'physics/scene/model.xml',
                               '2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea'),
        'r1583_physical_configuration': reference(R1583 / 'physics/configuration_criteria.json'),
        'r1583_native_queries': checked(R1583 / 'physics/production_graph/native_moveit/queries.jsonl',
                                        'fb1ee6d9db3049650da2d7598670fc30ddbe549c873d6bf0a7f6d4faff821887'),
    }
    base_min, base_max = mesh_bounds(BASE)
    scene = json.loads(STATE.read_text())
    history = json.loads(BOX_SOURCE.read_text())
    x_limits, y_limits = history['sampling_box_xy_m']
    if (history['source_kind'] != 'generated_synthetic_benchmark_not_real_measurement'
            or history['support_plane'] != {'kind': 'infinite_plane',
                                           'normal_base': [0, 0, 1], 'offset_m': 0}):
        raise ValueError('wrong inherited synthetic sampling domain')
    aperture = float(scene['initial_opening_m'])
    if aperture != 0.050:
        raise ValueError('wrong archived 50 mm opening')
    half_carton, friction = read_model_domains()
    radius = math.hypot(half_carton[0], half_carton[1])
    if radius >= aperture:
        raise ValueError('sampling margin does not cover any horizontal carton yaw')
    base_box = support_box('robot_installation_fixture', 'installed_base_support',
                           [[base_min[a], base_max[a]] for a in range(2)], friction)
    work_box = support_box('target_work_support', 'detected_support',
                           [[lo - aperture, hi + aperture] for lo, hi in (x_limits, y_limits)], friction)
    gap = base_box['min_m'][1] - work_box['max_m'][1]
    if gap <= 0:
        raise ValueError('work support reaches the fixed-base envelope')
    w, x, y, z = scene['private_object_quaternion_wxyz']
    if x != 0 or y != 0 or abs(w*w + z*z - 1) > 1e-12:
        raise ValueError('expected a planar carton initial pose')
    cos_yaw, sin_yaw = 1 - 2*z*z, 2*w*z
    carton_half_xy = [abs(cos_yaw)*half_carton[0] + abs(sin_yaw)*half_carton[1],
                      abs(sin_yaw)*half_carton[0] + abs(cos_yaw)*half_carton[1]]
    center = scene['private_object_position_m']
    carton_min = [center[a] - carton_half_xy[a] for a in range(2)]
    carton_max = [center[a] + carton_half_xy[a] for a in range(2)]
    edge_margin = [min(carton_min[a] - work_box['min_m'][a], work_box['max_m'][a] - carton_max[a])
                   for a in range(2)]
    if min(edge_margin) <= 0 or center[2] - half_carton[2] != work_box['max_m'][2]:
        raise ValueError('archived carton initial footprint does not fit the finite work support')
    r1583_initial = json.loads((R1583 / 'physics/configuration_criteria.json').read_text())['initial_qpos'][8:11]
    r1583_inside = all(work_box['min_m'][a] <= r1583_initial[a] <= work_box['max_m'][a] for a in range(2))
    config = {
        'schema': 1, 'kind': 'SIM-VT-FIXTURE-02_geometric_research_candidate',
        'frame': 'frozen MuJoCo world / fixed SRDF world-base_link, metres',
        'inputs': inputs, 'installed_base_support': base_box, 'working_support': work_box,
        'initial_state': {'arm_joint_positions_rad': scene['initial_arm_joint_positions_rad'],
                          'opening_m': aperture, 'carton_position_m': center,
                          'carton_quaternion_wxyz': scene['private_object_quaternion_wxyz']},
        'geometry_policy': {
            'all_geometry_collidable': True,
            'support_top_world_z_m': 0.0,
            'declared_synthetic_structural_thickness_m': THICKNESS_M,
            'base_design_xy': 'exact frozen base collision mesh rectangular envelope',
            'working_design_xy': 'earlier synthetic center-sampling rectangle expanded by 50 mm on each side',
            'box_material': 'same existing simulated target-support friction; no structural or hardware certification',
            'collision_allowance_authorized_by_this_record': False,
            'original_plane_height_edited': False, 'original_base_mesh_edited': False,
            'scene_equivalent_to_prior_infinite_plane': False,
        },
    }
    audit = {
        'schema': 1, 'scope': 'static geometry arithmetic only', 'checks_passed': True,
        'raw_base_stl_min_m': base_min, 'raw_base_stl_max_m': base_max,
        'nominal_mount_interface_mesh_minimum_relative_to_pad_top_m': base_min[2],
        'work_to_fixed_base_interfootprint_gap_m': gap,
        'archived_carton_rotated_aabb_min_xy_m': carton_min,
        'archived_carton_rotated_aabb_max_xy_m': carton_max,
        'archived_carton_min_horizontal_edge_margin_m': min(edge_margin),
        'carton_xy_radius_any_yaw_m': radius,
        'synthetic_nominal_center_domain_min_guaranteed_carton_margin_m': aperture - radius,
        'r1583_physical_initial_target_center_m': r1583_initial,
        'r1583_initial_target_center_inside_new_table': r1583_inside,
        'historical_scope': 'r1583 used z=0 infinite target support and no world objects in native FCL queries',
        'qualifications': {'native_fcl': False, 'mujoco_initialization': False,
                           'movement_permission': False, 'structural_validation': False},
        'physical_trials': 0, 'physical_steps': 0,
    }
    return config, audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    config, audit = derive()
    for name, obj in (('fixture_geometry.json', config), ('fixture_geometry_bounds.json', audit)):
        with (args.output / name).open('x', encoding='utf-8') as output:
            output.write(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
