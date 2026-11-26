#!/usr/bin/env python3
"""Verify the carton admission inputs and immutable guard behavior without stepping."""
import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


VERSIONS = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
QUALITY = 'SIM-VT-QUALITY-02_20261119T075330Z_005cda'
TRACK = 'SIM-VT-TRACK-01_20261119T072254Z_4f4936'
REUSE = 'SIM-REUSE-01_20261119T012026Z_3b8ebc'
E02 = 'SIM-E02-B_20261118T082354Z_1ba6ab'
VT = 'SIM-E03-B-VT-01_20261119T024013Z_06829a'
COOBS = 'SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301'
GRIP = 'SIM-E04-B-GRIP-01_20261119T015908Z_784150'
JAW = 'SIM-E03-B-VT-01-JAW-GEOM_20261119T070250Z_a1ac89'
WORKTREE = 'source_snapshot/.worktrees/protocol-v3-upgrade'
HANDOFF = 'native_runs/fixed_close/physics'
CARTON = 'models/SIM_E02_B/carton_proxy'


def digest(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(block)
    return result.hexdigest()


def read(path):
    return json.loads(Path(path).read_bytes())


def expect_rejection(function, message, *args):
    try:
        function(*args)
    except ValueError as error:
        if str(error) != message:
            raise
        return str(error)
    raise RuntimeError(f'Expected original refusal: {message}')


def guard_constants(path):
    tree = ast.parse(path.read_text())
    return {node.targets[0].id: ast.literal_eval(node.value)
            for node in tree.body if isinstance(node, ast.Assign)
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id in ('STATIC_RUN', 'STATIC_MODEL', 'STATIC_ZIP')}


def compare_kinematics(mj, np, left, right):
    result = {}
    for name in [f'Joint{index}' for index in range(1, 7)] + ['left_finger', 'right_finger']:
        ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name) for model in (left, right)]
        attrs = ('jnt_type', 'jnt_axis', 'jnt_range', 'jnt_pos')
        fields = {attr: np.array_equal(getattr(left, attr)[ids[0]], getattr(right, attr)[ids[1]]) for attr in attrs}
        result[name] = dict(fields_equal=fields, range=getattr(right, 'jnt_range')[ids[1]].tolist(),
                            axis=getattr(right, 'jnt_axis')[ids[1]].tolist())
    return result


def inspect_model(mj, path):
    model = mj.MjModel.from_xml_path(str(path))
    cam = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, 'unknown_rgbd')
    target = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'diagnostic_target')
    geom = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, 'target_obb')
    camera = dict(body=mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, int(model.cam_bodyid[cam])),
                  pos_m=model.cam_pos[cam].tolist(), quat_wxyz=model.cam_quat[cam].tolist(),
                  resolution=model.cam_resolution[cam].tolist(), intrinsic=model.cam_intrinsic[cam].tolist())
    geoms = []
    for index in range(model.ngeom):
        if model.geom_bodyid[index] == target:
            geoms.append(dict(id=index, name=mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, index),
                              contype=int(model.geom_contype[index]), conaffinity=int(model.geom_conaffinity[index])))
    spec = mj.mjtState.mjSTATE_INTEGRATION
    data = dict(model_sha256=digest(path), nq=model.nq, nv=model.nv, nu=model.nu, dt_s=float(model.opt.timestep),
                state_spec=int(spec), state_size=mj.mj_stateSize(model, spec), camera=camera,
                target_box_mm=(2000 * model.geom_size[geom]).tolist(), target_mass_kg=float(model.body_mass[target]),
                target_inertia_kg_m2=model.body_inertia[target].tolist(), target_friction=model.geom_friction[geom].tolist(),
                target_geoms=geoms, actuator_names=[mj.mj_id2name(model, mj.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)],
                finger_actuator_ranges_m=model.actuator_ctrlrange[-2:].tolist())
    return model, data


def mesh_binding(path, name):
    root = ET.parse(path).getroot()
    mesh_file = root.find(f".//asset/mesh[@name='{name}']").attrib['file']
    uses = [(body.get('name'), geom.attrib) for body in root.findall('.//body')
            for geom in body.findall('geom') if geom.get('mesh') == name]
    return dict(file=str(path.parent / 'assets' / mesh_file), uses=uses)


def element_key(element):
    return element.tag, tuple(sorted(element.attrib.items())), tuple(element_key(child) for child in element)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output', type=Path, required=True)
    args = cli.parse_args()
    if args.output.exists():
        raise SystemExit('Use a fresh output file')
    os.environ['MUJOCO_GL'] = 'disable'
    reuse = VERSIONS / REUSE
    base = reuse / WORKTREE
    key_sources = [
        'audit/execution_source_manifest.json', 'audit/regression_inputs.json', 'audit/acceptance.json',
        'audit/source_identity_and_milestones.json', 'audit/assembly_semantics.json',
        'logs/plan_command.json', f'{HANDOFF}/scene/manifest.json', f'{HANDOFF}/scene/model.xml',
        f'{HANDOFF}/worker_results.json', f'{HANDOFF}/model_audit.json', f'{HANDOFF}/rgbd/frames.jsonl',
    ]
    module_names = (
        'a_physics_run', 'a_physics_worker', 'a_dynamic_model', 'a_model_semantics', 'world_object',
        'close_stage_component', 'physical_checkpoint', 'motion_stage_component', 'trajectory_component',
        'centered_scene_catalog', 'native_moveit', 'virtual_execution', 'cad_aperture', 'nominal_camera',
        'measured_camera', 'live_telemetry', 'sensor_process', 'pipelined_rgbd', 'production_sensor_graph',
        'closure_world_evidence', 'evidence',
    )
    key_sources.extend(f'{WORKTREE}/simulation_validation/{name}.py' for name in module_names)
    key_sources.extend(f'{WORKTREE}/simulation_validation/{name}.cpp' for name in ('moveit_native_core', 'moveit_scene_probe'))
    model_a = reuse / HANDOFF / 'scene/model.xml'
    model_b = VERSIONS / E02 / CARTON / 'model.xml'
    model_a_assets = [str(path.relative_to(reuse)) for path in sorted((model_a.parent / 'assets').glob('*.STL'))]
    model_b_assets = [str(path.relative_to(VERSIONS / E02)) for path in sorted((model_b.parent / 'assets').glob('*.STL'))]
    selected = {
        REUSE: key_sources + model_a_assets,
        E02: model_b_assets + [f'{CARTON}/{name}' for name in (
            'model.xml', 'physics_config.json', 'provenance.json', 'source_rgb_texture.png',
            'source_control_bank_manifest.json', 'static_initial.npz', 'frozen_controls.npz', 'static_preflight.json',
        )] + ['scripts/physics_fov_checked.py', 'scripts/render_scene_b.py', 'scripts/multimodal_b.py',
             'configs/p2_formal_appearance.json'],
        VT: [f'audit/{name}.json' for name in ('p3_native_compile_guard', 'p3_native_plan_carton_dimensions',
                                               'p3_native_plan_ownership', 'p3_native_plan_r27_reference')]
            + ['configs/diagnostic_protocol.json', 'reports/P3_原入口及补充试次准入核验.md',
               'reports/SIM-E03-B-VT-01_腕部相机可观测性分析.md'],
        COOBS: ['audit/carton_motion_admission.json', 'audit/frozen_detector_runtime.json',
                'results/coobservation_status.json'],
        GRIP: ['configs/protocol.json', 'source/baseline/a_physics_run.py', 'source/baseline/a_physics_worker.py',
               'source/patches/a_physics_worker.py.patch', 'reports/SIM-E04-B-GRIP-01_在线因果链验证.md',
               'runs/G0/physics/research/abstract_delivery.jsonl', 'runs/G0/physics/research/online_decisions.jsonl']
              + [f'evaluation/G{index}_gate.json' for index in range(5)],
        JAW: [],
        QUALITY: ['configs/quality_protocol.json', 'scripts/quality_gate.py', 'scripts/replay_quality.py',
                  'scripts/evaluate_quality.py', 'audit/online_decision_seal.json', 'audit/online_preselection.json'],
        TRACK: ['configs/tracking_frozen.json', 'configs/tracking_experiments.json', 'scripts/tracking_algorithms.py',
                'scripts/run_tracking.py', 'scripts/evaluate_tracking.py', 'audit/pre_run_tracking_freeze.json',
                'datasets/derived/tracker_approved_index/view_contact_01.jsonl'],
    }
    inputs = {}

    def verify(path, sha, authority):
        path = Path(path).resolve(strict=True)
        actual = digest(path)
        if actual != sha:
            raise RuntimeError(f'SHA-256 mismatch: {path}')
        inputs[str(path)] = dict(sha256=actual, verified_against=authority)
        return path

    for version, files in selected.items():
        root = VERSIONS / version
        sums = root / 'SHA256SUMS'
        manifest = dict((name[2:] if name.startswith('./') else name, sha)
                        for sha, name in (row.split('  ', 1) for row in sums.read_text().splitlines() if row))
        for name in files:
            verify(root / name, manifest[name], str(sums))
        if version == JAW:
            for name in sorted(manifest):
                if name.startswith('reports/') and name.endswith('.md'):
                    verify(root / name, manifest[name], str(sums))

    executable_manifest = reuse / 'audit/execution_source_manifest.json'
    executable = read(executable_manifest)['canonical_source_sha256']
    for name in module_names:
        path = base / f'simulation_validation/{name}.py'
        verify(path, executable[str(path)], str(executable_manifest))
    regression = read(reuse / 'audit/regression_inputs.json')
    for name in ('static_manifest', 'static_zip', 'motion_stage', 'checkpoint', 'geometry_proof',
                 'nominal_camera_registration', 'baseline'):
        reference = regression['inputs'][name]
        verify(reference['path'], reference['sha256'], str(reuse / 'audit/regression_inputs.json'))
    static_manifest_path = Path(regression['inputs']['static_manifest']['path'])
    static_manifest = read(static_manifest_path)
    for name, sha in static_manifest['files'].items():
        verify(static_manifest_path.parent / name, sha, str(static_manifest_path))
    # The archive's final viewer model may include camera publication identity.
    # The native closing checkpoint refers to the dynamics before sensor installation.
    closing_stage = Path(regression['inputs']['motion_stage']['path'])
    closing = read(closing_stage)
    for field, ref in closing.items():
        if isinstance(ref, dict) and set(('path', 'sha256')) <= ref.keys() and field != 'source':
            verify(ref['path'], ref['sha256'], str(closing_stage))
    detector_path = VERSIONS / COOBS / 'audit/frozen_detector_runtime.json'
    detector = read(detector_path)
    for name in ('weight', 'wrapper'):
        verify(detector[f'{name}_path'], detector[f'{name}_sha256'], str(detector_path))
    carton_cfg_path = model_b.parent / 'physics_config.json'
    carton_cfg = read(carton_cfg_path)
    verify(model_b, carton_cfg['model']['model_sha256'], str(carton_cfg_path))
    milestones = read(reuse / 'audit/source_identity_and_milestones.json')['milestones']
    r1583 = milestones['physical_runs']['1583']
    for name in ('source_manifest', 'plan', 'model'):
        ref = r1583[name]
        verify(ref['path'], ref['sha256'], str(reuse / 'audit/source_identity_and_milestones.json'))
    parent_model = Path(r1583['model']['path'])
    parent_scene = parent_model.parent / 'manifest.json'
    verify(parent_scene, carton_cfg['model']['provenance_paths']['source_reference_manifest_sha256'], str(carton_cfg_path))
    parent_manifest = read(parent_scene)
    for name, sha in parent_manifest['files'].items():
        verify(parent_scene.parent / name, sha, str(parent_scene))
    registration = parent_manifest['measured_camera_audit']
    verify(registration['path'], registration['sha256'], str(parent_scene))
    parent_plan = read(r1583['plan']['path'])
    for name in ('nominal_camera_registration', 'measured_camera_configuration'):
        ref = parent_plan[name]
        verify(ref['path'], ref['sha256'], r1583['plan']['path'])
    verify(carton_cfg['model']['source_a_model_path'], r1583['model']['sha256'], str(carton_cfg_path))
    model_a_manifest = model_a.parent / 'manifest.json'
    for name, sha in read(model_a_manifest)['files'].items():
        verify(model_a.parent / name, sha, str(model_a_manifest))

    sys.path[:0] = [str(base / '.runtime/mujoco-3.2.3'), str(base)]
    import mujoco as mj
    import numpy as np
    from simulation_validation import world_object

    if mj.__version__ != '3.2.3':
        raise RuntimeError('Mismatch against original runtime identity')
    r27, native = inspect_model(mj, model_a)
    carton, proxy = inspect_model(mj, model_b)
    cfg = dict(schema=1, kind='private_opaque_box_world', mass_policy='preserve_reference_density',
               dimensions_m=carton_cfg['model']['contact_box']['full_dimensions_m'])
    primitive = expect_rejection(world_object.validate, 'each primitive dimension must be finite and between 5 and 40 mm', cfg)
    # A valid-sized synthetic control isolates the code's one-geometry schema.
    # This never changes the original model or stages a run.
    control = dict(cfg, dimensions_m=[.030, .025, .012])
    if world_object.validate(control) != control['dimensions_m']:
        raise RuntimeError('Valid-sized control did not validate')
    geometry = expect_rejection(world_object.derive_xml, 'one reference box geometry on the target body required',
                                model_b.read_text(), control, native['target_mass_kg'], [0.08, 0.04, 0.03])
    constants = guard_constants(base / 'simulation_validation/a_dynamic_model.py')
    identity = dict(guard=constants, verified_static_manifest=str(static_manifest_path),
                    verified_static_tuple=dict(run_id=static_manifest['run_id'],
                                               model_sha256=static_manifest['model_sha256'],
                                               zip_sha256=regression['inputs']['static_zip']['sha256']),
                    carton_completed_dynamic_layout=[proxy[k] for k in ('nq', 'nv', 'nu')],
                    carton_has_fixed_initial_target=False, carton_has_existing_actuators=True)
    if (identity['verified_static_tuple'] != dict(run_id=constants['STATIC_RUN'], model_sha256=constants['STATIC_MODEL'],
                                                 zip_sha256=constants['STATIC_ZIP'])
            or proxy['model_sha256'] == constants['STATIC_MODEL']):
        raise RuntimeError('Unexpected static provenance')
    raw_xml = ET.parse(model_b).getroot()
    parent_xml = ET.parse(parent_model).getroot()
    semantic_details = {}
    for doc in (raw_xml, parent_xml):
        world = doc.find('worldbody')
        world.remove(world.find("./body[@name='diagnostic_target']"))
    asset_root = raw_xml.find('asset')
    for tag, name in [('texture', 'carton_observed_texture'), ('material', 'carton_surface_material'),
                      ('skin', 'carton_top_skin')]:
        asset_root.remove(asset_root.find(f"./{tag}[@name='{name}']"))
    same_structure = element_key(raw_xml) == element_key(parent_xml)
    parent_matches_assets = {name: inputs[str((model_b.parent / name).resolve())]['sha256'] == sha
                             for name, sha in parent_manifest['files'].items() if name.startswith('assets/')}
    if not same_structure or not all(parent_matches_assets.values()):
        raise RuntimeError('Carton changes the measured-camera parent outside the target and its 3 appearance assets')
    semantic_details.update(r1583_parent_model=r1583['model'], r1583_plan=r1583['plan'],
                            r1583_source_manifest=r1583['source_manifest'],
                            r1583_scene_manifest=dict(path=str(parent_scene), sha256=digest(parent_scene)),
                            measured_camera_audit=registration, robot_and_world_outside_target_xml_structurally_equal=True,
                            matching_mesh_asset_bytes=parent_matches_assets, carton_target_and_three_visual_assets_are_the_only_XML_scope=True)
    ref = read(closing['checkpoint']['path'])
    if closing['model_sha256'] != ref['model_sha256'] or closing['model_sha256'] == proxy['model_sha256']:
        raise RuntimeError('Unexpected checkpoint provenance')
    binding = dict(stage=regression['inputs']['motion_stage'], checkpoint=closing['checkpoint'],
                   stage_model_sha256=closing['model_sha256'], snapshot_model_sha256=ref['model_sha256'],
                   snapshot_state_size=len(ref['state']), r27_scene_state_spec=read(model_a_manifest)['state_spec'],
                   carton_model_sha256=proxy['model_sha256'], matches=False)
    meshes = {}
    for name in ('Grasp_base', 'Link7', 'Link8'):
        pair = [mesh_binding(path, name) for path in (model_a, model_b)]
        for item in pair:
            item['sha256'] = digest(item['file'])
        meshes[name] = dict(r27=pair[0], carton=pair[1], bytes_equal=pair[0]['sha256'] == pair[1]['sha256'])
    eq = {name: ET.parse(path).find('.//equality/joint').attrib
          for name, path in [('r27', model_a), ('carton', model_b)]}
    cam_quats = [np.asarray(model['camera']['quat_wxyz']) for model in (native, proxy)]
    cam_delta_mm = 1000 * np.linalg.norm(np.array(native['camera']['pos_m']) - proxy['camera']['pos_m'])
    cam_delta_deg = math.degrees(2 * math.acos(float(np.clip(abs(np.dot(*cam_quats)), 0, 1))))
    output = dict(schema=1, operation='read_only_P0_archive_binding_and_zero_step_compile',
                  native_plan_executed=False, motion_admitted=False, physical_worker_started=False, mj_step_calls=0,
                  mujoco_version=mj.__version__, r27=native, carton=proxy, joints=compare_kinematics(mj, np, r27, carton),
                  camera_registration_difference=dict(translation_mm=cam_delta_mm, rotation_deg=cam_delta_deg),
                  meshes=meshes, equality_joint_xml=eq, measured_A_parent=semantic_details,
                  original_guards=dict(primitive_size=primitive, primitive_single_geometry=geometry,
                                       static_identity=identity, close_checkpoint=binding),
                  historical_primitive_owner_receipt=read(VERSIONS / VT / 'audit/p3_native_plan_ownership.json')['expected_error'],
                  historical_coobs_status=read(VERSIONS / COOBS / 'results/coobservation_status.json')['status'],
                  verified_inputs=inputs)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(output, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
    print(f'{len(inputs)} hashed sources, zero integrator steps, guard refusals reproduced: size and single geometry')


if __name__ == '__main__':
    main()
