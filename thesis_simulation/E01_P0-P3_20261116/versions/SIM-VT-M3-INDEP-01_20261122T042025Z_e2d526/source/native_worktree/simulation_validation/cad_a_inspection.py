"""Inspect the user-confirmed A CAD without activating a physics model.

Imports the frozen production URDF and meshes unchanged, uses mj_forward and
offscreen rendering, and forbids mj_step. The output is a review artifact, not
a viewer publication, sensor packet, task result or production deployment.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from .evidence import reference, checked_path, write_new
from .regular_box_scenarios import DEFAULT_CONTRACT_SOURCE, WORKSPACE

CONFIRMED_PALM_SHA256 = 'ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan', 'inspect'), nargs='?', default='plan')
    parser.add_argument('--contract-source', type=Path, default=DEFAULT_CONTRACT_SOURCE)
    parser.add_argument('--reference-run', type=Path, required=True)
    args = parser.parse_args()
    contract = json.loads(args.contract_source.read_bytes())
    urdf = checked_path(dict(path=contract['model_path'], sha256=contract['model_sha256']))
    palm_path = WORKSPACE / 'src/real-arm/alicia_d_descriptions/meshes/Grasp_base.STL'
    if reference(palm_path)['sha256'] != CONFIRMED_PALM_SHA256:
        raise ValueError('user-confirmed A mesh changed')
    if args.operation == 'plan':
        print(json.dumps(dict(selected='A', source=reference(urdf), palm=reference(palm_path),
                              operation='read_only_plan', physics_activation=False)))
        return 0
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated inspection required')
    from .virtual_rgbd import graphics, projection_check
    mj = graphics()
    import numpy as np
    import cv2
    from tf.transformations import quaternion_from_matrix
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    source = args.reference_run.resolve(strict=True)
    old_manifest = json.loads((source / 'scene/manifest.json').read_bytes())
    for name, expected in old_manifest['files'].items():
        if reference(source / 'scene' / name)['sha256'] != expected:
            raise ValueError('reference scene changed: ' + name)
    old_model = mj.MjModel.from_xml_path(str(source / 'scene/model.xml'))
    old_data = mj.MjData(old_model)
    old_state = json.loads((source / 'latest.json').read_bytes())
    if old_state['run_id'] != old_manifest['run_id']:
        raise ValueError('reference state identity mismatch')
    mj.mj_setState(old_model, old_data, np.array(old_state['state']), old_manifest['state_spec'])
    mj.mj_forward(old_model, old_data)

    def forbidden_step(*args, **kwargs):
        raise RuntimeError('inspection does not authorize physical stepping')

    mj.mj_step = mj.mj_step1 = mj.mj_step2 = forbidden_step
    assets = output / 'assets'
    assets.mkdir()
    robot = ET.fromstring(urdf.read_text())
    source_assets = {}
    for mesh in robot.findall('.//mesh'):
        name = mesh.get('filename', '')
        prefix = 'package://alicia_d_descriptions/meshes/'
        if not name.startswith(prefix) or Path(name).name != name[len(prefix):]:
            raise ValueError('unbound URDF mesh reference')
        path = WORKSPACE / 'src/real-arm/alicia_d_descriptions/meshes' / Path(name).name
        destination = assets / Path(name).name
        if not destination.exists():
            destination.write_bytes(path.read_bytes())
        source_assets[Path(name).name] = reference(path)
        if reference(destination)['sha256'] != source_assets[Path(name).name]['sha256']:
            raise ValueError('copied A mesh differs')
        mesh.set('filename', Path(name).name)
    # Asset relocation only. No URDF origin, scale, mass, inertia or limit edits.
    robot.find('mujoco/compiler').set('meshdir', str(assets))
    relocated = output / 'relocated_A.urdf'
    relocated.write_text(ET.tostring(robot, encoding='unicode'))
    imported = mj.MjModel.from_xml_path(str(relocated))
    converted = output / 'imported_A.xml'
    mj.mj_saveLastXML(str(converted), imported)
    names = ['Joint%d' % i for i in range(1, 7)]
    fk = SerialUrdfFk(urdf.read_text(), names)
    palm_fk = SerialUrdfFk(urdf.read_text(), names, tool='Link6')
    local_tool = np.linalg.inv(palm_fk([0.]*6)) @ fk([0.]*6)
    arrays_path = checked_path(dict(path=str(args.contract_source.with_name('source.npz')),
                                   sha256=contract['source_npz_sha256']))
    with np.load(arrays_path) as arrays:
        handeye = arrays['tool_from_camera'].copy()
    conversion = np.eye(4)
    conversion[:3, :3] = [[0, 0, -1], [-1, 0, 0], [0, 1, 0]]
    mount = local_tool @ handeye @ conversion
    q = quaternion_from_matrix(mount)
    camera = contract['source']['camera']
    w, h = camera['width'], camera['height']
    root = ET.parse(converted).getroot()
    root.find('compiler').set('meshdir', 'assets')
    body = root.find(".//body[@name='Link6']")
    if body is None:
        raise ValueError('A import must retain Link6')
    ET.SubElement(body, 'camera', dict(name='unknown_rgbd', mode='fixed',
        pos=' '.join(map(str, mount[:3, 3])), quat=' '.join(map(str, [q[3], q[0], q[1], q[2]])),
        resolution=f'{w} {h}', sensorsize='1 1', focal=f"{camera['fx']/w} {camera['fy']/h}",
        principal=f"{(w/2-camera['cx']-.5)/w} {(camera['cy']+.5-h/2)/h}", ipd='0'))
    old_root = ET.parse(source / 'scene/model.xml').getroot()
    statistic = root.find('statistic')
    if statistic is not None:
        root.remove(statistic)
    # Match the original clipping domain for an optical A/B comparison only.
    root.append(copy.deepcopy(old_root.find('statistic')))
    visual = root.find('visual')
    if visual is None:
        visual = ET.SubElement(root, 'visual')
    global_element = visual.find('global')
    if global_element is None:
        global_element = ET.SubElement(visual, 'global')
    global_element.set('offwidth', str(w)); global_element.set('offheight', str(h))
    world = root.find('worldbody')
    ET.SubElement(world, 'light', dict(pos='0 0 1.3', dir='0 0 -1', directional='true'))
    # A static copy of the previously recorded object/support for image
    # comparison. There is no new dynamic object trajectory in this artifact.
    target_id = mj.mj_name2id(old_model, mj.mjtObj.mjOBJ_BODY, 'target_object')
    target = ET.SubElement(world, 'body', dict(name='diagnostic_target',
        pos=' '.join(map(str, old_data.xpos[target_id])),
        quat=' '.join(map(str, old_data.xquat[target_id]))))
    target.append(copy.deepcopy(old_root.find(".//geom[@name='target_obb']")))
    world.append(copy.deepcopy(old_root.find(".//body[@name='detected_support']")))
    candidate = output / 'inspection_scene.xml'
    candidate.write_text(ET.tostring(root, encoding='unicode'))
    model = mj.MjModel.from_xml_path(str(candidate))
    data = mj.MjData(model)
    joint_ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, n) for n in names]
    body_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'Link6')
    rng = np.random.default_rng(20261104)
    poses = [np.zeros(6), np.array(contract['current_joint_positions'])]
    poses += list(rng.uniform(fk.limits[:, 0], fk.limits[:, 1], (24, 6)))
    errors = []
    for joints in poses:
        for j, value in zip(joint_ids, joints):
            data.qpos[model.jnt_qposadr[j]] = value
        mj.mj_forward(model, data)
        actual = np.eye(4)
        actual[:3, 3] = data.xpos[body_id]
        actual[:3, :3] = data.xmat[body_id].reshape(3, 3)
        actual = actual @ local_tool
        expected = fk(joints)
        errors.append(dict(position_m=float(np.linalg.norm(actual[:3, 3]-expected[:3, 3])),
            rotation_matrix_max_abs=float(np.max(np.abs(actual[:3, :3]-expected[:3, :3])))))
    for j, value in zip(joint_ids, contract['current_joint_positions']):
        data.qpos[model.jnt_qposadr[j]] = value
    # Geometric inspection at a 50 mm aperture: each original A finger moves
    # 25 mm. This is not an actuator/public feedback calibration or a command.
    for name, position in [('left_finger', -.025), ('right_finger', .025)]:
        j = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[j]] = position
    mj.mj_forward(model, data)
    cam = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, 'unknown_rgbd')
    pose = np.eye(4)
    pose[:3, 3] = data.cam_xpos[cam]; pose[:3, :3] = data.cam_xmat[cam].reshape(3, 3)
    pose = pose @ conversion.T
    with mj.Renderer(model, h, w) as renderer:
        renderer.update_scene(data, camera='unknown_rgbd')
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering(); depth = renderer.render().copy()
        renderer.disable_depth_rendering(); renderer.enable_segmentation_rendering()
        segmentation = renderer.render().copy()
    cv2.imwrite(str(output / 'A_camera_rgb.png'), rgb[:, :, ::-1])
    np.save(output / 'A_depth_m.npy', depth, allow_pickle=False)
    check = projection_check(dict(np=np, mujoco=mj, model=model,
        contract=dict(source=dict(camera=camera))), data, depth, pose)
    visible = {}
    mask = segmentation[:, :, 1] == mj.mjtObj.mjOBJ_GEOM
    for g in np.unique(segmentation[:, :, 0][mask]):
        name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[g]))
        visible[name] = visible.get(name, 0) + int(np.sum(mask & (segmentation[:, :, 0] == g)))
    values = []
    for n in names + ['left_finger', 'right_finger']:
        a = mj.mj_name2id(imported, mj.mjtObj.mjOBJ_JOINT, n)
        b = mj.mj_name2id(old_model, mj.mjtObj.mjOBJ_JOINT, n)
        values.append(dict(joint=n, original_A_range=imported.jnt_range[a].tolist(),
                           old_B_range=old_model.jnt_range[b].tolist()))
    result = dict(schema=1, kind='confirmed_A_static_inspection', selected_CAD='A',
        source_urdf=reference(urdf), source_meshes=source_assets,
        source_recorded_state=reference(source / 'latest.json'),
        inspection_model=reference(candidate), real_mj_step_calls=0,
        physics_activation=False, sensor_delivered=False, production_modified=False,
        hardware_connected=False, full_task_end_to_end=False,
        kinematics=dict(poses=len(errors), max_position_error_m=max(x['position_m'] for x in errors),
                        max_rotation_matrix_error=max(x['rotation_matrix_max_abs'] for x in errors)),
        camera_check=check, visible_pixels_by_body=visible, pixels=w*h,
        robot_joint_limit_comparison=values,
        robot_total_mass_A_kg=float(imported.body_mass.sum()),
        old_B_robot_mass_kg=float(old_model.body_mass.sum()-old_model.body_mass[target_id]),
        optical_sensor_accepted=check['passed'] and not check['optical_origin_occlusion_unresolved'],
        note='Review only. A and B differ in geometry/dynamics and finger coordinates; no physical model was activated.')
    write_new(output / 'results.json', result)
    (output / 'trajectory.jsonl').write_text('')
    (output / 'events.jsonl').write_text(json.dumps(dict(event='static_A_inspection', mj_step_calls=0))+'\n')
    (output / 'analysis_summary.md').write_text('A 模型静态检查：只编译原 URDF、执行 FK 与渲染；物理步数 0，未交给算法。\n\n'
        +json.dumps({k:v for k,v in result.items() if k not in ('source_meshes','camera_check')}, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('source_meshes','camera_check','robot_joint_limit_comparison')}, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
