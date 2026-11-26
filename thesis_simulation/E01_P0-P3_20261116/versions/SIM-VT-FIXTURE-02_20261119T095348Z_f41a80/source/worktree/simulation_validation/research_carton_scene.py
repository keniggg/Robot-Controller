"""Source-pinned E02-B carton overlay and one stationary native component."""
import copy
import difflib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from .a_dynamic_model import structure
from .evidence import checked_path, read_json, reference, write_new

APPEARANCE = {
    'texture': 'carton_observed_texture',
    'material': 'carton_surface_material',
    'skin': 'carton_top_skin',
}
SOURCE_GROUP = 'SIM-VT-FIXTURE-02_carton_fixed_scene_development_01'


def add_arguments(parser):
    parser.add_argument('--research-carton-scene', type=Path)
    parser.add_argument('--research-carton-admission', type=Path)


def validate_scope(args):
    """Limit this research branch to original servo holding with no motion owner."""
    if args.research_carton_scene is None:
        if args.research_carton_admission is not None:
            raise ValueError('RESEARCH_CARTON_ADMISSION_WITHOUT_SCENE')
        return
    conflicts = ('world_object', 'initial_checkpoint', 'trajectory_component', 'motion_stage',
                 'production_graph_config', 'native_moveit_build', 'virtual_execution',
                 'render_session', 'pipelined_rgbd', 'process_rgbd', 'sensor_fault', 'baseline_result',
                 'main_motion_speed_component', 'export_sensor_packet', 'diagnostic_rgbd_hz',
                 'mimic_solver_contrast')
    required = ('initial_scene', 'nominal_camera_registration', 'measured_camera_configuration',
                'qualify_stability', 'telemetry_rgbd', 'record_sensor_stream')
    if (any(getattr(args, name, None) for name in conflicts)
            or not all(getattr(args, name, None) for name in required)
            or args.profile != 'mimic_adjacent_implicit' or args.rounds != 1
            or args.round_sim_sec != 4. or args.max_wall_sec != 45. or args.time_scale != 1.
            or args.opening_m is None or not 0 < args.opening_m <= .05):
        raise ValueError('RESEARCH_CARTON_REQUIRES_ONE_FIXED_SCENE_STATIONARY_OBSERVATION')
    if not getattr(args, 'audit_only', False) and args.research_carton_admission is None:
        raise ValueError('RESEARCH_CARTON_NATIVE_PREFLIGHT_REQUIRED')


def checked_spec(path):
    spec = json.loads(path.read_bytes())
    if (spec.get('kind') != 'research_carton_scene' or spec.get('source_group_id') != SOURCE_GROUP
            or spec.get('r1583_source_number') != 1562):
        raise ValueError('RESEARCH_CARTON_SCENE_IDENTITY')
    return spec


def parse(ref):
    return ET.parse(checked_path(ref)).getroot()


def target(root):
    item = root.find("./worldbody/body[@name='diagnostic_target']")
    if item is None:
        raise ValueError('RESEARCH_CARTON_TARGET_BODY_REQUIRED')
    return item


def without_object(root, *, carton=False):
    result = copy.deepcopy(root)
    result.find('worldbody').remove(target(result))
    if carton:
        assets = result.find('asset')
        for tag, name in APPEARANCE.items():
            item = assets.find(f"./{tag}[@name='{name}']")
            if item is None:
                raise ValueError('RESEARCH_CARTON_APPEARANCE_ASSET_MISSING')
            assets.remove(item)
    return structure(result)


def compare_compiled(actual, expected, np):
    """Compare integration, robot, contact and optics arrays against frozen E02-B."""
    names = (
        'body_parentid', 'body_jntadr', 'body_geomadr', 'body_pos', 'body_quat', 'body_mass',
        'body_inertia', 'body_ipos', 'body_iquat', 'qpos0', 'jnt_type', 'jnt_axis', 'jnt_pos',
        'jnt_range', 'jnt_qposadr', 'jnt_dofadr', 'jnt_limited', 'jnt_actfrcrange',
        'dof_damping', 'dof_armature', 'dof_frictionloss', 'geom_bodyid', 'geom_type',
        'geom_dataid', 'geom_size', 'geom_pos', 'geom_quat', 'geom_friction', 'geom_contype',
        'geom_conaffinity', 'geom_solref', 'geom_solimp', 'geom_margin', 'geom_gap', 'geom_group',
        'geom_rgba', 'actuator_trnid', 'actuator_ctrlrange', 'actuator_forcerange',
        'actuator_ctrllimited', 'actuator_forcelimited', 'actuator_gainprm', 'actuator_biasprm',
        'eq_type', 'eq_data', 'eq_solref', 'eq_solimp', 'exclude_signature', 'cam_bodyid',
        'cam_pos', 'cam_quat', 'cam_resolution', 'cam_intrinsic', 'mesh_vert', 'mesh_face',
        'skin_vert', 'skin_face', 'skin_texcoord',
    )
    mismatches = [name for name in names if not np.array_equal(getattr(actual, name), getattr(expected, name))]
    options = [name for name in dir(actual.opt) if not name.startswith('_')
               and isinstance(getattr(actual.opt, name), (int, float, np.ndarray))]
    mismatches += ['opt.' + name for name in options
                   if not np.array_equal(getattr(actual.opt, name), getattr(expected.opt, name))]
    if mismatches:
        raise ValueError('RESEARCH_CARTON_COMPILED_DIFFERENCE: ' + ','.join(mismatches))
    return list(names) + ['opt.' + name for name in options]


def install(context, spec_path, args):
    """Overlay only the frozen target and appearance after original camera derivation."""
    spec = checked_spec(spec_path)
    parent_manifest = read_json(spec['r1583_scene_manifest'])
    r1583_plan = read_json(spec['r1583_plan'])
    plan_refs = {
        'static_manifest': reference(args.static_scene / 'manifest.json'),
        'static_zip': reference(args.static_zip),
        'nominal_camera_registration': reference(args.nominal_camera_registration),
        'measured_camera_configuration': reference(args.measured_camera_configuration),
    }
    if any(r1583_plan[key] != value for key, value in plan_refs.items()):
        raise ValueError('RESEARCH_CARTON_ORIGINAL_SOURCE_OR_CAMERA_DIFFERENCE')
    source_manifest = read_json(spec['source1562_manifest'])
    if not source_manifest.get('canonical_source_sha256'):
        raise ValueError('RESEARCH_CARTON_ORIGINAL_SOURCE_MANIFEST_INVALID')
    if (parent_manifest.get('model_sha256') != spec['r1583_model']['sha256']
            or parent_manifest.get('source_static_model_sha256') !=
               context['manifest']['source_static_model_sha256']
            or parent_manifest.get('optical_profile') != 'measured_mount_ideal_D405_A_optics'):
        raise ValueError('RESEARCH_CARTON_R1583_PARENT_IDENTITY')
    if not context.get('measured_camera'):
        raise ValueError('RESEARCH_CARTON_MEASURED_CAMERA_REQUIRED')
    parent = parse(spec['r1583_model'])
    scene = context['scene']
    scene_xml = scene / 'model.xml'
    parent_for_compare = copy.deepcopy(parent)
    mimic = parent_for_compare.find("./equality/joint[@name='A_urdf_finger_mimic']")
    if mimic is None or mimic.attrib.pop('solref', None) != '0.004 1':
        raise ValueError('RESEARCH_CARTON_R1583_FROZEN_MIMIC_IDENTITY')
    # r1583 used its own valid 40x30x12.5 mm primitive. Recompute that
    # historical comparison model with the original pure derivation function.
    # It supplies parent evidence only and never owns the active target.
    from .world_object import derive_xml
    mj, np = context['mj'], context['np']
    rebuilt = context['model']
    original_geom = mj.mj_name2id(rebuilt,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    historical_object = r1583_plan['world_object']
    known_parent_xml, _ = derive_xml(scene_xml.read_text(), read_json(historical_object),
        float(rebuilt.body_mass[context['target_id']]), (2 * rebuilt.geom_size[original_geom]).tolist())
    if structure(ET.fromstring(known_parent_xml)) != structure(parent_for_compare):
        raise ValueError('RESEARCH_CARTON_REBUILT_PARENT_SEMANTICS_DIFFER')
    # Use the measured-camera parent accepted by r1583, including its
    # original coupled-finger dynamics. Do not invoke the separately
    # scoped source1562 mimic comparison flag in this stationary study.
    derived_parent = copy.deepcopy(parent)
    parent_meshes = {name: sha for name, sha in parent_manifest['files'].items() if name.startswith('assets/')}
    if len(parent_meshes) != 11 or any(reference(scene / name)['sha256'] != sha for name, sha in parent_meshes.items()):
        raise ValueError('RESEARCH_CARTON_ORIGINAL_ROBOT_MESH_DIFFERENCE')

    frozen_path = checked_path(spec['frozen_carton_model'])
    frozen = ET.parse(frozen_path).getroot()
    physics = read_json(spec['frozen_physics'])['model']
    texture = checked_path(spec['texture'])
    if (physics['object_id'] != 'CARTON_REAL_001' or physics['physics_proxy_grade'] != 'assumed'
            or physics['model_sha256'] != spec['frozen_carton_model']['sha256']
            or physics['source_a_model_sha256'] != spec['r1583_model']['sha256']
            or physics['provenance_paths']['source_reference_manifest_sha256'] != spec['r1583_scene_manifest']['sha256']
            or physics['texture_sha256'] != spec['texture']['sha256']
            or without_object(parent) != without_object(frozen, carton=True)):
        raise ValueError('RESEARCH_CARTON_FROZEN_RESOURCE_OR_OVERLAY_SCOPE_DIFFERENCE')
    frozen_body = target(frozen)
    frozen_assets = frozen.find('asset')
    if frozen_assets.find("./texture[@name='carton_observed_texture']").get('file') != texture.name:
        raise ValueError('RESEARCH_CARTON_TEXTURE_NAME_DIFFERENCE')
    for tag, name in APPEARANCE.items():
        derived_parent.find('asset').append(copy.deepcopy(frozen_assets.find(f"./{tag}[@name='{name}']")))
    world = derived_parent.find('worldbody')
    slot = list(world).index(target(derived_parent))
    world.remove(target(derived_parent))
    world.insert(slot, copy.deepcopy(frozen_body))
    if structure(derived_parent) != structure(frozen):
        raise ValueError('RESEARCH_CARTON_FINAL_XML_STRUCTURE_DIFFERS')

    rebuilt_parent_path = scene.parent / 'research_carton_rebuilt_parent.xml'
    rebuilt_parent_path.write_bytes(scene_xml.read_bytes())
    parent_mj_path = scene / 'research_carton_verified_parent.xml'
    parent_mj_path.write_bytes(checked_path(spec['r1583_model']).read_bytes())
    (scene / texture.name).write_bytes(texture.read_bytes())
    candidate = scene / 'research_carton_candidate.xml'
    candidate.write_text(ET.tostring(derived_parent, encoding='unicode'))
    derived_for_compare = scene / 'research_carton_parent_before_historical_mimic.xml'
    derived_for_compare.write_text(known_parent_xml)
    from .mimic_solver_contrast import check_compiled
    comparison = check_compiled(mj.MjModel.from_xml_path(str(derived_for_compare)),
                                mj.MjModel.from_xml_path(str(parent_mj_path)), mj, np)
    model = mj.MjModel.from_xml_path(str(candidate))
    expected = mj.MjModel.from_xml_path(str(frozen_path))
    compared = compare_compiled(model, expected, np)
    body_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'diagnostic_target')
    target_geom = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, 'target_obb')
    side = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, 'carton_side_proxy')
    joint = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, 'diagnostic_target_free')
    box = physics['contact_box']
    if ((model.nq, model.nv, model.nu) != (15, 14, 8) or model.opt.timestep != .002
            or model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE
            or model.geom_type[target_geom] != mj.mjtGeom.mjGEOM_BOX
            or list(np.where(model.geom_bodyid == body_id)[0]) != [target_geom, side]
            or (model.geom_contype[target_geom], model.geom_conaffinity[target_geom]) != (1, 1)
            or (model.geom_contype[side], model.geom_conaffinity[side]) != (0, 0)
            or not np.array_equal(2 * model.geom_size[target_geom], box['full_dimensions_m'])
            or model.body_mass[body_id] != box['mass_kg']
            or not np.array_equal(model.body_inertia[body_id], box['inertia_assumed_kg_m2'])
            or not np.array_equal(model.geom_friction[target_geom], box['friction_assumed'])):
        raise ValueError('RESEARCH_CARTON_COMPILED_CONTACT_OR_DYNAMICS_CONTRACT')
    candidate.replace(scene_xml)
    model_ref = reference(scene_xml)
    delta = scene.parent / 'research_carton_serialization.diff'
    delta.write_text(''.join(difflib.unified_diff(frozen_path.read_text().splitlines(True),
        scene_xml.read_text().splitlines(True), fromfile='frozen_E02B', tofile='generated_carton')))
    receipt = write_new(scene.parent / 'research_carton_model.json', dict(schema=1, passed=True,
        source_group_id=SOURCE_GROUP, research_scene=reference(spec_path), source1562=spec['source1562_manifest'],
        original_parent=spec['r1583_model'], rebuilt_parent=reference(rebuilt_parent_path),
        verified_parent=reference(parent_mj_path), verified_historical_primitive=historical_object,
        derived_before_historical_mimic=reference(derived_for_compare), restored_mother_compiled_difference=comparison,
        robot_meshes=parent_meshes, input_carton=spec['frozen_carton_model'], physics=spec['frozen_physics'],
        generated_model=model_ref, bytes_match_frozen=(model_ref['sha256'] == spec['frozen_carton_model']['sha256']),
        xml_structural_match_frozen=True, serialization_delta=reference(delta), matched_fields=compared,
        model_layout=[model.nq, model.nv, model.nu], timestep_s=float(model.opt.timestep),
        texture=reference(scene / texture.name), physics_assumptions=box,
        compilation_steps=0, sole_contact_geom='target_obb'))
    context.update(model=model, target_id=body_id, research_carton_scene=receipt)
    context['manifest'].update(model_sha256=model_ref['sha256'], research_carton_scene=receipt,
                               source_group_id=SOURCE_GROUP)
    context['manifest']['files']['model.xml'] = model_ref['sha256']
    context['manifest']['files'][texture.name] = spec['texture']['sha256']
    return receipt


def check_live_admission(path, model_ref, spec, initial_scene, actual, opening_m):
    """Bind the dry-run outputs to the worker's independently built model and state."""
    data = json.loads(path.read_bytes())
    if (data.get('kind') != 'research_carton_fixed_observation_admission'
            or data.get('source_group_id') != SOURCE_GROUP or data.get('passed') is not True
            or data.get('scope') != 'stationary_original_servo_only'
            or data.get('research_scene') != reference(spec)
            or data.get('initial_scene') != reference(initial_scene)
            or data.get('model_sha256') != model_ref['sha256']
            or data.get('initial_qpos') != actual['initial_qpos'] or data.get('opening_m') != opening_m):
        raise ValueError('RESEARCH_CARTON_ADMISSION_BINDING_MISMATCH')
    fcl = read_json(data['native_fcl_receipt'])
    audit = read_json(data['worker_preflight_receipt'])
    if (fcl.get('status') != 'PASS_STATIC_FCL_CHECK' or fcl.get('native_result', {}).get('valid') is not True
            or fcl['inputs']['model']['sha256'] != model_ref['sha256']
            or fcl['inputs']['initial_scene'] != reference(initial_scene)
            or 2 * fcl['request']['right_finger_position_m'] != opening_m
            or audit.get('passed') is not True or audit.get('model_sha256') != model_ref['sha256']
            or audit.get('initial_qpos') != actual['initial_qpos']):
        raise ValueError('RESEARCH_CARTON_NATIVE_MODEL_OR_FCL_PROOF_INVALID')
    return reference(path)


def plan_refs(args):
    if args.research_carton_scene is None:
        return {}
    return {'research_carton_scene': reference(args.research_carton_scene),
            'research_carton_admission': (reference(args.research_carton_admission)
                                          if args.research_carton_admission else None)}


def require_stationary_contact(pairs, motion_contact_failure):
    failure = motion_contact_failure(pairs)
    if failure:
        raise ValueError(failure)
    if not any(pair['target_support'] and pair['distance_m'] <= 1e-9 for pair in pairs):
        raise ValueError('RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING')


def check_initial(context, data, pairs, aperture, motion_contact_failure, args):
    model, np = context['model'], context['np']
    command = context['targets']
    joints = context['joints']
    measured = data.qpos[model.jnt_qposadr[joints]]
    output = context['scene'].parent
    reason = None
    if data.time != 0. or not np.isfinite(data.qpos).all() or not np.isfinite(data.ctrl).all():
        reason = 'RESEARCH_CARTON_INITIAL_STATE_CLOCK_OR_NONFINITE'
    elif not np.array_equal(measured, command) or np.any(data.qvel != 0):
        reason = 'RESEARCH_CARTON_INITIAL_STATE_REFERENCE_MISMATCH'
    elif (np.any(data.ctrl < model.actuator_ctrlrange[:, 0]) or
          np.any(data.ctrl > model.actuator_ctrlrange[:, 1])):
        reason = 'CONTROL_LIMIT'
    elif (np.any(measured < model.jnt_range[joints, 0]) or
          np.any(measured > model.jnt_range[joints, 1])):
        reason = 'PHYSICAL_JOINT_LIMIT'
    elif not 0. <= aperture <= .05 + 1e-9:
        reason = 'PHYSICAL_APERTURE_LIMIT'
    else:
        try:
            require_stationary_contact(pairs, motion_contact_failure)
        except ValueError as error:
            reason = str(error)
    if data.ncon and not reason and any(pair['target_support'] and pair['distance_m'] < -1e-9 for pair in pairs):
        reason = 'RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_PENETRATION'
    record = dict(schema=1, passed=reason is None, source_group_id=SOURCE_GROUP, reason=reason,
                  initial_scene=reference(args.initial_scene), model_sha256=context['manifest']['model_sha256'],
                  initial_qpos=data.qpos.tolist(), initial_qvel=data.qvel.tolist(), initial_ctrl=data.ctrl.tolist(),
                  requested_opening_m=args.opening_m, actual_aperture_m=aperture, contacts=pairs,
                  simulation_time_s=float(data.time), mj_step_calls=0,
                  scope='same-model original worker reset and contact classifier, no path or closure')
    write_new(output / 'research_carton_initial.json', record)
    if reason:
        raise ValueError(reason)
    return record
