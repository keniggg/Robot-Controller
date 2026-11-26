"""Derive a dynamic A component model; retain every original physical value."""
import difflib
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from .evidence import reference, write_new, plain
from .a_model_semantics import restore_semantics

STATIC_RUN = 'mujoco-52e0885f9ada4c02bc3637370d7edf99'
STATIC_MODEL = 'cc2cf099ce36a5e02f6e8d43939f3cb8a1d61c92cf8c9cfba7a7007994ea0c3f'
STATIC_ZIP = '930af8c6713eb164214e201c8d80462fab226411075bedf938a665fa8e445ed2'
WORKSPACE = Path(__file__).resolve().parents[1]
BLOCKERS = [
    'Existing lift backend prescribes qpos/qvel during stepping; forbidden for this experiment.',
    'No accepted A dynamic approach/closure/lift controller and trajectory; B finger mapping is incompatible.',
    'A optical model, unknown perception, MoveIt and production task closed loop are not validated here.',
]


def structure(element):
    return element.tag, sorted(element.attrib.items()), [structure(e) for e in element]


def derive_xml(source, inject_actuators):
    original = ET.fromstring(source)
    if original.find('actuator') is not None:
        raise ValueError('expected the confirmed A static source without actuators')
    derived = ET.fromstring(inject_actuators(source))
    target = derived.find(".//body[@name='diagnostic_target']")
    if target is None or target.find('joint') is not None or target.find('freejoint') is not None:
        raise ValueError('expected the confirmed fixed diagnostic target')
    ET.SubElement(target, 'freejoint', name='diagnostic_target_free')
    for actuator in derived.find('actuator'):
        name = actuator.get('joint')
        joint = derived.find(".//joint[@name='%s']" % name)
        if joint is None or joint.get('actuatorfrcrange') is None:
            raise ValueError('missing original joint effort limit')
        # Actuator coefficients come unchanged from the existing backend.
        # A finger coordinates are direct displacement, not the B zero point.
        bounds = {'left_finger': '-0.025 0', 'right_finger': '0 0.025'}.get(name, joint.get('range'))
        actuator.set('ctrllimited', 'true'); actuator.set('ctrlrange', bounds)
        actuator.set('forcelimited', 'true'); actuator.set('forcerange', joint.get('actuatorfrcrange'))
    check = ET.fromstring(ET.tostring(derived, encoding='unicode'))
    check.remove(check.find('actuator'))
    body = check.find(".//body[@name='diagnostic_target']")
    body.remove(body.find('freejoint'))
    if structure(check) != structure(original):
        raise ValueError('derivation changed an original physical/model attribute')
    return ET.tostring(derived, encoding='unicode')


def load_engine():
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    os.environ.setdefault('MUJOCO_GL', 'disable')
    sys.path.insert(0, str(WORKSPACE/'.runtime/mujoco-3.2.3'))
    import mujoco as mj
    import numpy as np
    import mujoco_digital_twin_server as engine
    if mj.__version__ != '3.2.3':
        raise RuntimeError('MuJoCo version mismatch')
    return mj, np, engine


def prepare(output, static_scene, static_zip, run_id, profile='original', opening_m=None):
    mj, np, engine = load_engine()
    original_manifest = json.loads((static_scene/'manifest.json').read_bytes())
    if (original_manifest['run_id'] != STATIC_RUN or original_manifest['model_sha256'] != STATIC_MODEL
            or reference(static_zip)['sha256'] != STATIC_ZIP):
        raise ValueError('confirmed static A identity mismatch')
    for name, digest in original_manifest['files'].items():
        if reference(static_scene/name)['sha256'] != digest:
            raise ValueError('A source asset changed: '+name)
    scene = output/'scene'; scene.mkdir(); (scene/'assets').mkdir()
    for name in original_manifest['files']:
        if name.startswith('assets/'):
            (scene/name).write_bytes((static_scene/name).read_bytes())
    source = (static_scene/'model.xml').read_text()
    derived = derive_xml(source, engine._inject_actuators)
    derived, semantic_audit = restore_semantics(derived, profile)
    (scene/'model.xml').write_text(derived)
    # Sensor installation may subsequently derive scene/model.xml before
    # publication. Keep this audited dynamics-only input at an immutable path.
    base_model = output/'dynamic_model_before_sensor.xml'
    base_model.write_bytes((scene/'model.xml').read_bytes())
    (output/'model_diff.patch').write_text(''.join(difflib.unified_diff(
        source.splitlines(True), derived.splitlines(True), fromfile='confirmed_A_static.xml', tofile='derived_A_dynamic.xml')))
    original = mj.MjModel.from_xml_path(str(static_scene/'model.xml'))
    model = mj.MjModel.from_xml_path(str(scene/'model.xml'))
    original_data = mj.MjData(original)
    source_frame = json.loads((static_scene/'frames.json').read_bytes())[0]
    mj.mj_setState(original, original_data, np.array(source_frame['state']), original_manifest['state_spec'])
    if (original.nq, original.nv, original.nu) != (8, 8, 0) or (model.nq, model.nv, model.nu) != (15, 14, 8):
        raise ValueError('unexpected A freejoint/actuator layout')
    options = {}
    for key in dir(original.opt):
        if key.startswith('_'): continue
        value = getattr(original.opt, key)
        if not isinstance(value, (int, float, np.ndarray)): continue
        if key == 'integrator' and 'implicit' in profile:
            if int(model.opt.integrator) != int(mj.mjtIntegrator.mjINT_IMPLICITFAST):
                raise ValueError('unexpected numerical integration method')
            continue
        if not np.array_equal(value, getattr(model.opt, key)):
            raise ValueError('original solver/physics option changed: '+key)
        options[key] = plain(value)
    fields = ['body_mass', 'body_inertia', 'body_pos', 'body_quat', 'body_ipos', 'body_iquat',
              'geom_type', 'geom_pos', 'geom_quat', 'geom_size', 'geom_friction',
              'geom_solref', 'geom_solimp', 'geom_contype', 'geom_conaffinity', 'geom_rgba']
    for key in fields:
        if not np.array_equal(getattr(original, key), getattr(model, key)):
            raise ValueError('original compiled physical values changed: '+key)
    backend = engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False)
    backend._mujoco = mj
    names = list(engine.ARM_JOINT_NAMES)+['left_finger', 'right_finger']
    joints = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, n) for n in names]
    actuators = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, n+'_act') for n in names]
    targets = np.array([original_data.qpos[original.jnt_qposadr[
        mj.mj_name2id(original, mj.mjtObj.mjOBJ_JOINT, n)]] for n in names])
    if opening_m is not None:
        if not 0 < opening_m <= .05:
            raise ValueError('initial opening must respect unchanged 50mm limit')
        targets[-2:] = [-opening_m/2, opening_m/2]
    target_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'diagnostic_target')
    spec = mj.mjtState.mjSTATE_INTEGRATION
    audit = dict(schema=1, original_manifest=reference(static_scene/'manifest.json'),
        original_model=reference(static_scene/'model.xml'), original_zip=reference(static_zip),
        source_asset_hashes={k:v for k,v in original_manifest['files'].items() if k.startswith('assets/')},
        derived_model=reference(base_model), derived_model_scope='dynamics before optional sensor installation',
        modifications=['add one target freejoint',
            'add eight existing position servos with A joint effort limits and bounded control ranges'],
        semantic_corrections=semantic_audit, actual_integrator=int(model.opt.integrator),
        initial_opening_request_m=opening_m, equality_data=model.eq_data.tolist(),
        collision_exclusion_signatures=model.exclude_signature.tolist(),
        unchanged_compiled_fields=fields, original_options_preserved=options,
        source_controller=reference(WORKSPACE/'tools/mujoco_digital_twin_server.py'),
        reused_methods=['_inject_actuators', '_command_arm_joint_positions', '_numerical_instability_events'],
        deliberately_not_called=['_simulate_validated_grasp', '_simulate_close_contact', '_simulate_lift',
                                 '_set_arm_qpos', '_apply_velocity_consistent_arm_reference'],
        actuator_ctrlrange=model.actuator_ctrlrange.tolist(), actuator_forcerange=model.actuator_forcerange.tolist(),
        actuator_gainprm=model.actuator_gainprm.tolist(), actuator_biasprm=model.actuator_biasprm.tolist(),
        body_mass_kg=model.body_mass.tolist(), body_inertia_kg_m2=model.body_inertia.tolist(),
        original_joint_ranges=model.jnt_range[:8].tolist(), target_mass_kg=float(model.body_mass[target_id]),
        target_inertia_kg_m2=model.body_inertia[target_id].tolist(), support_mocap_preserved_but_never_moved=True,
        qpos_writes='initialization/reset only', initial_joint_targets=targets.tolist(),
        grasp_status='BLOCKED', grasp_blockers=BLOCKERS,
        uncalibrated_assumptions=['existing B servo gains reused as a candidate for A, not A-calibrated',
            'solver/material defaults preserved except the explicitly recorded integration-method comparison',
            'original convex collision approximations and recorded material values retained',
            '50mm control targets limited to +/-25mm A finger displacement; actual geometry measured'],
        nq=model.nq, nv=model.nv, nu=model.nu, state_spec=int(spec), state_size=mj.mj_stateSize(model,spec))
    write_new(output/'model_audit.json', audit)
    files={name:reference(scene/name)['sha256'] for name in original_manifest['files'] if name.startswith('assets/')}
    files['model.xml']=reference(scene/'model.xml')['sha256']
    manifest=dict(schema=1,run_id=run_id,mujoco_version=mj.__version__,model_sha256=files['model.xml'],files=files,
        nq=model.nq,nv=model.nv,nu=model.nu,state_spec=int(spec),state_size=mj.mj_stateSize(model,spec),
        timestep_sec=float(model.opt.timestep),hardware_connected=False,capture_kind='a_dynamic_component',
        recorded_frames_scope='one actual initialized derived-model mj_getState before baseline; zero steps in this frame',
        view_label='A dynamic gravity/held-arm baseline; autonomous grasp and lift BLOCKED',
        complete_task_end_to_end=False,calibrated_to_current_robot=False,gripper_max_gap_m=.05,
        source_static_run_id=STATIC_RUN,source_static_model_sha256=STATIC_MODEL,model_audit=reference(output/'model_audit.json'))
    return dict(mj=mj,np=np,engine=engine,model=model,backend=backend,manifest=manifest,scene=scene,
                joints=joints,actuators=actuators,targets=targets,target_id=target_id,spec=spec)
