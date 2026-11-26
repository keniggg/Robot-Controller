"""Private <=40mm opaque primitive worlds; never an algorithm input or prior.

Only object geometry, mass and inertia vary. Density is derived from the
existing synthetic A reference, not a material calibration. Robot, contact,
solver, timestep and control values must stay exactly unchanged.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .evidence import reference, write_new


def validate(value):
    if (not isinstance(value, dict)
            or set(value) != {'schema', 'kind', 'dimensions_m', 'mass_policy'}
            or type(value['schema']) is not int or value['schema'] != 1
            or value['kind'] not in ('private_opaque_box_world', 'private_opaque_cylinder_world',
                                     'private_opaque_sphere_world')
            or value['mass_policy'] != 'preserve_reference_density'):
        raise ValueError('explicit private opaque primitive world configuration required')
    dimensions = value['dimensions_m']
    if (not isinstance(dimensions, list) or len(dimensions) != 3
            or any(type(x) not in (int, float) or not math.isfinite(x)
                   or not .005 <= x <= .040 for x in dimensions)):
        raise ValueError('each primitive dimension must be finite and between 5 and 40 mm')
    if value['kind'] == 'private_opaque_cylinder_world' and dimensions[0] != dimensions[1]:
        raise ValueError('cylinder x/y dimensions must be the same diameter')
    if value['kind'] == 'private_opaque_sphere_world' and len(set(dimensions)) != 1:
        raise ValueError('sphere dimensions must be the same diameter')
    return [float(x) for x in dimensions]


def derive_xml(source, configuration, reference_mass, reference_dimensions):
    dimensions = validate(configuration)
    if (not math.isfinite(reference_mass) or reference_mass <= 0
            or len(reference_dimensions) != 3
            or any(not math.isfinite(x) or x <= 0 for x in reference_dimensions)):
        raise ValueError('positive finite reference density evidence required')
    root = ET.fromstring(source)
    body = root.find(".//body[@name='diagnostic_target']")
    geom = root.find(".//geom[@name='target_obb']")
    if (body is None or geom is None or list(body.findall('geom')) != [geom]
            or geom.get('type', 'sphere') != 'box'):
        raise ValueError('one reference box geometry on the target body required')
    density = reference_mass / math.prod(reference_dimensions)
    # One centered primitive derives its tensor. No runtime mass/inertia or
    # control/state mutation occurs here; density is the frozen A assumption.
    geom.attrib.pop('mass', None)
    geom.set('density', repr(density))
    x, y, z = dimensions
    cylinder = configuration['kind'] == 'private_opaque_cylinder_world'
    sphere = configuration['kind'] == 'private_opaque_sphere_world'
    if sphere:
        radius = x / 2.
        geom.set('type', 'sphere')
        geom.set('size', repr(radius))
        mass = density * 4. * math.pi * radius**3 / 3.
        inertia = [2. * mass * radius**2 / 5.] * 3
    elif cylinder:
        radius = x / 2.
        geom.set('type', 'cylinder')
        geom.set('size', ' '.join(repr(v) for v in (radius, z / 2.)))
        mass = density * math.pi * radius**2 * z
        transverse = mass * (3. * radius**2 + z*z) / 12.
        inertia = [transverse, transverse, mass * radius**2 / 2.]
    else:
        geom.set('size', ' '.join(repr(v / 2.) for v in dimensions))
        mass = density * math.prod(dimensions)
        inertia = [mass * (y*y + z*z) / 12., mass * (x*x + z*z) / 12.,
                   mass * (x*x + y*y) / 12.]
    inertial = body.find('inertial')
    if inertial is None:
        inertial = ET.SubElement(body, 'inertial')
    inertial.attrib.clear()
    inertial.attrib.update(pos='0 0 0', quat='1 0 0 0', mass=repr(mass),
                           diaginertia=' '.join(repr(x) for x in inertia))
    return ET.tostring(root, encoding='unicode'), dict(
        dimensions_m=dimensions, primitive='sphere' if sphere else 'cylinder' if cylinder else 'box',
        density_kg_m3=density, mass_kg=mass,
        inertia_tensor_body_diagonal_kg_m2=inertia,
        reference_mass_kg=reference_mass, reference_dimensions_m=list(reference_dimensions),
        density_hardware_calibrated=False)


def install(c, configuration):
    mj, np, before = c['mj'], c['np'], c['model']
    path = c['scene'] / 'model.xml'
    value = json.loads(Path(configuration).read_bytes())
    validate(value)
    target = mj.mj_name2id(before, mj.mjtObj.mjOBJ_BODY, 'diagnostic_target')
    geom = mj.mj_name2id(before, mj.mjtObj.mjOBJ_GEOM, 'target_obb')
    if (min(target, geom) < 0 or before.geom_bodyid[geom] != target
            or before.geom_type[geom] != mj.mjtGeom.mjGEOM_BOX
            or not np.array_equal(before.geom_pos[geom], np.zeros(3))
            or not np.array_equal(before.geom_quat[geom], [1., 0., 0., 0.])
            or before.geom_rgba[geom, 3] != 1.):
        raise ValueError('centered opaque reference box required')
    source = path.read_bytes()
    derived, properties = derive_xml(source, value, float(before.body_mass[target]),
                                    (2 * before.geom_size[geom]).tolist())
    previous = c['scene'].parent / 'before_world_object.xml'
    with previous.open('xb') as stream:
        stream.write(source)
    path.write_text(derived)
    after = mj.MjModel.from_xml_path(str(path))
    if any(getattr(before, key) != getattr(after, key)
           for key in ('nq', 'nv', 'nu', 'nbody', 'ngeom', 'njnt')):
        raise ValueError('object resizing changed model layout')
    fields = ('body_mass', 'body_inertia', 'body_pos', 'body_quat', 'body_ipos', 'body_iquat',
        'geom_type', 'geom_pos', 'geom_quat', 'geom_size', 'geom_friction', 'geom_solref',
        'geom_solimp', 'geom_contype', 'geom_conaffinity', 'geom_rgba',
        'jnt_range', 'jnt_axis', 'jnt_pos', 'jnt_stiffness',
        'actuator_ctrlrange', 'actuator_forcerange', 'actuator_gainprm', 'actuator_biasprm',
        'eq_data', 'exclude_signature', 'dof_damping', 'dof_armature', 'dof_frictionloss')
    for key in fields:
        old, new = getattr(before, key), getattr(after, key)
        if key.startswith('body_') and key in ('body_mass', 'body_inertia', 'body_ipos', 'body_iquat'):
            keep = np.arange(before.nbody) != target
        elif key in ('geom_size', 'geom_type'):
            keep = np.arange(before.ngeom) != geom
        else:
            keep = slice(None)
        if not np.array_equal(old[keep], new[keep]):
            raise ValueError('private object world changed robot/contact field: ' + key)
    for key in dir(before.opt):
        if key.startswith('_'):
            continue
        old = getattr(before.opt, key)
        if isinstance(old, (int, float, np.ndarray)) and not np.array_equal(old, getattr(after.opt, key)):
            raise ValueError('private object world changed physics option: ' + key)
    expected_type = {'sphere': mj.mjtGeom.mjGEOM_SPHERE,
                     'cylinder': mj.mjtGeom.mjGEOM_CYLINDER,
                     'box': mj.mjtGeom.mjGEOM_BOX}[properties['primitive']]
    if (int(after.geom_type[geom]) != int(expected_type)
            or not np.array_equal(bounding_half_extents(mj, np, after, geom), np.array(properties['dimensions_m']) / 2.)):
        raise ValueError('compiled private primitive bounds differ from configuration')
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, after.body_iquat[target])
    rotation = rotation.reshape(3, 3)
    tensor = rotation @ np.diag(after.body_inertia[target]) @ rotation.T
    if (not math.isclose(float(after.body_mass[target]), properties['mass_kg'], rel_tol=1e-12)
            or not np.allclose(tensor, np.diag(properties['inertia_tensor_body_diagonal_kg_m2']),
                               atol=1e-15, rtol=1e-12)
            or not np.array_equal(after.body_ipos[target], np.zeros(3))):
        raise ValueError('compiled object mass/tensor differs from declared density and primitive')
    audit = dict(schema=1, kind=value['kind'] + '_derivation',
        configuration=reference(configuration), previous_model=reference(previous),
        derived_model=reference(path), properties=properties,
        preserved_robot_contact_fields=list(fields), physics_options_unchanged=True,
        world_truth_delivered_to_algorithm=False, real_mj_step_calls=0,
        hardware_connected=False, object_geometry_and_inertia_changed=True,
        material_assumption='existing synthetic reference density; not hardware calibrated',
        contact_material_parameters_changed=False, robot_physical_parameters_changed=False)
    write_new(c['scene'].parent / 'world_object_audit.json', audit)
    c['model'] = after
    c['world_object_configuration'] = reference(configuration)
    c['manifest'].update(model_sha256=reference(path)['sha256'],
        capture_kind='A_robot_private_small_opaque_' + properties['primitive'] + '_world',
        world_object_audit=reference(c['scene'].parent / 'world_object_audit.json'))
    c['manifest']['files']['model.xml'] = reference(path)['sha256']
    return audit


def bounding_half_extents(mj, np, model, geom):
    """Conservative private visibility bounds, never a grasp enclosure."""
    kind = int(model.geom_type[geom])
    size = model.geom_size[geom]
    if kind == int(mj.mjtGeom.mjGEOM_BOX):
        half = np.array(size, copy=True)
    elif kind == int(mj.mjtGeom.mjGEOM_CYLINDER):
        half = np.array([size[0], size[0], size[1]], dtype=float)
    elif kind == int(mj.mjtGeom.mjGEOM_SPHERE):
        half = np.full(3, size[0], dtype=float)
    else:
        raise ValueError('unsupported private primitive visibility bounds')
    if not np.isfinite(half).all() or np.any(half <= 0):
        raise ValueError('invalid private primitive bounds')
    return half


def require_scene_binding(scene, configuration):
    expected = reference(configuration) if configuration else None
    if scene.get('world_object_configuration') != expected:
        raise ValueError('private initialization and explicit object world configuration differ')
