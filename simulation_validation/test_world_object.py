"""World construction contracts; no motion or grasp-success assertions."""
import json
from pathlib import Path

import numpy as np
import pytest

from simulation_validation.evidence import reference
from simulation_validation.world_object import validate, derive_xml, install, require_scene_binding


def configuration(dimensions=None):
    return dict(schema=1, kind='private_opaque_box_world',
                dimensions_m=dimensions or [.04, .03, .02],
                mass_policy='preserve_reference_density')


@pytest.mark.parametrize('dimensions',[
    [.041,.03,.02], [.04,0.,.02], [.04,-.01,.02], [.004,.02,.03],
    [.04,float('nan'),.02], [.04,float('inf'),.02], [.04,True,.02],
    [.04,.03], [.04,.03,.02,.01], 'private shape',
])
def test_size_limit_finiteness_and_shape_are_world_admission_rules(dimensions):
    value=configuration();value['dimensions_m']=dimensions
    with pytest.raises(ValueError):validate(value)


@pytest.mark.parametrize('field,value',[
    ('schema',True), ('schema',2), ('kind','arbitrary_mesh'),
    ('mass_policy','tuned_for_this_grasp'), ('object_pose',[0,0,0]),
])
def test_unsupported_private_configuration_cannot_change_model(field,value):
    config=configuration();config[field]=value
    with pytest.raises(ValueError):validate(config)


def context(tmp_path,compiler):
    from simulation_validation.a_dynamic_model import load_engine
    mj,np,_=load_engine()
    scene=tmp_path/'scene';scene.mkdir()
    source=f'''<mujoco>
      <compiler inertiafromgeom="{compiler}"/>
      <option timestep="0.002" integrator="implicitfast" gravity="0 0 -9.81"/>
      <worldbody>
        <body name="arm" pos="0 0 0.2"><joint name="hinge" type="hinge"/>
          <inertial pos="0 0 0" mass="0.1" diaginertia="0.01 0.01 0.01"/>
          <geom type="box" size="0.02 0.02 0.02" density="1000"/>
        </body>
        <body name="diagnostic_target" pos="0.3 0 0.02">
          <freejoint/><inertial pos="0 0 0" mass="0.096" diaginertia="0.00002 0.00005 0.00006"/>
          <geom name="target_obb" type="box" size="0.04 0.02 0.015"
                density="1000" friction="0.6 0.01 0.001" rgba="0.3 0.6 0.2 1"/>
        </body>
        <body name="detected_support" mocap="true"><geom type="plane" size="1 1 0.1"/></body>
      </worldbody>
    </mujoco>'''
    path=scene/'model.xml';path.write_text(source)
    model=mj.MjModel.from_xml_path(str(path))
    return dict(mj=mj,np=np,model=model,scene=scene,
                manifest=dict(files={'model.xml':reference(path)['sha256']})),source


@pytest.mark.parametrize('compiler,dimensions',[
    ('auto',[.04,.03,.02]), ('true',[.025,.025,.025]), ('false',[.035,.02,.015]),
])
def test_compiled_small_box_preserves_robot_and_material_with_declared_mass_tensor(
        tmp_path,compiler,dimensions):
    c,source=context(tmp_path,compiler)
    before=c['model'];config=tmp_path/'object.json';config.write_text(json.dumps(configuration(dimensions)))
    audit=install(c,config);after=c['model'];mj=c['mj']
    arm=mj.mj_name2id(after,mj.mjtObj.mjOBJ_BODY,'arm')
    target=mj.mj_name2id(after,mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
    geom=mj.mj_name2id(after,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    density=float(before.body_mass[target])/(.08*.04*.03)
    mass=density*float(np.prod(dimensions))
    assert float(after.body_mass[target])==pytest.approx(mass,rel=1e-12)
    assert np.array_equal(2*after.geom_size[geom],dimensions)
    for key in ('body_mass','body_inertia','body_pos','body_quat'):
        assert np.array_equal(getattr(before,key)[arm],getattr(after,key)[arm])
    for key in ('geom_friction','geom_solref','geom_solimp','geom_contype','geom_conaffinity','geom_rgba'):
        assert np.array_equal(getattr(before,key),getattr(after,key))
    assert after.opt.timestep==before.opt.timestep==.002
    assert int(after.opt.integrator)==int(before.opt.integrator)
    assert (tmp_path/'before_world_object.xml').read_text()==source
    assert audit['real_mj_step_calls']==0 and audit['world_truth_delivered_to_algorithm'] is False
    assert c['world_object_configuration']==reference(config)
    assert c['manifest']['model_sha256']==reference(c['scene']/'model.xml')['sha256']


def test_scene_initialization_cannot_silently_use_another_object_world(tmp_path):
    config=tmp_path/'object.json';config.write_text(json.dumps(configuration()))
    scene=dict(world_object_configuration=reference(config))
    require_scene_binding(scene,config)
    require_scene_binding({},None)
    with pytest.raises(ValueError):require_scene_binding(scene,None)
    with pytest.raises(ValueError):require_scene_binding({},config)
    config.write_text(json.dumps(configuration([.025,.025,.025])))
    with pytest.raises(ValueError):require_scene_binding(scene,config)


def test_unsupported_geometry_and_missing_density_evidence_are_rejected():
    with pytest.raises(ValueError):derive_xml('<mujoco/>',configuration(),.1,[.08,.04,.03])
    with pytest.raises(ValueError):derive_xml('<mujoco/>',configuration(),0.,[.08,.04,.03])
