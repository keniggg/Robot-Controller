"""Private sphere worlds retain analytic inertia and unchanged robot/material."""
import json
import math
import numpy as np
import pytest
from simulation_validation.test_world_object import context
from simulation_validation.world_object import install, validate, bounding_half_extents


def configuration(diameter=.025):
    return dict(schema=1, kind='private_opaque_sphere_world',
                dimensions_m=[diameter]*3, mass_policy='preserve_reference_density')


@pytest.mark.parametrize('compiler,diameter',[
    ('auto',.025), ('true',.005), ('false',.040), ('auto',.020),
])
def test_compiled_sphere_mass_tensor_and_robot_material_preservation(tmp_path, compiler, diameter):
    c, original=context(tmp_path,compiler); before=c['model']; mj=c['mj']
    target=mj.mj_name2id(before,mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
    geom=mj.mj_name2id(before,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    density=float(before.body_mass[target])/(.08*.04*.03)
    path=tmp_path/'sphere.json'; path.write_text(json.dumps(configuration(diameter)))
    audit=install(c,path); after=c['model']; radius=diameter/2
    mass=density*4*math.pi*radius**3/3
    assert int(after.geom_type[geom])==int(mj.mjtGeom.mjGEOM_SPHERE)
    assert float(after.body_mass[target])==pytest.approx(mass,rel=1e-12)
    assert np.allclose(after.body_inertia[target],[2*mass*radius**2/5]*3,rtol=1e-12,atol=1e-15)
    assert np.array_equal(bounding_half_extents(mj,np,after,geom),[radius]*3)
    keep=np.arange(before.nbody)!=target
    for key in ('body_mass','body_inertia','body_pos','body_quat'):
        assert np.array_equal(getattr(before,key)[keep],getattr(after,key)[keep])
    for key in ('geom_friction','geom_solref','geom_solimp','geom_contype','geom_conaffinity','geom_rgba'):
        assert np.array_equal(getattr(before,key),getattr(after,key))
    assert (tmp_path/'before_world_object.xml').read_text()==original
    assert audit['real_mj_step_calls']==0 and audit['world_truth_delivered_to_algorithm'] is False


@pytest.mark.parametrize('dimensions',[
    [.025,.025,.026], [.004]*3, [.041]*3, [float('nan')]*3, [True]*3,
])
def test_non_spherical_invalid_or_unsupported_dimensions_remain_rejected(dimensions):
    cfg=configuration(); cfg['dimensions_m']=dimensions
    with pytest.raises(ValueError): validate(cfg)
