"""Analytic primitive construction, unchanged robot/material and private bounds."""
import json
import math
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from simulation_validation.test_world_object import context
from simulation_validation.world_object import install, validate, bounding_half_extents

def configuration(diameter=.025,height=.035):
    return dict(schema=1,kind='private_opaque_cylinder_world',
        dimensions_m=[diameter,diameter,height],mass_policy='preserve_reference_density')

@pytest.mark.parametrize('compiler,diameter,height',[
    ('auto',.025,.035),('true',.04,.005),('false',.005,.04),('auto',.02,.02),
])
def test_compiled_cylinder_uses_analytic_mass_tensor_and_preserves_other_bodies(tmp_path,compiler,diameter,height):
    c,original=context(tmp_path,compiler);before=c['model'];mj=c['mj']
    target=mj.mj_name2id(before,mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
    geom=mj.mj_name2id(before,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    density=float(before.body_mass[target])/(.08*.04*.03)
    path=tmp_path/'object.json';path.write_text(json.dumps(configuration(diameter,height)))
    audit=install(c,path);after=c['model'];radius=diameter/2
    mass=density*math.pi*radius*radius*height
    transverse=mass*(3*radius*radius+height*height)/12
    assert int(after.geom_type[geom])==int(mj.mjtGeom.mjGEOM_CYLINDER)
    assert float(after.body_mass[target])==pytest.approx(mass,rel=1e-12)
    rotation=np.empty(9);mj.mju_quat2Mat(rotation,after.body_iquat[target]);rotation=rotation.reshape(3,3)
    tensor=rotation@np.diag(after.body_inertia[target])@rotation.T
    assert np.allclose(tensor,np.diag([transverse,transverse,mass*radius*radius/2]),rtol=1e-12,atol=1e-15)
    assert np.array_equal(bounding_half_extents(mj,np,after,geom),[radius,radius,height/2])
    keep=np.arange(before.nbody)!=target
    for key in ('body_mass','body_inertia','body_pos','body_quat'):
        assert np.array_equal(getattr(before,key)[keep],getattr(after,key)[keep])
    for key in ('geom_friction','geom_solref','geom_solimp','geom_contype','geom_conaffinity','geom_rgba'):
        assert np.array_equal(getattr(before,key),getattr(after,key))
    assert (tmp_path/'before_world_object.xml').read_text()==original
    assert audit['world_truth_delivered_to_algorithm'] is False and audit['real_mj_step_calls']==0

@pytest.mark.parametrize('dimensions',[[.025,.02,.035],[.041,.041,.02],[.025,.025,float('nan')],[True,True,.02]])
def test_non_circular_unsupported_or_nonfinite_cylinders_remain_rejected(dimensions):
    cfg=configuration();cfg['dimensions_m']=dimensions
    with pytest.raises(ValueError):validate(cfg)

def test_unsupported_primitive_cannot_acquire_visibility_bounds(tmp_path):
    c,_=context(tmp_path,'auto');mj=c['mj'];model=c['model']
    geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    # Invalid/unsupported model is a negative fixture, never a running world.
    model.geom_type[geom]=mj.mjtGeom.mjGEOM_CAPSULE
    with pytest.raises(ValueError):bounding_half_extents(mj,np,model,geom)

def test_box_visibility_bounds_keep_existing_dimension_interpretation(tmp_path):
    c,_=context(tmp_path,'auto');mj=c['mj'];model=c['model']
    geom=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    assert np.array_equal(bounding_half_extents(mj,np,model,geom),[.04,.02,.015])
