from copy import deepcopy
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from simulation_validation import mimic_solver_contrast as contrast

SOURCE='''<mujoco><option timestep="0.002" integrator="implicitfast" gravity="0 0 -9.81"/>
<worldbody><body name="arm"><joint name="Joint1" range="-1 1"/>
<geom type="box" size=".01 .01 .01" mass=".02" friction=".3 .005 .0001"/></body></worldbody>
<equality><joint name="A_urdf_finger_mimic" joint1="left_finger" joint2="right_finger" polycoef="0 -1 0 0 0"/></equality></mujoco>'''


def test_only_the_approved_equality_attribute_changes():
    before=ET.fromstring(SOURCE);after=ET.fromstring(contrast.derive_xml(SOURCE,.002))
    assert after.find('equality/joint').attrib.pop('solref')=='0.004 1'
    assert ET.tostring(after)==ET.tostring(before)


@pytest.mark.parametrize('dt',[True,.001,.004,float('nan'),float('inf')])
def test_other_timestep_is_not_an_implicit_permission_to_tune(dt):
    with pytest.raises(ValueError):contrast.derive_xml(SOURCE,dt)


@pytest.mark.parametrize('old,new',[
    ('left_finger','unknown_finger'),('0 -1 0 0 0','0 1 0 0 0'),
    ('<equality>','<equality><weld body1="arm"/>'),
    ('polycoef="0 -1 0 0 0"','polycoef="0 -1 0 0 0" solref="0.004 1"'),
    ('<worldbody>','<default><equality solref="0.01 1"/></default><worldbody>')])
def test_unsupported_or_previously_changed_models_still_reject(old,new):
    with pytest.raises(ValueError):contrast.derive_xml(SOURCE.replace(old,new),.002)


def models():
    before=SimpleNamespace(neq=1,eq_solref=np.array([[.02,1.]]),
        body_mass=np.array([1.,.2]),geom_friction=np.array([[.3,.005,.0001]]),
        actuator_gainprm=np.array([[90.,0.]]),eq_data=np.array([[0.,-1.,0.,0.,0.]]),
        opt=SimpleNamespace(timestep=.002,integrator=3,gravity=np.array([0.,0.,-9.81])))
    after=deepcopy(before);after.eq_solref[0,0]=.004
    mj=SimpleNamespace(mjtIntegrator=SimpleNamespace(mjINT_IMPLICITFAST=3),
        mjtObj=SimpleNamespace(mjOBJ_EQUALITY=0),mj_name2id=lambda *args:0)
    return before,after,mj


def test_complete_compiled_comparison_records_one_change_and_all_options():
    before,after,mj=models();audit=contrast.check_compiled(before,after,mj,np)
    assert audit['changed_compiled_fields']==['eq_solref']
    assert 'body_mass' in audit['compared_compiled_fields']
    assert 'actuator_gainprm' in audit['compared_compiled_fields']
    assert 'gravity' in audit['compared_solver_options']


@pytest.mark.parametrize('change',['mass','friction','gains','relation','gravity','timestep','integrator','solref','schema'])
def test_compilation_cannot_hide_other_physical_or_numeric_changes(change):
    before,after,mj=models()
    if change=='mass':after.body_mass[1]=.3
    elif change=='friction':after.geom_friction[0,0]=.5
    elif change=='gains':after.actuator_gainprm[0,0]=120.
    elif change=='relation':after.eq_data[0,1]=1.
    elif change=='gravity':after.opt.gravity[2]=-9.8
    elif change=='timestep':after.opt.timestep=.001
    elif change=='integrator':after.opt.integrator=0
    elif change=='solref':after.eq_solref[0,0]=.003
    else:after.extra_field=1
    with pytest.raises(ValueError):contrast.check_compiled(before,after,mj,np)


def test_explicit_isolation_required_before_any_model_access(tmp_path,monkeypatch):
    monkeypatch.delenv('INTEGRATED_SANDBOX',raising=False)
    with pytest.raises(RuntimeError):contrast.install({},tmp_path/'never')
    assert not (tmp_path/'never').exists()


def audit_record(tmp_path):
    from simulation_validation.evidence import reference,write_new
    before=tmp_path/'before.xml';after=tmp_path/'after.xml'
    before.write_text(SOURCE);after.write_text(contrast.derive_xml(SOURCE,.002))
    return write_new(tmp_path/'audit.json',dict(kind=contrast.POLICY,
        implementation=reference(contrast.__file__),urdf=reference(contrast.URDF),
        before_model=reference(before),after_model=reference(after),
        hardware_calibrated=False,execution_authority=False,changed_compiled_fields=['eq_solref']))


def test_model_audit_cannot_be_reused_with_old_constraint_or_modified_equation(tmp_path):
    record=audit_record(tmp_path);before,after,mj=models()
    assert contrast.validate_audit(record,after,mj,np)['kind']==contrast.POLICY
    with pytest.raises(ValueError):contrast.validate_audit(record,before,mj,np)
    after.eq_data[0,1]=1.
    with pytest.raises(ValueError):contrast.validate_audit(record,after,mj,np)


def test_changed_audit_model_bytes_are_not_a_qualification(tmp_path):
    record=audit_record(tmp_path);_,after,mj=models()
    (tmp_path/'after.xml').write_text(SOURCE)
    with pytest.raises(ValueError,match='source bytes changed'):
        contrast.validate_audit(record,after,mj,np)
