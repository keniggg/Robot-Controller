"""Model construction contracts only; real compilation/stepping are separate."""
import xml.etree.ElementTree as ET
import pytest
from simulation_validation.a_dynamic_model import derive_xml, structure


SOURCE='''<mujoco><option timestep="0.002" gravity="0 0 -9.81"/>
<worldbody><body name="arm"><joint name="Joint1" range="-2 2" actuatorfrcrange="-12 12"/></body>
<body name="left"><joint name="left_finger" range="-0.05 0" actuatorfrcrange="-5 5"/></body>
<body name="right"><joint name="right_finger" range="0 0.05" actuatorfrcrange="-5 5"/></body>
<body name="diagnostic_target"><geom type="box" size=".04 .02 .015" mass=".02" friction=".1 .005 .0001"/></body></worldbody></mujoco>'''


def inject(source):
    return source.replace('</mujoco>','<actuator>'+''.join(
        '<position joint="%s" kp="90" kv="12"/>'%n for n in ('Joint1','left_finger','right_finger'))+'</actuator></mujoco>')


def test_adds_free_object_and_restricted_effort_without_changing_original_physics():
    result=ET.fromstring(derive_xml(SOURCE,inject))
    assert result.find(".//body[@name='diagnostic_target']/freejoint") is not None
    ranges={a.get('joint'):(a.get('ctrlrange'),a.get('forcerange')) for a in result.find('actuator')}
    assert ranges=={'Joint1':('-2 2','-12 12'),'left_finger':('-0.025 0','-5 5'),'right_finger':('0 0.025','-5 5')}
    result.remove(result.find('actuator'));target=result.find(".//body[@name='diagnostic_target']");target.remove(target.find('freejoint'))
    assert structure(result)==structure(ET.fromstring(SOURCE))


@pytest.mark.parametrize('change',[('0.002','0.001'),('mass=".02"','mass=".01"'),('friction=".1','friction="1.2')])
def test_hidden_physical_tuning_rejected(change):
    with pytest.raises(ValueError,match='original physical'):
        derive_xml(SOURCE,lambda x:inject(x).replace(*change))


def test_existing_dynamic_target_not_repurposed():
    with pytest.raises(ValueError,match='fixed diagnostic target'):
        derive_xml(SOURCE.replace('<body name="diagnostic_target">','<body name="diagnostic_target"><freejoint/>'),inject)
