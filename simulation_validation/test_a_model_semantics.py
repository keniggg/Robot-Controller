"""Source import contracts, not physics-success tests."""
import xml.etree.ElementTree as ET
import pytest
from simulation_validation.a_model_semantics import restore_semantics, PROFILES

SOURCE='''<mujoco><option timestep=".002" gravity="0 0 -9.81"/>
<worldbody><geom type="mesh" mesh="base_link"/>
<body name="Link1"><joint name="Joint1"/></body></worldbody></mujoco>'''


@pytest.mark.parametrize('profile',PROFILES)
def test_declared_semantics_only(profile):
    xml,audit=restore_semantics(SOURCE,profile);root=ET.fromstring(xml)
    assert root.find('option').get('timestep')=='.002'
    assert root.find('option').get('gravity')=='0 0 -9.81'
    assert ET.tostring(root.find('worldbody'))==ET.tostring(ET.fromstring(SOURCE).find('worldbody'))
    assert (root.find('equality') is not None)==('mimic' in profile)
    assert (root.find('contact') is not None)==('adjacent' in profile)
    assert (root.find('option').get('integrator')=='implicitfast')==('implicit' in profile)
    if 'adjacent' in profile:
        assert root.find('contact/exclude').attrib==dict(name='A_srdf_base_adjacent',body1='world',body2='Link1')
    if 'mimic' in profile:
        assert root.find('equality/joint').get('polycoef')=='0 -1 0 0 0'


@pytest.mark.parametrize('extra',['<geom type="plane"/>','<geom type="mesh" mesh="other"/>'])
def test_adjacency_cannot_hide_additional_world_collision(extra):
    with pytest.raises(ValueError,match='world no longer'):
        restore_semantics(SOURCE.replace('</worldbody>',extra+'</worldbody>'),'adjacent')


def test_unknown_profile_rejected():
    with pytest.raises(ValueError,match='unrecognized'):
        restore_semantics(SOURCE,'relax_all_contacts')
