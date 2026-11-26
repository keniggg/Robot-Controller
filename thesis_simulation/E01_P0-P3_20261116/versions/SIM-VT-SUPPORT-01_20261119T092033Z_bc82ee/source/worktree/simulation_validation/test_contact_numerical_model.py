"""Protect the one-factor numerical diagnostic boundary (constructed inputs)."""
import xml.etree.ElementTree as ET
import pytest

from simulation_validation.contact_numerical_model import derive_xml


@pytest.mark.parametrize('flags', ['', '<flag nativeccd="disable" gravity="enable"/>', '<flag multiccd="disable"/>'])
def test_only_multiccd_changes(flags):
    source = '<mujoco><option timestep="0.002" integrator="implicitfast">'+flags+'</option><worldbody><geom mass="0.02" friction="0.1 .005 .0001"/></worldbody></mujoco>'
    before = ET.fromstring(source)
    after = ET.fromstring(derive_xml(source))
    flag = after.find('option/flag')
    assert flag.attrib.pop('multiccd') == 'enable'
    original_flag = before.find('option/flag')
    if original_flag is None:
        assert not flag.attrib
        after.find('option').remove(flag)
    elif 'multiccd' in original_flag.attrib:
        flag.set('multiccd', 'disable')
    assert ET.tostring(before) == ET.tostring(after)


@pytest.mark.parametrize('source', ['<mujoco/>', '<mujoco><option/><option/></mujoco>',
    '<mujoco><option><flag/><flag/></option></mujoco>',
    '<mujoco><option><flag multiccd="enable"/></option></mujoco>'])
def test_ambiguous_or_already_changed_model_rejects(source):
    with pytest.raises(ValueError):
        derive_xml(source)


def test_noslip_comparison_preserves_other_settings():
    source = '<mujoco><option timestep="0.002" integrator="implicitfast"><flag multiccd="enable"/></option><worldbody><geom mass="0.02" friction="0.1 .005 .0001"/></worldbody></mujoco>'
    after = ET.fromstring(derive_xml(source, 'noslip3'))
    assert after.find('option').attrib.pop('noslip_iterations') == '3'
    assert ET.tostring(after) == ET.tostring(ET.fromstring(source))


def test_no_incremental_noslip_tuning():
    with pytest.raises(ValueError):
        derive_xml('<mujoco><option noslip_iterations="1"/></mujoco>', 'noslip3')


def test_no_arbitrary_option_changes():
    with pytest.raises(ValueError):
        derive_xml('<mujoco><option/></mujoco>', 'friction')
