"""Explicit, source-backed A import corrections; no material or limit tuning."""
from pathlib import Path
import xml.etree.ElementTree as ET

from .evidence import reference

WORKSPACE = Path(__file__).resolve().parents[1]
URDF = WORKSPACE/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
URDF_SHA = '7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
SRDF = WORKSPACE/'src/real-arm/alicia_d_moveit/config/alicia_d_descriptions.srdf'
PROFILES = ('original', 'mimic', 'adjacent', 'implicit', 'mimic_adjacent',
            'mimic_implicit', 'adjacent_implicit', 'mimic_adjacent_implicit')


def restore_semantics(xml, profile):
    if profile not in PROFILES:
        raise ValueError('unrecognized A model profile')
    root = ET.fromstring(xml)
    changes = []
    sources = {}
    if 'mimic' in profile:
        if reference(URDF)['sha256'] != URDF_SHA:
            raise ValueError('A URDF identity changed')
        mimic = ET.parse(URDF).find(".//joint[@name='left_finger']/mimic")
        if mimic is None or mimic.attrib != dict(joint='right_finger', multiplier='-1', offset='0'):
            raise ValueError('unsupported original A mimic relationship')
        if root.find('equality') is not None:
            raise ValueError('unexpected preexisting equality')
        equality = ET.SubElement(root, 'equality')
        ET.SubElement(equality, 'joint', name='A_urdf_finger_mimic',
                      joint1='left_finger', joint2='right_finger', polycoef='0 -1 0 0 0')
        sources['mimic_urdf'] = reference(URDF)
        changes.append('restore URDF left=-right as a soft joint equality; default solver parameters, not calibrated')
    if 'adjacent' in profile:
        allowed = [e for e in ET.parse(SRDF).findall('disable_collisions')
                   if {e.get('link1'), e.get('link2')} == {'base_link', 'Link1'}
                   and e.get('reason') == 'Adjacent']
        world = root.find('worldbody')
        collision = [g for g in world.findall('geom')
                     if g.get('contype', '1') != '0' or g.get('conaffinity', '1') != '0']
        # The world mapping is safe ONLY while its collision geometry is exactly
        # the imported fixed base. Never exclude a table or another world object.
        if len(allowed) != 1 or len(collision) != 1 or collision[0].get('mesh') != 'base_link':
            raise ValueError('world no longer maps exclusively to the A fixed base')
        if world.find("body[@name='Link1']") is None or root.find('contact') is not None:
            raise ValueError('unexpected A topology/contact rules')
        contact = ET.SubElement(root, 'contact')
        ET.SubElement(contact, 'exclude', name='A_srdf_base_adjacent', body1='world', body2='Link1')
        sources['adjacency_srdf'] = reference(SRDF)
        changes.append('restore exactly the SRDF base_link/Link1 Adjacent pair; preserve all other contacts')
    if 'implicit' in profile:
        option = root.find('option')
        if option is None:
            option = ET.SubElement(root, 'option')
        if option.get('integrator', 'Euler') != 'Euler':
            raise ValueError('unexpected original integrator')
        option.set('integrator', 'implicitfast')
        sources['existing_integrator_source'] = reference(WORKSPACE/'tools/mujoco_digital_twin_server.py')
        changes.append('implicitfast numerical integration from existing backend; retain timestep, cone and every material value')
    return ET.tostring(root, encoding='unicode'), dict(profile=profile, changes=changes, sources=sources)
