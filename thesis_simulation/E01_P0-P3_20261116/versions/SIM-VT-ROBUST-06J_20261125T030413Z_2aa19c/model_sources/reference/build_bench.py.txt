"""Derive a fixed obstacle-isolated bench from the hash-checked research A model."""
from pathlib import Path
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PARENT = ROOT.parent
REAP = PARENT / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
R05 = PARENT / 'SIM-VT-ROBUST-05_20261123T073404Z_744712'
R04 = PARENT / 'SIM-VT-ROBUST-04A_20261123T070016Z_173aff'
OUTPUT = ROOT / 'models' / 'stop_bench'
GEOM = ROOT / 'geometry'
XML = OUTPUT / 'model.xml'
BOUNDARY = 2.0
HALF_T = 0.01

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def dump(file, data):
    file.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n')

def verified(folder, key):
    m = {line.split('  ',1)[1]:line.split('  ',1)[0]
         for line in (folder/'SHA256SUMS').read_text().splitlines() if '  ' in line}
    if key not in m or sha(folder/key) != m[key]:
        raise ValueError(f"Parent hash mismatch {folder}/{key}")
    return folder/key

def main():
    OUTPUT.mkdir(exist_ok=True,parents=True)
    (OUTPUT/'assets').mkdir(exist_ok=True)
    source = verified(REAP,'models/frozen_scene/model.xml')
    srdf = verified(REAP, 'models/research/alicia_original.srdf')
    urdf = verified(REAP, 'models/research/observed_state_measured_camera_collision.urdf')
    ref = verified(R05,'segment_protocols/frozen_segment_parameters.json')
    actual = verified(R04,'state_readback/geometry_source.json')
    cfg = verified(REAP, 'configs/observation_vision.json')
    roster = [source, srdf, urdf, ref, actual, cfg]
    tree = ET.parse(source)
    node = tree.getroot()
    node.set('model', 'ROBUST06_PREP_fixed_stop_bench')
    world = node.find('worldbody')
    for name in ('diagnostic_target','detected_support'):
        world.remove(world.find(f"body[@name='{name}']"))
    asset = node.find('asset')
    for child in list(asset):
        if child.tag == 'mesh':
            p = verified(REAP, 'models/frozen_scene/assets/'+child.attrib['file'])
            shutil.copyfile(p, OUTPUT/'assets'/p.name)
            roster.append(p)
        else:
            assert child.tag in ('skin','texture','material')
            asset.remove(child)
    support = world.find("body[@name='fixed_base_mount']")
    assert support is not None and support.get('mocap') is None
    walls = ET.SubElement(world, 'body', name='bench_fixed_boundary')
    for i, axis in enumerate('xyz'):
        for sign, word in ((1,'pos'),(-1,'neg')):
            pos=[0.0]*3; pos[i]=sign*(BOUNDARY+HALF_T)
            size=[BOUNDARY+2*HALF_T]*3; size[i]=HALF_T
            ET.SubElement(walls,'geom',name=f'boundary_{axis}_{word}',type='box',size=' '.join(map(str,size)),pos=' '.join(map(str,pos)),rgba='0.5 0.5 0.5 1')
    tree.write(XML, encoding='utf-8', xml_declaration=True)
    dump(GEOM/'source_hashes.json', [{'path':str(p),'sha256':sha(p),'verified_parent_SHA256SUMS':True} for p in roster])
    dump(OUTPUT/'scene_contract.json', {
        'scene':'ROBUST06_PREP_fixed_stop_bench','source_model':str(source),'source_sha256':sha(source),
        'model_sha256':sha(XML),'asset_sha256':{f.name:sha(f) for f in sorted((OUTPUT/'assets').iterdir())},
        'retained':'original robot, measured camera, fixed mount plate and its world pose, collision excludes, mechanical joints, actuator parameters and limits, equality, solver, gravity and timestep',
        'removed_in_new_scene_only':['diagnostic_target','detected_support (finite carton worktop)','carton appearance assets'],
        'boundary_type':'six fixed collision boxes + independent all-configurations geometric containment check',
        'boundary_inner_faces_world_m':[-BOUNDARY,BOUNDARY], 'wall_thickness_m':2*HALF_T,
        'basis':'independent simulation bench design dimensions. Positive uniform gap must be verified from actual robot geometry.',
        'mount':ET.tostring(support,encoding='unicode').strip(),'source_srdf_sha256':sha(srdf),
        'excluded_pair_scope':'Original SRDF robot pairs, fixed base to its matching mount only. All movable robot vs mount and boundary pairs checked separately.',
        'command_vs_actual':'no software clamp of observed positions; symmetrical nominal finger reference is limited to 0.025 m per side',
        'historical_reference_q8':json.loads(ref.read_text())[0]['start_q8'],
        'historical_actual_q8_metadata':json.loads(actual.read_text())['q8'],
        'bench_static_inspection_q8':json.loads(ref.read_text())[0]['start_q8'],
        'bench_dynamic_initialization':'not executed','method_B_certificate_applicable':False})
    print(XML,sha(XML))
if __name__=='__main__':
    main()
