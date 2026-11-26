"""Create one collision-only Grasp_base resource rebind; no native/physics calls."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import re
from xml.etree import ElementTree as ET

URDF_SHA = 'a3a127d285fcc527950fd609c8eff5d605b4a470d689d81c42a150296d2941e0'
COMMAND_URDF_SHA = '7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
NOMINAL_SHA = 'ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48'
MEASURED_SHA = '07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7'
SRDF_SHA = 'ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2'
PKG = 'package://alicia_d_descriptions/meshes/'
OLD, NEW = PKG + 'Grasp_base.STL', PKG + 'Grasp_base_measured_camera.STL'


def check(test, reason):
    if not test:
        raise ValueError(reason)


def get(p, sha):
    data = p.read_bytes()
    check(hashlib.sha256(data).hexdigest() == sha, 'hash differs: ' + str(p))
    return data


def ref(p, root):
    try:
        name = str(p.resolve().relative_to(root.resolve()))
    except ValueError:
        name = str(p)
    blob = p.read_bytes()
    return dict(path=name, sha256=hashlib.sha256(blob).hexdigest(), bytes=len(blob))


def structure(tree):
    return (tree.tag, tuple(sorted(tree.attrib.items())), (tree.text or '').strip(),
            tuple(structure(c) for c in tree))


def build(a):
    base = get(a.baseline, URDF_SHA)
    command = get(a.command_urdf, COMMAND_URDF_SHA)
    get(a.srdf, SRDF_SHA)
    get(a.asset_dir/'Grasp_base.STL', NOMINAL_SHA)
    get(a.asset_dir/'Grasp_base_measured_camera.STL', MEASURED_SHA)
    u = ET.fromstring(base)
    original = ET.fromstring(command)
    left = original.find("./joint[@name='left_finger']")
    mimic = left.find('mimic')
    check(mimic is not None and mimic.attrib == dict(joint='right_finger',multiplier='-1',offset='0'), 'mimic differs')
    left.remove(mimic)
    check(structure(original) == structure(u), 'observed baseline is not command URDF minus one mimic')
    grasp = u.find("./link[@name='Grasp_base']")
    geom = grasp.find('./collision/geometry/mesh')
    check(geom is not None and geom.attrib == dict(filename=OLD), 'ambiguous Grasp_base collision mesh')
    check(grasp.find('./visual/geometry/mesh').get('filename') == OLD, 'visual differs')
    check(u.find("./joint[@name='grasp_base']").find("origin").attrib ==
          dict(xyz='0 0 0', rpy='0 0 0') if u.find("./joint[@name='grasp_base']") is not None
          else any(j.get('type')=='fixed' and j.find('child').get('link')=='Grasp_base'
            and j.find('parent').get('link')=='Link6' and j.find('origin').attrib==dict(xyz='0 0 0',rpy='0 0 0')
            for j in u.findall('joint')), 'Grasp_base mounting differs from frozen identity')
    candidates = tuple(re.finditer(rb'(<link\s+name="Grasp_base"\s*>.*?</link>)', base, flags=re.S))
    check(len(candidates)==1,'Could not locate unique Grasp_base link block')
    m, = candidates
    collisions = tuple(re.finditer(rb'<collision\s*>.*?</collision>',m[0],flags=re.S))
    check(len(collisions)==1,'Ambiguous collision block')
    c, = collisions
    old = OLD.encode()
    new = NEW.encode()
    check(c[0].count(old)==1, 'Could not locate unique expected resource in collision block')
    off=m.start()+c.start()+c[0].index(old)
    out=base[:off]+new+base[off+len(old):]
    geom.set('filename',NEW)
    check(structure(u)==structure(ET.fromstring(out)), 'Unintended URDF semantic diff')
    check(out[:off]+old+out[off+len(new):]==base,'Unintended URDF byte diff')
    model=a.root/'models/research/observed_state_measured_camera_collision.urdf'
    model.parent.mkdir(parents=True,exist_ok=True)
    with model.open('xb') as f:f.write(out)
    diff=a.root/'audit/observed_state_measured_camera_collision.diff'
    diff.parent.mkdir(parents=True,exist_ok=True)
    with diff.open('x',encoding='utf-8') as f:
        f.writelines(difflib.unified_diff(base.decode().splitlines(keepends=True),out.decode().splitlines(keepends=True),
                       fromfile='observed_state_only.urdf',tofile=model.name))
    receipt=dict(status='RESEARCH_TRIANGLE_URDF_BUILD_PASS',geometry_representation='measured_camera_triangle_mesh',
       scope='frozen measured source resource, statically observed state only',
       original_production_urdf=ref(a.command_urdf,a.root), mimic_only_observed_urdf=ref(a.baseline,a.root),
       generated_urdf=ref(model,a.root), original_srdf=ref(a.srdf,a.root),
       original_visual_and_collision_mesh=ref(a.asset_dir/'Grasp_base.STL',a.root),
       replaced_collision_mesh=ref(a.asset_dir/'Grasp_base_measured_camera.STL',a.root),
       source_changes=dict(from_command=['remove left_finger mimic','replace Grasp_base collision mesh URI'],
                           from_observed=['replace Grasp_base collision mesh URI'],
                           untouched=['visual meshes','Grasp_base fixed joint','axes','mechanical limits','all other collisions','SRDF']),
       joint_limits_m={'left_finger':[-.05,0.], 'right_finger':[0.,.05]},
       collision_uri=NEW, original_visual_uri=OLD,diff=ref(diff,a.root), script=ref(Path(__file__),a.root),
       no_planning_or_motion_authority=True)
    with (a.root/'audit/research_triangle_urdf_build.json').open('x',encoding='utf-8') as f:
        json.dump(receipt,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','baseline','command-urdf','srdf','asset-dir'):
        parser.add_argument('--'+name,required=True,type=Path)
    build(parser.parse_args())
