"""Identify immutable parent inputs for the seven authorized read-only states; imports no simulation API."""
import csv,hashlib,json,os,struct
from pathlib import Path
D=Path(__file__).resolve().parents[1]; V=D.parent
R1=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
R2=V/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
R3=V/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
OBS=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
SC=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
FX=V/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
ROLES=dict(original_q8_adapter=R1/'scripts/endpoint_native.py',native_source=R1/'collision_analysis/endpoint_native/native_measured.cpp',native_binary=R1/'collision_analysis/endpoint_native/native_measured',
    trajectory_B=R2/'candidate_paths/B/trajectory.npz',geometry=R2/'candidate_paths/legs.json',old_geometry_receipt=R3/'native_fcl/isolated/source_only_actual_native.json',
    frozen_scene=OBS/'audit/init/independent_camera_settled/observed_start.json',urdf=SC/'models/research/observed_state_measured_camera_collision.urdf',
    srdf=SC/'models/research/alicia_original.srdf',native_config=FX/'plans/native_stationary/native/native_configuration.json',
    model=SC/'models/frozen_scene/model.xml')
NAMES=['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']
LEG={'A':31681,'W':33764,'B':36950}
def read(p):return json.loads(p.read_bytes())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1<<19),b''):h.update(block)
    return h.hexdigest()
def ref(p):return dict(path=str(p.resolve()),sha256=sha(p))
def bits(x):return struct.pack('<%dd'%len(x),*x)
def digestq(x):return hashlib.sha256(bits(x)).hexdigest()
def dump(p,x):
    with p.open('x') as f:json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def verify_parent():
    roles=dict(ROLES)
    for p in (SC/'models/frozen_scene/assets').glob('*'):
        if p.is_file():roles['mesh_'+p.name]=p
    p=SC/'models/frozen_scene/source_rgb_texture.png';roles['carton_appearance']=p
    manifests={};rows={}
    for k,p in roles.items():
        version=V/p.relative_to(V).parts[0];src=version/'SHA256SUMS'
        if version not in manifests:manifests[version]={r.split('  ',1)[1].lstrip('./'):r[:64] for r in src.read_text().splitlines() if '  ' in r}
        expected=manifests[version][p.relative_to(version).as_posix()];actual=sha(p)
        if expected!=actual:raise RuntimeError('SOURCE_HASH_MISMATCH '+str(p))
        rows[k]=dict(path=str(p),sha256=actual,archived_sha256=expected,parent_manifest=str(src))
    leg=read(ROLES['geometry'])['candidates']['B']
    assert leg['trajectory_sha256']==rows['trajectory_B']['sha256']
    assert [leg['leg_global_index'][0]['begin_index'],leg['leg_global_index'][0]['end_index_inclusive'],leg['leg_global_index'][1]['end_index_inclusive']]==list(LEG.values())
    return rows

