"""Run the reviewed sealed lexical audit on original source bytes; use no physics engine."""
import csv
import hashlib
import io
import json
import runpy
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VERSIONS = ROOT.parent
PARENT = VERSIONS / 'SIM-VT-ROBUST-06J_20261125T030413Z_2aa19c'
HERE = ROOT / 'source_freeze'
REPRO = HERE / 'reproduced'
XML = 'c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c'
RECIPE = 'd28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32'

def sha(data):
    return hashlib.sha256(data).hexdigest()

def write(path, data):
    if isinstance(data, dict):
        data = (json.dumps(data, ensure_ascii=False, indent=2) + '\n').encode()
    if path.exists():
        assert path.read_bytes() == data, path
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('xb') as stream:
        stream.write(data)

def audit():
    manifest = dict((name.lstrip('./'), digest) for digest, name in
                    (line.split('  ', 1) for line in (PARENT/'SHA256SUMS').read_text().splitlines()))
    def verify(rel):
        data = (PARENT/rel).read_bytes()
        assert sha(data) == manifest[rel], rel
        return data
    reports = ['model_sources/'+f for f in ['audit_static.py', 'source_files.csv', 'static_structure.json',
                   'mesh_inventory.csv','joint_actuator_semantics.csv','new_model_identity_design.json','台架模型来源核查.md']]
    pins = {name: sha(verify(name)) for name in reports}
    # The inherited source verifier only reads named files and parses textual records; its output root is new.
    script = HERE/'reproduce_06J_source_audit.py'
    write(script, verify(reports[0]))
    module = runpy.run_path(str(script))
    module['main'](VERSIONS, REPRO)
    for name in reports[1:-1]:
        assert (REPRO/name).read_bytes()==verify(name), name
    rows = list(csv.DictReader(io.StringIO(verify(reports[1]).decode('utf-8-sig'))))
    out = []
    for row in rows:
        item = Path(row['path'])
        raw = item.read_bytes()
        digest = sha(raw)
        expected_size = int(row['bytes'])
        archive_match = None
        if row['packaged_as']:
            archive_match = verify(row['packaged_as']) == raw
        parent_folder = item.relative_to(VERSIONS).parts[0] if VERSIONS in item.parents else None
        assert parent_folder==row['version'] if parent_folder else row['role']=='recorded hand-eye calibration'
        assert digest==row['sha256'] and len(raw)==expected_size and archive_match is not False
        out.append(dict(role=row['role'],parent=row['version'],original=str(item),expected_bytes=expected_size,
                        actual_bytes=len(raw),expected_sha256=row['sha256'],actual_sha256=digest,
                        original_parent_verified=True,packaged_as=row['packaged_as'],packaged_byte_equal=archive_match,
                        result='PASS',difference=''))
    assert len(out)==54
    table=io.StringIO(newline='')
    w=csv.DictWriter(table, list(out[0])); w.writeheader(); w.writerows(out)
    write(HERE/'source_file_audit.csv',table.getvalue().encode('utf-8-sig'))
    design=json.loads(verify(reports[5]))
    fields={k: design[k] for k in list(design)[:list(design).index('source_recipe_sha256')]}
    fingerprint=sha(json.dumps(fields,sort_keys=True,separators=(',',':'),ensure_ascii=True).encode())
    assert fingerprint==RECIPE and fields['bench_inputs']['model.xml']==XML
    inputs=REPRO/'model_sources/qualified_inputs'
    for n,h in fields['bench_inputs'].items():
        p=inputs/n
        assert sha(p.read_bytes())==h
        p.chmod(0o444)
    write(HERE/'source_freeze_manifest.json',dict(status='PASS',provenance_rows=len(rows),
        unique_sha256_count=len({r['actual_sha256'] for r in out}),consumer='lexical source audit only',
        primary_parent=str(PARENT),parent_SHA256SUMS_sha256=sha((PARENT/'SHA256SUMS').read_bytes()),
        checked_parent_ledgers=pins,source_recipe_sha256=fingerprint,XML_sha256=XML,rows=out))
    write(HERE/'model_input_identity.json',dict(source_recipe_sha256=fingerprint,recipe=fields,
        recipe_rule=design['source_recipe_hash_rule'],qualified_build_inputs=11,
        staged_input='source_freeze/reproduced/model_sources/qualified_inputs',
        new_mjb_sha256=None,new_runtime_identity=None,status='SOURCE_ONLY'))
    names=json.loads((REPRO/'model_sources/static_structure.json').read_text())
    jointrows = list(csv.DictReader(io.StringIO(verify(reports[4]).decode('utf-8-sig'))))
    static=module['Tags']((inputs/'model.xml').read_bytes())
    actual_defaults = (REPRO/'model_sources/reference/engine_io.c.txt').read_text()
    dfl = {k:v for k,v in names['engine_defaults_from_3_2_3'].items()}
    for slot, needle in enumerate(['0.02','1']):
        assert any(('solref['+str(slot)+']') in l and ('= '+needle+';') in l for l in actual_defaults.splitlines())
    solimp=['0.9','0.95','0.001','0.5','2']
    for slot,needle in enumerate(solimp):
        assert any(('solimp['+str(slot)+']') in l and ('= '+needle+';') in l for l in actual_defaults.splitlines())
    tagged=static.records
    geoms=[r for r in tagged if r['tag']=='geom']
    joints=[r for r in tagged if r['tag']=='joint' and r['parents'][-1][0]=='body']
    expected=dict(nq=len(joints),nv=len(joints),nu=len(static.find('position',('actuator',''))),
                  nbody=1+len(static.find('body')),neq=len(static.find('joint',('equality',''))),
                  nplugin=len(static.find('plugin')),dt=0.002,mesh_count=len(static.find('mesh',('asset',''))))
    assert expected==dict(nq=8,nv=8,nu=8,nbody=11,neq=1,nplugin=0,dt=.002,mesh_count=10)
    fields_rows=[]
    for i,r in enumerate(jointrows):
        servo=static.named('position',r['joint']+'_act')['at']
        fields_rows.append(dict(source_ordinal=i,expected_qpos_address=i,expected_dof_address=i,
            expected_actuator_id=i,joint=r,actuator=servo,new_compiled_readback=None))
    write(ROOT/'model_structure/expected_from_source.json',dict(source_recipe_sha256=fingerprint,
        counts=expected,compiled_readback=None,source_only=True,fields=fields_rows,
        joint_frames='body-local axes; trans/slide m, hinge rad, local quaternions wxyz; absolute gravity m/s^2',
        camera=json.loads((REPRO/'model_sources/camera_chain.json').read_text()),solver_defaults=dfl,
        option=names['model_option_tag'],default_constraint_parameters=dict(solref=[.02,1.],solimp=[float(x) for x in solimp],
        source='source_freeze/reproduced/model_sources/reference/engine_io.c.txt:mj_defaultSolRefImp'),
        equality=names['equality'],explicit_contact_exclusions=names['mujoco_explicit_exclusions'],
        collision_geometries=names['native_active_geometry_labels'],geom_records=geoms,
        geom_unset_fields='derive defaults from frozen MuJoCo 3.2.3 at readback; no implicit values reported as observed',
        pair_counts=names['pair_policy_counts'],joint_limits_semantics='motor reference for fingers +/-0.025 m; physical slide end +/-0.05 m; force range per row',
        task_objects_excluded=['diagnostic_target','detected_support'],mount=names['fixed_mount'],boundaries=names['boundaries']))
    print(json.dumps(dict(status='SOURCE_FREEZE_PASS',sources=54,source_recipe_sha256=fingerprint,expected=expected)))

if __name__=='__main__':
    audit()
