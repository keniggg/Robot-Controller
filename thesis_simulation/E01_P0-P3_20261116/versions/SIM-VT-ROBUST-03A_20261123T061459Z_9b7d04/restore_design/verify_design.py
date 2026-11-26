"""Static evidence and syntax verification only. Does not import the recovery design or MuJoCo."""
import ast, csv, hashlib, json, pathlib, struct
from xml.etree import ElementTree as ET
HERE=pathlib.Path(__file__).resolve().parent
V=HERE.parent.parent
OBS=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
SC=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
ROB=V/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
REUSE=V/'SIM-REUSE-01_20261119T012026Z_3b8ebc'
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<19),b''):h.update(b)
    return h.hexdigest()
def dump(p,val):
    b=(json.dumps(val,ensure_ascii=False,indent=2)+'\n').encode()
    if p.exists():
        if p.read_bytes()!=b:raise ValueError('Output changed since first audit: '+str(p))
    else:p.write_bytes(b)
def main():
    files={'settled':OBS/'raw/independent_settled/physically_settled_initial_state.json','observed':OBS/'audit/init/independent_camera_settled/observed_start.json',
           'model_xml':SC/'models/frozen_scene/model.xml','original_restore_code':OBS/'source/independent_init_worktree/simulation_validation/research_observation_pilot.py',
           'historical_full':OBS/'raw/physics/formal_001/restore_verification.json','prior_masked':ROB/'restored_state/recovery_receipt.json',
           'state_layout':ROB/'restored_state/state_layout.csv','scene_identity':ROB/'scene_identity/receipt.json',
           'historical_q8_fcl':ROB/'native_fcl/isolated/source_only_actual_native.json','isolated_core':ROB/'source_snapshot/finger_platform/simulation_validation/isolation.py',
           'runtime_configuration':SC/'configs/observation_vision.json'}
    root=ET.parse(files['model_xml']).getroot();assetdir=files['model_xml'].parent
    for node in root.findall('asset/*'):
        if node.get('file'):
            key='asset_'+node.get('name');files[key]=(assetdir/'assets' if node.tag=='mesh' else assetdir)/node.get('file')
    runtime=pathlib.Path(json.loads(files['runtime_configuration'].read_text())['mujoco_path'])/'mujoco'
    for name in ['libmujoco.so.3.2.3','__init__.py','_callbacks*.so','_functions*.so','_enums*.so','_structs*.so']:
        a=list(runtime.glob(name));assert len(a)==1;files['runtime_'+a[0].name]=a[0]
    refs={};manifests={}
    for k,p in files.items():
        ver=V/p.relative_to(V).parts[0];manifest=ver/'SHA256SUMS'
        if ver not in manifests:
            manifests[ver]={s.split('  ',1)[1].lstrip('./'):s[:64] for s in manifest.read_text().splitlines() if '  ' in s}
        expected=manifests[ver][p.relative_to(ver).as_posix()]
        code=sha(p);assert code==expected,(k,p)
        refs[k]=dict(path=str(p),sha256=code,source_manifest=str(manifest))
    st=json.loads(files['settled'].read_text());obs=json.loads(files['observed'].read_text())
    layout=list(csv.DictReader(files['state_layout'].open(encoding='utf-8-sig')))
    v=struct.pack('<146d',*st['state']);ctrl=struct.pack('<8d',*st['ctrl']);fullhash=hashlib.sha256(v).hexdigest()
    assert obs['state_spec']==st['state_spec']==8191 and obs['source_step']==st['source_step']==128
    assert fullhash==obs['integration_f64le_sha256'] and v==struct.pack('<146d',*obs['state'])
    assert v[44*8:52*8]==ctrl and all(x!=0 for x in st['ctrl'])
    assert st['model_sha256']==refs['model_xml']['sha256']==obs['model_sha256'] and obs['fresh_state_sha256']==refs['settled']['sha256']
    assert [(r['field'],r['offset'],r['size']) for r in layout if r['field'] in ('mjSTATE_WARMSTART','mjSTATE_CTRL')]==[('mjSTATE_WARMSTART','30','14'),('mjSTATE_CTRL','44','8')]
    locked=dict(inputs=refs,model_sha256=st['model_sha256'],integration_sha256=fullhash,ctrl_bytes_sha256=hashlib.sha256(ctrl).hexdigest(),
            total_slots=146,ctrl_slots=8,source_step=128,source_group=st['source_group_id'],state_spec=8191)
    dump(HERE/'locked_inputs.json',locked)
    codefile=HERE/'reviewed_restore.py';text=codefile.read_text();tree=ast.parse(text)
    # Parse without importing or executing any logic from the future review module.
    funcs={n.name for n in tree.body if isinstance(n,ast.FunctionDef)}
    methods=[n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)]
    forbidden={'mj_step','mj_step1','mj_step2','mj_resetData','mj_resetDataKeyframe','launch','Popen','run','connect','render','set_mjcb_control'}
    assert 'future_isolated_review' in funcs and not forbidden.intersection(methods)
    assert all(not any(isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='future_isolated_review' for n in ast.walk(top)) for top in tree.body if not isinstance(top,ast.FunctionDef))
    imports=[n for n in tree.body if isinstance(n,(ast.Import,ast.ImportFrom))]
    assert all(not any('mujoco' in x.name for x in n.names) for n in imports)
    calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr in ['mj_setState','mj_forward']]
    dump(HERE/'static_review.json',dict(syntax='ast.parse',model_loaded=False,recovery_module_imported=False,state_restorations=0,ctrl_writes=0,physics_steps=0,
         fcl_queries=0,forbidden_calls_found=[],functions=sorted(funcs),code=sha(codefile),verification_script=sha(pathlib.Path(__file__)),
         proposed_native_api_sites=[{'name':n.func.attr,'line':n.lineno} for n in calls],source_digests_verified=len(refs),
         locked_input_hash=sha(HERE/'locked_inputs.json'),runtime_verified=False,authorization_in_this_version=False))
if __name__=='__main__':main()

