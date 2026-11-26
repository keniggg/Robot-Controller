"""Readback sealed research dependencies before constructing an isolated FCL runner."""
import hashlib,json,os,shutil,sys,subprocess
from pathlib import Path
D=Path(__file__).resolve().parents[1];V=D.parent
R=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'; P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
SC=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877';FX=V/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
OUT=D/'continuous_certificates';LOCAL=D/'source_snapshot/cert_platform'
BASERUN=R/'plans/path_SMALL_CORRECTION';BASECERT=R/'collision_analysis/path_robust_SMALL_CORRECTION'
SETS=R/'error_sets/sets.npz';CFG=FX/'plans/native_stationary/native/native_configuration.json'
EXE=R/'collision_analysis/endpoint_native/native_measured';EXE_OTHER=P/'source_snapshot/native_build/native_measured'
SOURCE=P/'audit/init/independent_camera_settled/observed_start.json'
URDF=SC/'models/research/observed_state_measured_camera_collision.urdf';SRDF=SC/'models/research/alicia_original.srdf';ASSETS=SC/'models/frozen_scene/assets'
DT=.002; RESERVE_M=1e-8
def read(p):return json.loads(p.read_bytes())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def ref(p):return dict(path=str(p),sha256=sha(p))
def save(p,v):
    with p.open('x') as f:json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
def input_roster():
    items=[SETS,BASERUN/'offline_reference.npz',BASERUN/'segments.json',BASERUN/'receipt.json',R/'scripts/endpoint_native.py',EXE,EXE_OTHER,SOURCE,CFG,URDF,SRDF,SC/'models/frozen_scene/model.xml',P/'configs/native_roster_frozen_AB.json',BASECERT/'summary.json',BASECERT/'coverage_map.npz',BASECERT/'single_receipt.json',BASECERT/'corners_receipt.json',BASECERT/'joint_box_receipt.json',R/'collision_analysis/path_mujoco_witnesses.json',
           R/'collision_analysis/path_substep_SMALL_CORRECTION/final_empirical.json',R/'collision_analysis/path_substep_SMALL_CORRECTION/substep_complete_empirical.npz',R/'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_each_2ms.npz',R/'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_grid.json']
    items += list(ASSETS.glob('*'));items += [BASECERT/('coverage_'+c+'.npz') for c in ('empirical','single','corners','joint_box')]
    items += [p for p in (R/'scripts/path_platform').rglob('*') if p.is_file() and '__pycache__' not in str(p)]
    archive={};rows=[]
    for p in items:
        version=V/p.relative_to(V).parts[0]
        if version not in archive:
            archive[version]={line.split('  ',1)[1].lstrip('./'):line[:64] for line in (version/'SHA256SUMS').read_text().splitlines() if '  ' in line}
        expected=archive[version][p.relative_to(version).as_posix().lstrip('./')]
        actual=sha(p);assert actual==expected,(p,expected,actual)
        rows.append(dict(path=str(p),sha256=actual,source_manifest=str(version/'SHA256SUMS')))
    return rows
def prepare():
    rows=input_roster();save(D/'audit/cert_verified_parent_inputs.json',dict(inputs=rows,all_matched=True,checked_before_executing=True))
    for p in (R/'scripts/path_platform').rglob('*'):
        if not p.is_file() or '__pycache__' in str(p):continue
        target=LOCAL/p.relative_to(R/'scripts/path_platform');target.parent.mkdir(exist_ok=True,parents=True)
        if p.name=='experiment_storage.json':
            data=read(p)
            for k in ('experiment_root','archive_root','ros_log_root','maintenance_root'):
                data['backends']['ssd'][k]=str(D if k=='experiment_root' else OUT)
            save(target,data)
        else:shutil.copyfile(p,target);assert sha(p)==sha(target)
def launch(name,script,cargs,extras):
    files=[Path(x['path']) for x in read(D/'audit/cert_verified_parent_inputs.json')['inputs']]
    files += [p for p in LOCAL.rglob('*') if p.is_file()]+[Path(__file__).resolve(),script]+list(extras)
    db={str(p.resolve()):sha(p) for p in files}
    roster=D/'configs'/('cert_roster_'+name+'.json');save(roster,dict(canonical_source_sha256=db));env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1');env.pop('PYTHONPATH',None)
    ids=sorted(os.sched_getaffinity(0)); allowed=ids[-min(3,len(ids)):]
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(OUT/name),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',','.join(map(str,allowed)),'--timeout-sec','1800','--',str(script),'child',*cargs]
    with (D/'audit'/('cert_launch_'+name+'.json')).open('xb') as f:subprocess.run(cmd,cwd=LOCAL,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=1820,check=True)
if __name__=='__main__':prepare()

