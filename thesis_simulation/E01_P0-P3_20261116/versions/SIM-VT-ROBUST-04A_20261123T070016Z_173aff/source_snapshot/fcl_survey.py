"""One typed request to locally compiled native FCL. Geometry-only dispatch with an exact eight-axis readback."""
import json,os,subprocess
from fcl_inputs import *
def query(q8s,detailed=True,receipt=False):
    assert os.environ.get('INTEGRATED_SANDBOX')=='1' and detailed and receipt
    base=D/'source_snapshot/fcl_native';exe=base/'native_measured';build=read(base/'build.json');assert sha(exe)==build['new_exe_sha256'] and sha(base/'native_measured.cpp')==build['new_cpp_sha256']
    req=dict(operation='inspect_archived_or_counterfactual_states',source_sha256=sha(ROLES['frozen_scene']),detailed=True,states=q8s)
    src=[exe,ROLES['urdf'],ROLES['srdf'],ROLES['native_config'],SC/'models/frozen_scene/assets',ROLES['frozen_scene']]
    run=subprocess.run([str(p) for p in src],input=json.dumps(req)+'\n',capture_output=True,text=True,timeout=150)
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    label='source' if len(q8s)==1 else 'six_poses'
    (output/(label+'_full_native_stdout.log')).write_text(run.stdout)
    (output/(label+'_native_stderr.log')).write_text(run.stderr)
    assert run.returncode==0,run.stderr[-500:]
    lines=[r[11:] for r in run.stdout.splitlines() if r.startswith('SIM_RESULT ')]
    assert len(lines)==1
    res=json.loads(lines[0]);assert 'rows' in res,res.get('error',res)
    rows=res.pop('rows');assert len(rows)==len(q8s) and res['diagnostic_only']=='true' and res['planning_permission']=='false' and res['hardware_connected']=='false' and res['ros_connections']=='0'
    for row,q in zip(rows,q8s):assert bits(q)==bits([float(x) for x in row['q8_readback']])
    return rows,res

