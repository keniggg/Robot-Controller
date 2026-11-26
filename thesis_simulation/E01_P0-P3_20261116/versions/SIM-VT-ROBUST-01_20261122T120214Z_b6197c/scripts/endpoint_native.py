"""Read-only exact-state MoveIt/FCL query in the already established offline planning sandbox."""
import hashlib,json,os,subprocess
from pathlib import Path
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228';R=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
T=D.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
EXE=D/'collision_analysis/endpoint_native/native_measured';SOURCE=P/'audit/init/independent_camera_settled/observed_start.json'
CONF=D.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'
URDF=R/'models/research/observed_state_measured_camera_collision.urdf';SRDF=R/'models/research/alicia_original.srdf'
ASSET=R/'models/frozen_scene/assets'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def rd(p):return json.loads(p.read_bytes())
def query(q8s,detailed=True,*,receipt=False):
    assert os.environ.get('INTEGRATED_SANDBOX')=='1'
    qs=q8s.tolist() if hasattr(q8s,'tolist') else [list(x) for x in q8s]
    assert len(qs)<=2000 and len(qs)>0 and all(len(q)==8 for q in qs)
    req=dict(operation='inspect_archived_or_counterfactual_states',source_sha256=sha(SOURCE),detailed=detailed,states=qs)
    proc=subprocess.run([str(x) for x in [EXE,URDF,SRDF,CONF,ASSET,SOURCE]],capture_output=True,text=True,input=json.dumps(req)+'\n',timeout=150)
    if proc.returncode:raise RuntimeError(str((proc.returncode,proc.stderr[-1600:],proc.stdout[-1200:])))
    lines=[s[11:] for s in proc.stdout.splitlines() if s.startswith('SIM_RESULT ')]
    assert len(lines)==1
    res=json.loads(lines[0]);rows=res.get('rows');assert rows and len(rows)==len(qs),res.get('error')
    assert res['diagnostic_only']=='true' and res['planning_permission']=='false' and res['hardware_connected']=='false' and res['ros_connections']=='0'
    assert all([float(v) for v in row['q8_readback']]==q for row,q in zip(rows,qs))
    return (rows,{k:v for k,v in res.items() if k!='rows'}) if receipt else rows

