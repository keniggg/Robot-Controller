"""Use the parent's genuine standalone MoveIt 1.1.16/FCL planner, under its no-network kernel isolation."""
import hashlib,json,os,sys,subprocess
from pathlib import Path
from types import SimpleNamespace
def rd(p):return json.loads(p.read_bytes())
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def emit(p,d):
    with p.open('x') as f:json.dump(d,f,ensure_ascii=False,indent=2);f.write('\n')
D=Path(__file__).resolve().parents[1];V=D.parent
P=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
OLD=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228';WORK=D/'source_snapshot/cert_platform'
script=Path(__file__).resolve();files=D/'candidate_paths/spatial_legs.json'
def run():
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);sys.path.insert(0,str(OLD/'source_snapshot'))
    import native_pair_routes as nt
    loader=nt.loadmod('orig',nt.MOD);st=rd(nt.SOURCE)
    req=loader.Native(SimpleNamespace(native=nt.EXE,root=nt.PARENT,config=nt.CONF),nt.MODEL,nt.SOURCE,out)
    legs=rd(files)['candidates'];rows=[]
    for role in ('A','B'):
        seq=legs[role]['waypoints_q8']
        for i,(a,b) in enumerate(zip(seq,seq[1:])):
            code=f'{role}_{i}'; r=req.request(code,'plan_post_anchor',anchor_start=a[:6],goal=b[:6],planning_time_sec=5.,velocity_scaling=.15,acceleration_scaling=.20)
            ok=loader.ispass(r['solved'])
            pts=loader.normalize_trajectory(r) if ok else []
            if ok:assert pts[0]['positions']==a[:6] and pts[-1]['positions']==b[:6]
            rows.append(dict(role=role,leg=i,native_plan_id=code,solved=ok,trajectory=pts,same_two_endpoints_and_straight_segment=len(pts)==2,
                source_finger_state_m=st['qpos'][6:8],diagnostic_fixed_finger_positions_m=a[6:],original_postcheck=int(r.get('dense_postcheck_count',0)),
                result_file=code+'_result.json',sha256=h(out/(code+'_result.json'))))
    emit(out/'geometric_plan_readback.json',dict(native_solver='RRTConnect/IPTP',operations='original plan_post_anchor',results=rows,integrations=0,hardware=0))
def launch():
    parent=rd(OLD/'configs/native_roster_frozen_AB.json')['canonical_source_sha256'];assert all(h(Path(f))==s for f,s in parent.items())
    for path in [script,files,*[p for p in WORK.rglob('*') if p.is_file() and '__pycache__' not in p.parts]]:
        parent[str(path.resolve())]=h(path)
    roster=D/'configs/design_native_sources_r2.json';emit(roster,dict(canonical_source_sha256=parent))
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(D/'candidate_paths/native_waypoints'),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','180','--',str(script),'child']
    env={**os.environ,'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    with (D/'results/design_native_launch_r2.log').open('xb') as f:
        subprocess.run(cmd,cwd=WORK,env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=200)
if __name__=='__main__':
    run() if sys.argv[1]=='child' else launch()