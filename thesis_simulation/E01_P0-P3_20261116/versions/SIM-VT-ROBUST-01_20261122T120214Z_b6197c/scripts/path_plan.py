"""Offline scene-bound RRTConnect/IPTP and position reference reconstruction, no actuator I/O."""
import hashlib,json,os,subprocess,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
DIAG=ROOT.parent/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
ACT=ROOT.parent/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
sys.path.insert(0,str(DIAG/'source_snapshot'))
sys.path.insert(0,str(ROOT/'scripts'))
import candidate_planning as cp
from candidate_planning import read,ref,save,sha,MODEL,SOURCE,CONF,PARENT,EXE,MOD,URDF,SRDF
from concurrent.futures import ThreadPoolExecutor
WORK=ROOT/'scripts/path_platform'
OUT=ROOT/'plans'
def config(label,goal,goal_id,source_file):
    src=read(SOURCE);des=read(DIAG/'candidate_trajectories/design.json')
    save(ROOT/'configs'/('path_'+label+'.json'),dict(label=label,A=goal,B=des['original_B'],goal_id=goal_id,goal_source=ref(source_file),source=ref(SOURCE),via=des['via']['VIA_PITCH'],start_measurement=src['qpos'][:6],first_command=src['ctrl'],fingers_direct=[-.025,.025],native_planner_fingers=src['qpos'][6:8],kinematic_chain='fixed measured initial arm -> archived VIA_PITCH waypoint -> A -> unchanged B; enforce endpoint zero dq/ddq',scope='offline trajectory reference only'))
def build(label,out):
    cfg=read(ROOT/'configs'/('path_'+label+'.json')); src=read(SOURCE)
    assert cfg['source']==ref(SOURCE) and cfg['goal_source']==ref(Path(cfg['goal_source']['path']))
    pts=[cfg[k] for k in ('start_measurement','via','A','B')];n=cp.native_obj(out/'original_native');api=cp.loadmod('original_api',MOD)
    edges=[]
    for k,(u,v) in enumerate(zip(pts,pts[1:])):
        packet=dict(goal=v,planning_time_sec=5.,velocity_scaling=.15,acceleration_scaling=.20)
        if k:packet['anchor_start']=u
        call='leg_'+str(k);rec=n.request(call,'plan' if not k else 'plan_post_anchor',**packet)
        if not api.ispass(rec['solved']):
            save(out/'native_rejection.json',dict(stage=k,receipt=ref(n.out/(call+'_result.json')),code='ORIGINAL_NATIVE_PATH_UNSOLVED'));return
        states=api.normalize_trajectory(rec)
        assert states[0]['positions']==u and states[-1]['positions']==v
        edges.append(dict(goal_role=['via','A','B'][k],points=states,receipt=ref(n.out/(call+'_result.json')),native_validity_count=int(rec['dense_postcheck_count'])))
    plan=dict(passed=True,edges=edges)
    save(out/'original_native_plan.json',plan)
    from path_retime import make_packet
    packet,phases,intervals=make_packet(label,plan,cfg)
    with (out/'offline_reference.npz').open('xb') as f:np.savez_compressed(f,q8=packet,phase=phases,step=np.arange(len(packet),dtype='i'),time_s=np.arange(len(packet))*.002)
    save(out/'segments.json',intervals)
    snap=OUT/('path_'+label)/'offline_reference.npz'
    rec=dict(label=label,rows=len(packet),dt_s=.002,last_time_s=(len(packet)-1)*.002,
      source=ref(SOURCE),native_receipts=[e['receipt'] for e in edges],sha256=sha(out/'offline_reference.npz'),goal_source=cfg['goal_source'],joint_velocity_limit_rad_s=read(cp.SPEC)['limits']['arm_velocity_rad_s'],joint_acceleration_limit_rad_s2=read(cp.SPEC)['limits']['arm_acceleration_rad_s2'],
      zero_actuator_writes=True,integrations=0,independent_new_reference=not label.startswith('original'),original_request_fixed_open_fingers=cfg['native_planner_fingers'],direct_distance_fingers=cfg['fingers_direct'])
    if label.startswith('original'):
        parent=DIAG/'candidate_trajectories/nominal/VIA_PITCH/candidate.npz'
        with np.load(parent,allow_pickle=False) as old:
            rec['parent_all_positions_bitwise_equal']=packet.tobytes()==old['ref'].tobytes()
            rec['parent_phase_equal']=np.array_equal(phases,old['phase'])
            rec['parent_max_abs_position_difference']=float(np.max(abs(packet-old['ref'])))
        assert rec['parent_all_positions_bitwise_equal'] and rec['parent_phase_equal']
        rec['actual_parent_reference']=ref(parent)
    save(out/'receipt.json',rec)
def launch(role,label,script,deps):
    dst=OUT/(role+'_'+label) if role=='path' else ROOT/'collision_analysis'/(role+'_'+label)
    layer=read(ACT/'configs/native_roster_frozen_AB.json')['canonical_source_sha256']
    files=list(deps)+[p for p in WORK.rglob('*') if p.is_file() and '__pycache__' not in str(p)]
    files+= [Path(__file__).resolve(),script]
    layer.update({str(p.resolve()):sha(p) for p in files})
    roster=ROOT/'configs'/('path_roster_'+role+'_'+label+'.json')
    save(roster,dict(canonical_source_sha256=layer))
    cpus=sorted(os.sched_getaffinity(0));jobs=min(5,len(cpus))
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(dst),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',','.join(map(str,cpus[:jobs])),'--timeout-sec','1200','--',str(script),'child',label]
    env={**os.environ,'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    with (ROOT/'audit'/('path_launch_'+role+'_'+label+'.json')).open('xb') as f:subprocess.run(cmd,cwd=WORK,env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=1220)
if __name__=='__main__':
    mode,label=sys.argv[1:3]
    if mode=='register':
        if label.startswith('original'):
            p=DIAG/'candidate_trajectories/design.json';config(label,read(p)['original_A'],'frozen_reference_A',p)
        else:
            p=Path(sys.argv[3]);config(label,json.loads(sys.argv[4]),sys.argv[5],p)
    elif mode=='launch':
        cfg=ROOT/'configs'/('path_'+label+'.json')
        launch('path',label,Path(__file__).resolve(),[cfg,Path(read(cfg)['goal_source']['path']),ROOT/'scripts/path_retime.py',DIAG/'source_snapshot/candidate_planning.py'])
    elif mode=='child':
        assert os.environ.get('INTEGRATED_SANDBOX')=='1'
        build(label,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))

