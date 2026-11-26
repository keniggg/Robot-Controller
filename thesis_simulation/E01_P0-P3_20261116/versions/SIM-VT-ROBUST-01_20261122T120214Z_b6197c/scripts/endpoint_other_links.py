"""Check every nonfinger moving link vs each existing world object through the original native endpoint query."""
import json,subprocess,os,sys,csv
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from endpoint_native import *
import numpy as np
OLD_EXE=P/'source_snapshot/native_build/native_measured'
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2);f.write('\n')
def child():
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);des=rd(D/'candidate_poses/shortlist.json')
    rad=np.asarray(rd(T/'candidate_trajectories/design.json')['rigid_radius_m_per_rad_or_m'][:6])
    with np.load(D/'error_sets/sets.npz') as z:
        lo=z['lo'];hi=z['hi'];e=z['e6']
    # Geometry proof from all measured mesh vertices; previous variant radius uses a slightly wider slide.
    import importlib.util
    src=D.parent/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240/source_snapshot/native_continuous.py'
    spec=importlib.util.spec_from_file_location('radius_source',src);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    fixed_radius=np.array(mod.joint_radii({'left_finger':-.025,'right_finger':.025}))
    assert (rad>=fixed_radius).all()
    proof={}
    for pose in [des['original_A']]+des['candidates']:
        req=dict(operation='query_endpoint_pairs',source_sha256=sha(SOURCE),positions=pose['q_rad'])
        code=subprocess.run([str(x) for x in [OLD_EXE,URDF,SRDF,CONF,ASSET,SOURCE]],input=json.dumps(req)+'\n',capture_output=True,text=True,check=True,timeout=60)
        x=json.loads(next(l[11:] for l in code.stdout.splitlines() if l.startswith('SIM_RESULT ')))
        assert x['endpoint_valid']=='true' and not x.get('endpoint_contacts') and x['hardware_connected']=='false'
        links=set(['Link%d'%i for i in range(1,7)]+['Grasp_base']);objects={'observed_support','carton_work_support','diagnostic_target'}
        pairs={tuple(sorted([row['a'],row['b']])):float(row['distance_m']) for row in x['world_pair_distances']}
        keys=[tuple(sorted([link,obj])) for link in links for obj in objects];assert all(k in pairs for k in keys)
        low=min(pairs[k] for k in keys);key=min(keys,key=lambda k:pairs[k])
        er=float(np.max(np.abs(e)@rad));box=float(rad@np.maximum(abs(lo),abs(hi)))
        proof[pose['name']]=dict(nominal_minimum_nonfinger_m=low,nominal_minimum_pair=key,checked_names=sorted(links),world_objects=sorted(objects),
            archived_input_fingers_m=rd(SOURCE)['qpos'][6:8],all_others_upstream_of_finger_prismatic_joints=True,
            selected_signed_box_motion_upper_m=box,other_links_entire_box_lower_bound_m=low-box-1e-8,
            max_empirical_motion_upper_m=er,other_links_all_history_lower_bound_m=low-er-1e-8,
            relations=[dict(pair=k,nominal_m=pairs[k],conservative_entire_box_lower_m=pairs[k]-box-1e-8) for k in keys])
        save(out/(pose['name']+'_original_pair_receipt.json'),x)
    save(out/'environment_scope.json',dict(poses=proof,radii_applied_m=rad.tolist(),radii_recalculated_at_exact_experimental_fingers_m=fixed_radius.tolist(),
           all_selected_radii_safe=bool(np.all(rad>=fixed_radius)),motion=False))
def launch():
    work=D/'scripts/path_platform';roster=rd(P/'configs/native_roster_frozen_AB.json')['canonical_source_sha256'].copy()
    src=D.parent/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240/source_snapshot/native_continuous.py'
    roster.update({str(p.resolve()):sha(p) for p in [Path(__file__),D/'scripts/endpoint_native.py',D/'candidate_poses/shortlist.json',D/'error_sets/sets.npz',T/'candidate_trajectories/design.json',src,OLD_EXE]+[p for p in work.rglob('*') if p.is_file()]})
    r=D/'collision_analysis/endpoint_other_roster.json';save(r,dict(canonical_source_sha256=roster))
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    args=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(D/'collision_analysis/endpoint_other_links'),'--source-manifest',str(r),'--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(Path(__file__).resolve()),'child']
    with (D/'collision_analysis/endpoint_other_launcher.log').open('xb') as f:subprocess.run(args,cwd=work,env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
if __name__=='__main__':
    if sys.argv[1]=='launch':launch()
    else:child()

