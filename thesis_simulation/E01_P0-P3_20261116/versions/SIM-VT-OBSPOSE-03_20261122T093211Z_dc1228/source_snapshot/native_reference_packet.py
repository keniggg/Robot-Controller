"""Freeze an executively bounded six-axis reference; perform no motion or rendering."""
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parent))
from native_pair_routes import CONF,EXE,HERE as ROUTES,MODEL,MOD,PARENT,RADIUS,ROOT,SOURCE,URDF,WORK,loadmod,read,ref,save,sha

POLICY=ROOT/'configs/native_reference_policy.json'
NPZ=ROOT/'plans/native_formal_reference.npz'
DETAIL=ROOT/'plans/native_formal_reference.json'
OUT=ROOT/'plans/fcl_actual_references'
PRE=ROOT/'plans/fcl_frozen_AB'
SRC=ROOT.parent/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src'
GUARD=SRC/'alicia_flexible_grasp/robot/observation_path_guard.py'
ENV={'PYTHONDONTWRITEBYTECODE':'1'}


def schedule():
    import numpy as np
    sys.path.insert(0,str(SRC))
    from native_format_sections import format_sections
    api=loadmod('original_native',MOD)
    source=read(SOURCE); policy=read(POLICY)
    route=read(PRE/'route_summary.json')
    assert read(PRE/'isolation_result.json')['passed'] and route['full_measured_source']==ref(SOURCE)
    legs=route['edges']
    assert len(legs)==2 and all(x['accepted'] and x['waypoints']==2 for x in legs)
    native=[api.normalize_trajectory(read(Path(x['native_receipt']['path']))) for x in legs]
    goals=read(ROOT/'configs/native_routes_frozen_AB.json')['positions']
    result=format_sections(np,dict(outbound=native[0],**{'return':native[1]}),
        dict(goal_rad=goals['A'],second_goal_rad=goals['B']),source,read(CONF),policy)
    rows=result.pop('samples')
    q=np.array([r['arm_position_rad'] for r in rows])
    phase=np.array([r['phase'] for r in rows])
    fingers=np.array(source['ctrl'][6:8])
    refs=np.column_stack((q,np.tile(fingers,(len(rows),1))))
    assert np.array_equal(fingers,[-.025,.025]) and np.array_equal(refs[0],source['ctrl'])
    assert sum(phase=='hold_A')==sum(phase=='hold_B')==667
    for p,goal in [('hold_A',goals['A']),('hold_B',goals['B'])]:
        idx=np.flatnonzero(phase==p)
        assert idx[-1]-idx[0]==len(idx)-1 and np.array_equal(q[idx],np.tile(goal,(len(idx),1)))
    actuators=ET.parse(MODEL).getroot().find('actuator')
    ranges=np.array([list(map(float,x.get('ctrlrange').split())) for x in actuators])
    assert ranges.shape==(8,2) and all(x.get('ctrllimited')=='true' for x in actuators)
    assert np.all(np.isfinite(refs)) and np.all(refs>=ranges[:,0]) and np.all(refs<=ranges[:,1])
    steps=np.arange(len(rows),dtype=np.int64); elapsed=steps*.002
    expected=[(source['ctrl'][:6],source['qpos'][:6]),(source['qpos'][:6],goals['A']),(goals['A'],goals['B'])]
    for seg,(a,b) in zip(result['trajectory_segments'],expected):
        c=np.asarray(seg['coefficients']);delta=np.subtract(b,a)
        expect=np.outer(delta,[0.,0.,0.,10.,-15.,6.]);expect[:,0]=a
        assert np.max(abs(c-expect))<1e-10
        seg['max_coefficient_deviation_from_monotonic_fifth_order_joint_line']=float(np.max(abs(c-expect)))
    assert len(result['trajectory_segments'])==3
    with NPZ.open('xb') as f:
        np.savez_compressed(f,refs=refs,phase=phase,step=steps,elapsed_s=elapsed)
    result.update(archive=ref(NPZ),phase_names_in_order=list(dict.fromkeys(phase.tolist())),source=ref(SOURCE),native_route=ref(PRE/'route_summary.json'),rows=len(rows),applicable_original_guard=ref(GUARD),mechanical_config=ref(CONF),policy=ref(POLICY),scope='reference only; no action sent',arm_actuator_rollout_bounds=ranges.tolist(),row_clock='step zero is the first row, elapsed_s at dispatch of row, phase source_hold includes initial constant control')
    save(DETAIL,result)


def launch():
    paths=read(ROOT/'configs/native_roster_frozen_AB.json')['canonical_source_sha256'].copy()
    files=[HERE,NPZ,DETAIL,POLICY,GUARD,ROUTES,HERE.parent/'native_format_sections.py',PRE/'route_summary.json',
      PRE/'isolation_result.json',PARENT/'source_snapshot/native/plan_quality_trajectory.py']
    paths.update({str(p.resolve()):sha(p) for p in files})
    roster=ROOT/'configs/native_roster_reference.json'
    save(roster,dict(canonical_source_sha256=paths))
    available=sorted(os.sched_getaffinity(0))
    ids=available[:min(6,len(available))]
    args=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(OUT),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',','.join(map(str,ids)),'--timeout-sec','600','--',str(HERE),'child']
    env={**os.environ,**ENV};env.pop('PYTHONPATH',None)
    with (ROOT/'plans/launch_reference.json').open('xb') as log:
        subprocess.run(args,cwd=WORK,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=620,check=True)
    receipt=read(OUT/'reference_coverage.json')
    assert receipt['passed'] and read(OUT/'isolation_result.json')['passed']
    save(ROOT/'plans/native_reference_admission.json',dict(passed=True,source=ref(SOURCE),measured_source_sha256=sha(SOURCE),native_reference_npz=ref(NPZ),native_reference_spec=ref(DETAIL),full_simulated_motion_reference_steps=receipt['rows'],full_fcl_coverage=ref(OUT/'reference_coverage.json'),isolation=ref(OUT/'isolation_result.json'),full_fcl_dense_and_continuous_qualified=True,dynamic_guard_remains_required=True,formal_steps_dispatched_by_this_program=0))


def child():
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    import numpy as np
    api=loadmod('original_native',MOD)
    with np.load(NPZ,allow_pickle=False) as f: refs=f['refs'][:,:6]
    spec=read(DETAIL);assert spec['archive']==ref(NPZ) and spec['source']==ref(SOURCE)
    radii=np.asarray(read(PRE/'route_summary.json')['joint_radii_upper_m'])
    # A uniform conservative speed bound for the reference between any two grid times.
    vmax=np.max([r['velocity_bound_rad_s'] for r in spec['trajectory_segments']],axis=0)
    halfstep_bound=float(radii@vmax)*.001
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    batch_size=read(POLICY)['batch_size']
    offsets=list(range(0,len(refs)-1,batch_size-1))
    def verify(first):
        dirname='batch_%05d'%first;directory=out/dirname;directory.mkdir()
        n=api.Native(SimpleNamespace(native=EXE,root=PARENT,config=CONF),MODEL,SOURCE,directory)
        batch=refs[first:first+batch_size]
        rr=n.request('exact','verify_references',reference_positions=batch.tolist())
        raw=rr['reference_checks']
        assert api.ispass(rr['verified']) and len(raw)==len(batch)==int(rr['reference_count'])
        measured=np.array([x['positions'] for x in raw],dtype=np.float64)
        assert measured.tobytes()==batch.copy(order='C').tobytes()
        assert all(api.ispass(x['valid']) and int(x['step'])==i for i,x in enumerate(raw))
        return dict(first=first,last=first+len(batch)-1,rows=len(raw),native_result=ref(directory/'exact_result.json'),native_request=ref(directory/'exact_request.json'),min_world_m=float(rr['min_world_distance_m']),min_self_m=float(rr['min_self_distance_m']))
    jobs=min(len(offsets),len(os.sched_getaffinity(0)),int(read(POLICY)['max_parallel_fcl']))
    with ThreadPoolExecutor(max_workers=jobs) as pool: records=list(pool.map(verify,offsets))
    assert records[0]['first']==0 and records[-1]['last']==len(refs)-1 and all(a['last']==b['first'] for a,b in zip(records,records[1:]))
    w=min(x['min_world_m'] for x in records);s=min(x['min_self_m'] for x in records)
    lw=w-halfstep_bound-1e-8;ls=s-2*halfstep_bound-1e-8
    assert min(lw,ls)>0
    save(out/'reference_coverage.json',dict(passed=True,rows=len(refs),unique_temporal_indices=len(refs),run_count=1,actual_bounded_workers=jobs,current_finger_state=read(SOURCE)['qpos'][6:8],world_min_m=w,self_min_m=s,half_step_point_position_upper_m=halfstep_bound,continuous_world_lower_m=lw,continuous_self_lower_m=ls,duplicated_chunk_boundary_refs=len(records)-1,native_batches=records,source=ref(SOURCE),packet=ref(NPZ),simulated_integration_steps=0,dynamic_feedback_responsibility='worker actual joint and scene guards'))


if __name__=='__main__':
    if sys.argv[1]=='schedule': schedule()
    elif sys.argv[1]=='launch': launch()
    elif sys.argv[1]=='child': child()
    else: raise ValueError('unknown mode')

