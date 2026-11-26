"""Finite native-planning coverage of existing real virtual-sensor records.

This is a planning component batch, not new physical stepping or a grasp rate.
No result permits actuation. Sensor-derived candidates only, no world truth.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor,as_completed
import json
import os
from pathlib import Path
import time
from collections import Counter
from queue import Queue

from .evidence import reference,checked_path,write_new,plain
from .isolation import run_isolated,WORKSPACE


def worker(a):
    from .native_moveit import NativeMoveIt
    from .unknown_packet import load_packet
    import numpy as np
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    case=json.loads(Path(a.case).read_bytes());config=json.loads(checked_path(case['source_config']).read_bytes())
    sensor=checked_path(config['sensor']);meta,arrays=load_packet(sensor.parent)
    proposal_ref=config['consumer_estimates'][1];proposals=json.loads(checked_path(proposal_ref).read_bytes())
    if proposals['sensor_stamp_ns']!=meta['stamp_ns']:raise ValueError('candidate timestamp differs')
    start=np.asarray(arrays['joint_positions'],float).tolist()
    if len(start)!=6:raise ValueError('six measured robot joints required')
    native=NativeMoveIt(a.build_result,a.parameters,out/'native',case['seed'])
    rows=[];started=time.monotonic();error=None
    criteria=dict(schema=1,max_candidates=24,case_wall_budget_sec=30.,
        native_ik_timeout_sec=.2,native_path_budget_sec=.25,velocity_scaling=.2,acceleration_scaling=.3,
        native_collision_scope='robot-only FCL/SRDF; original perception proposal geometry; no task scene/path guard or execution authority',
        initial_finger_displacement_m=.0225,initial_aperture_source='same 45mm initial state as the source physical batch',
        task_trial=False,mj_step_calls=0,object_truth_passed=False,seed=case['seed'],
        sensor=config['sensor'],candidates=proposal_ref,source_configuration=case['source_config'])
    write_new(out/'configuration_criteria.json',criteria)
    event=(out/'events.jsonl').open('x',buffering=1)
    base=dict(start=start,right_finger_position_m=.0225,objects=[])
    try:
        initial=native.query(dict(base,operation='check'))
        for index,candidate in enumerate(proposals['candidates'][:24]):
            if time.monotonic()-started>=30.:rows.append(dict(index=index,classification='CASE_BUDGET_EXHAUSTED'));break
            tick=time.monotonic();row=dict(index=index,source_stamp_ns=meta['stamp_ns'],required_open_width_m=candidate['required_open_width_m'])
            if not initial['valid']:
                row['classification']='INITIAL_ROBOT_COLLISION_OR_LIMIT';rows.append(row);break
            target=np.asarray(candidate['T_base_tool0'],float).reshape(-1).tolist()
            ik=native.query(dict(base,operation='ik',target=target,timeout_sec=.2));row['ik']=ik
            if not ik['solved']:row['classification']='NO_COLLISION_FREE_IK_WITHIN_BUDGET'
            else:
                path=native.query(dict(base,operation='plan',goal=ik['solution'],planning_time_sec=.25,
                    velocity_scaling=.2,acceleration_scaling=.3))
                row['path']=path;row['classification']='ROBOT_PATH_FOUND' if path['solved'] else 'NO_ROBOT_PATH_WITHIN_BUDGET'
            row['wall_sec']=time.monotonic()-tick;rows.append(row)
            event.write(json.dumps(dict(index=index,classification=row['classification'],utc_ns=time.time_ns()))+'\n')
    except BaseException as exc:error=repr(exc)
    finally:native.close();event.close()
    counts=dict(Counter(r['classification'] for r in rows))
    result=dict(schema=1,case_id=case['case_id'],seed=case['seed'],rows=rows,classifications=counts,
        wall_sec=time.monotonic()-started,error=error,hardware_connected=False,real_mj_step_calls=0,
        initial_state_valid=initial['valid'] if 'initial' in locals() else None,
        grasp_success=None,full_task_trials=0,execution_authority=False,
        trajectory_log=reference(out/'native/queries.jsonl'),configuration=reference(out/'configuration_criteria.json'))
    write_new(out/'results.json',result)
    (out/'analysis_summary.md').write_text('# Native planning component\n\n'+json.dumps(counts,ensure_ascii=False)+'\n\n'
        'Inputs are measured virtual RGB-D estimates; this is robot-only KDL/FCL/OMPL planning. '
        'World contact, task path gates, execution, closure and lift were not validated. Grasp success is null.\n'
        +'Error: '+str(error)+'\n')
    if error:raise RuntimeError(error)


def run(a):
    from .isolation import _storage
    storage,binding=_storage(a.output,'ssd');a.output.mkdir()
    sources=[]
    for batch in a.prior_batch:
        for path in sorted(batch.glob('*/configuration_criteria.json')):
            config=json.loads(path.read_bytes())
            if 'consumer_estimates' in config and 'sensor' in config:sources.append(path)
    if not 1<=len(sources)<=256:raise ValueError('finite source catalog required')
    identifiers=[p.parent.name for p in sources]
    if len(set(identifiers))!=len(identifiers):raise ValueError('duplicate source cases')
    cpus=list(range(4,12));jobs=min(a.jobs,len(cpus),len(sources))
    if not 1<=jobs<=8:raise ValueError('worker bound')
    source_rows=[]
    for i,path in enumerate(sources):
        row=dict(case_id=path.parent.name,seed=20261105+i,source_config=reference(path))
        casefile=a.output/('case_%03d.json'%i);write_new(casefile,row);source_rows.append((row,casefile))
    write_new(a.output/'configuration_criteria.json',dict(schema=1,cases=[r for r,f in source_rows],
        jobs=jobs,cpus=cpus[:jobs],max_case_wall_sec=60,max_batch_wall_sec=600,
        frozen_source=reference(a.source_manifest),native_build=reference(a.build_result),
        parameters=reference(a.parameters),storage_binding=binding,automatic_retry=False,
        kind='native robot-path component batch; no new physical or complete-task trials'))
    started=time.monotonic();rows=[];available=Queue()
    for cpu in cpus[:jobs]:available.put(cpu)
    def one(index):
        row,casefile=source_rows[index];output=a.output/row['case_id']
        if time.monotonic()-started>540:return dict(case_id=row['case_id'],classification='BATCH_BUDGET_UNEXECUTED')
        argv=['-m','simulation_validation.native_planning_batch','worker','--case',str(casefile),
            '--build-result',str(a.build_result),'--parameters',str(a.parameters)]
        cpu=available.get()
        try:isolation=run_isolated(output,a.source_manifest,argv,cpus=[cpu],timeout_sec=60)
        finally:available.put(cpu)
        result=json.loads((output/'results.json').read_bytes()) if (output/'results.json').exists() else {}
        return dict(case_id=row['case_id'],isolation_passed=isolation['passed'],output=str(output),
            result=result,worker_wall_sec=isolation['wall_sec'])
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        pending=[pool.submit(one,i) for i in range(len(source_rows))]
        for done in as_completed(pending):
            rows.append(done.result());print(json.dumps(dict(completed=len(rows),total=len(sources),case_id=rows[-1]['case_id']),ensure_ascii=False),flush=True)
    rows.sort(key=lambda r:r['case_id'])
    if {r['case_id'] for r in rows}!=set(identifiers):raise RuntimeError('missing/duplicate case results')
    counts=Counter()
    for row in rows:counts.update(row.get('result',{}).get('classifications',{}))
    result=dict(schema=1,case_count=len(rows),rows=rows,classifications=dict(counts),
        wall_sec=time.monotonic()-started,all_isolation_passed=all(r.get('isolation_passed',False) for r in rows),
        cases_with_robot_paths=sum(r.get('result',{}).get('classifications',{}).get('ROBOT_PATH_FOUND',0)>0 for r in rows),
        real_mj_step_calls=0,full_task_trials=0,grasp_success_rate=None,hardware_connected=False)
    write_new(a.output/'results.json',result);storage.validate(a.output,expected=binding)
    (a.output/'analysis_summary.md').write_text('# Bounded native planning batch\n\n'+json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2)+'\n\n'
        'These are actual MoveIt KDL/FCL/OMPL component results using prior physical RGB-D records. '
        'Robot-path availability is not grasp success. World contact, full task gates and physical execution remain untested here.\n')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('operation',choices=('run','worker'))
    p.add_argument('--build-result',type=Path,required=True);p.add_argument('--parameters',type=Path,required=True)
    p.add_argument('--source-manifest',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--prior-batch',action='append',type=Path,default=[]);p.add_argument('--jobs',type=int,default=8);p.add_argument('--case',type=Path)
    a=p.parse_args();worker(a) if a.operation=='worker' else run(a)

if __name__=='__main__':main()
