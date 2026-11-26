"""Bounded complete-A dynamics -> nominal RGB-D -> original perception batch.

This is a front-end component suite, not an autonomous grasp success test.
No scene replacements, retries, parameter tuning, hardware, or publication.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor,as_completed
import json
import os
from pathlib import Path
import queue
import signal
import threading
import time
import uuid

from .evidence import reference,write_new
from .isolation import _storage,run_isolated


def select_cases(catalog,count):
    rows=catalog['cases']
    if len({r['case_id'] for r in rows})!=len(rows):raise ValueError('duplicate catalog case')
    accepted=[r for r in rows if r['center_and_visibility_preflight_passed']]
    if not 1<=count<=min(256,len(accepted)):raise ValueError('bounded available scene count required')
    return accepted[:count]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=['plan','run'],default='plan',nargs='?')
    for key in ('output','source-manifest','catalog','static-scene','static-zip','nominal-camera-registration','perception-config'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--count',type=int,default=1)
    p.add_argument('--workers',type=int,choices=range(1,9),default=8)
    p.add_argument('--max-wall-sec',type=float,default=600.)
    args=p.parse_args()
    if not 0<args.max_wall_sec<=900:raise ValueError('finite batch wall limit required')
    selected=select_cases(json.loads(args.catalog.read_bytes()),args.count)
    cpus=sorted(os.sched_getaffinity(0))[-args.workers:]
    storage,binding=_storage(args.output,'ssd')
    plan=dict(schema=1,kind='A_nominal_sensor_and_original_perception_batch',case_ids=[r['case_id'] for r in selected],
        planned_scenes=len(selected),workers=len(cpus),cpus=cpus,storage_binding=binding,
        catalog=reference(args.catalog),source_manifest=reference(args.source_manifest),
        camera_registration=reference(args.nominal_camera_registration),perception_config=reference(args.perception_config),
        static_manifest=reference(args.static_scene/'manifest.json'),static_zip=reference(args.static_zip),
        max_wall_sec=args.max_wall_sec,per_sensor_timeout_sec=60.,per_consumer_timeout_sec=40.,
        preparation_sim_sec=4.,preparation_scope='servo/gravity settling before sensor exposure, not task-duration limit',
        first_failure_semantics='scene admission / dynamics / optics / selection / geometry / proposals separately',
        success=None,full_task_trials=0,auto_retry=False,hardware_connected=False,publication=False)
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    args.output.mkdir();write_new(args.output/'plan.json',plan)
    stop=threading.Event();pool_cpus=queue.Queue()
    for cpu in cpus:pool_cpus.put(cpu)
    signal.signal(signal.SIGINT,lambda *a:stop.set());signal.signal(signal.SIGTERM,lambda *a:stop.set())
    start=time.monotonic();deadline=start+args.max_wall_sec
    def run(case):
        cid=case['case_id'];cpu=pool_cpus.get()
        try:
            if stop.is_set() or time.monotonic()>=deadline:
                return dict(case_id=cid,status='not_executed',reason='bounded_batch_stop',real_steps=0)
            storage.validate(args.output,expected=binding)
            output=args.output/cid;output.mkdir();run_id='mujoco-'+uuid.uuid4().hex
            scenario=args.catalog.parent/cid/'results.json'
            write_new(output/'configuration_criteria.json',dict(plan=reference(args.output/'plan.json'),
                scene=reference(scenario),run_id=run_id,seed=case['seed']))
            argv=['-m','simulation_validation.a_physics_worker','--static-scene',str(args.static_scene),
                '--static-zip',str(args.static_zip),'--run-id',run_id,'--profile','mimic_adjacent_implicit',
                '--opening-m','.045','--round-sim-sec','4','--max-wall-sec','50','--headless',
                '--qualify-stability','--telemetry-rgbd','--nominal-camera-registration',str(args.nominal_camera_registration),
                '--initial-scene',str(scenario),'--export-sensor-packet']
            iso=run_isolated(output/'physics',args.source_manifest,argv,cpus=[cpu],timeout_sec=min(60.,max(1.,deadline-time.monotonic())))
            path=output/'physics/worker_results.json';physical=json.loads(path.read_bytes()) if path.exists() else {}
            row=dict(case_id=cid,run_id=run_id,pose_group=case['pose_group'],image_region=case['image_region'],
                support_axis=case['object_support_axis'],cpu=cpu,real_steps=physical.get('total_physical_steps',0),
                physics_result=reference(path) if path.exists() else None,physics_isolation=iso,
                grasp_success=None,full_task_end_to_end=False)
            if not iso['passed']:row.update(status='physics_infrastructure_failure')
            elif not physical['stability_qualified']:
                row.update(status='dynamic_preparation_rejected',reason=[r['termination'] for r in physical['rounds']])
            elif not physical.get('sensor_export',{}).get('exported'):
                row.update(status='nominal_optical_input_rejected')
            elif stop.is_set() or time.monotonic()>=deadline:
                row.update(status='perception_not_executed',reason='bounded_batch_stop')
            else:
                consumer=run_isolated(output/'consumer',args.source_manifest,['-m','simulation_validation.unknown_consumer',
                    '--packet',str(output/'physics/public_sensor'),'--config',str(args.perception_config),
                    '--private-root',str(args.output)],cpus=[cpu],timeout_sec=min(40.,max(1.,deadline-time.monotonic())))
                path=output/'consumer/results.json';perception=json.loads(path.read_bytes()) if path.exists() else {}
                row.update(consumer_isolation=consumer,consumer_result=reference(path) if path.exists() else None)
                if not consumer['passed']:row.update(status='consumer_infrastructure_failure')
                elif perception.get('first_failure_stage'):
                    row.update(status=perception['first_failure_stage'],reason=perception.get('failure_reason'))
                else:row.update(status='front_end_passed_task_not_executed')
            write_new(output/'results.json',row)
            (output/'events.jsonl').write_text(json.dumps(dict(event='scene_finished',utc_ns=time.time_ns(),**row))+'\n')
            (output/'analysis_summary.md').write_text('前端组件批次：'+row['status']+'。抓取与完整任务未执行。\n')
            return row
        finally:pool_cpus.put(cpu)
    rows=[]
    with (args.output/'events.jsonl').open('x',buffering=1) as events:
        with ThreadPoolExecutor(max_workers=len(cpus)) as executor:
            futures={executor.submit(run,c):c for c in selected}
            for future in as_completed(futures):
                case=futures[future]
                try:row=future.result()
                except Exception as exc:
                    stop.set();row=dict(case_id=case['case_id'],status='orchestrator_error',reason=repr(exc),real_steps=None)
                rows.append(row);events.write(json.dumps(dict(event='result_collected',utc_ns=time.time_ns(),**row))+'\n')
                print(json.dumps(dict(completed=len(rows),case_id=row['case_id'],status=row['status']),ensure_ascii=False),flush=True)
    order={c['case_id']:i for i,c in enumerate(selected)};rows.sort(key=lambda r:order[r['case_id']])
    result=dict(schema=1,plan=reference(args.output/'plan.json'),cases=rows,
        wall_sec=time.monotonic()-start,status_counts=dict(Counter(r['status'] for r in rows)),
        real_mj_step_calls=sum(r.get('real_steps') or 0 for r in rows),
        physical_trials=sum(r.get('real_steps',0) is not None and r.get('real_steps',0)>0 for r in rows),
        full_task_trials=0,grasp_success_rate=None,task_completion_rate=None,hardware_connected=False)
    write_new(args.output/'results.json',result)
    (args.output/'analysis_summary.md').write_text('有限批次已完成。仅动力学准备、名义传感器和原生产感知/候选；完整任务次数为0。\n\n'+json.dumps({k:v for k,v in result.items() if k!='cases'},ensure_ascii=False,indent=2)+'\n')
    storage.validate(args.output,expected=binding)
    print(json.dumps({k:v for k,v in result.items() if k!='cases'},ensure_ascii=False))
    return int(any(r['status'] in ('orchestrator_error','physics_infrastructure_failure','consumer_infrastructure_failure') for r in rows))


if __name__=='__main__':raise SystemExit(main())
