"""Read completed component records, verify trajectories, never execute a task.

No --output means read-only. Counts never combine unexecuted rows with retries
or promote an IK endpoint, sensor pass or stable hold to grasp success.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import time

from .evidence import read_json, reference, write_new
from .experiment_runner import percentile
from .isolation import _storage


def inspect_physics(row):
    result = read_json(row['physics_result'])
    if result['run_id'] != row['run_id'] or len(result['rounds']) != 1:
        raise ValueError('physical session identity or round count differs')
    outcome = result['rounds'][0]
    trace = outcome['raw_trajectory']
    costs = []
    last_time = 0.
    digest = hashlib.sha256()
    with Path(trace['path']).open('rb') as stream:
        for raw in stream:
            digest.update(raw)
            state = json.loads(raw)
            stamp = state['simulation_time_sec']
            if (state['run_id'] != row['run_id'] or state['round_step'] != len(costs)+1
                    or not math.isfinite(stamp) or stamp <= last_time
                    or not math.isfinite(state['mj_step_wall_ns'])
                    or state['mj_step_wall_ns'] < 0):
                raise ValueError('raw physical progress/identity invalid')
            costs.append(state['mj_step_wall_ns'])
            last_time = stamp
    if digest.hexdigest() != trace['sha256']:
        raise ValueError('raw trajectory digest differs')
    metrics = outcome['metrics']
    if (len(costs) != row['real_steps'] or len(costs) != metrics['physical_steps']
            or len(costs) != result['total_physical_steps']
            or abs(sum(costs)/1e9 - metrics['step_wall_sec']) > 1e-10
            or abs(last_time - metrics['simulated_sec']) > 1e-8):
        raise ValueError('physical trajectory/summary mismatch')
    if outcome['success'] is not None or outcome['full_autonomous_grasp']:
        raise ValueError('component record incorrectly claims task success')
    return dict(case_id=row['case_id'], costs=costs, metrics=metrics,
        stability_qualified=result['stability_qualified'],
        termination=outcome['termination'], trajectory=trace,
        rgbd_metrics=result.get('rgbd_metrics'))


def review(args):
    sources=[]
    def load(path):
        ref=reference(path); sources.append(ref); return read_json(ref)
    catalog=load(args.catalog)
    admitted={r['case_id'] for r in catalog['cases'] if r['center_and_visibility_preflight_passed']}
    cases={}; budgets=[]
    for batch in args.batch:
        report=load(batch);plan=read_json(report['plan'])
        budgets.append(dict(batch=reference(batch),configured_sec=plan['max_wall_sec'],
            actual_wall_sec=report['wall_sec'],overrun_sec=max(0.,report['wall_sec']-plan['max_wall_sec'])))
        for row in report['cases']:
            if row['status']=='not_executed':continue
            key=row['case_id']
            if key in cases:raise ValueError('duplicate physical scene: '+key)
            if not row['physics_isolation']['passed']:raise ValueError('physical isolation failed: '+key)
            if row.get('consumer_isolation') and not row['consumer_isolation']['passed']:
                raise ValueError('sensor consumer isolation failed: '+key)
            cases[key]=dict(row)
    if set(cases)!=admitted:raise ValueError('physical scenes do not exactly cover admitted catalog')
    for pending in args.pending:
        report=load(pending)
        for update in report['cases']:
            row=cases[update['case_id']]
            if row['status']!='perception_not_executed' or not update['isolation_passed']:
                raise ValueError('pending input was retried or not isolated')
            row.update(status=update['status'],reason=update['reason'],consumer_result=update['result'])
    if any(r['status'] in ('not_executed','perception_not_executed') for r in cases.values()):
        raise ValueError('incomplete staged batch')
    for row in cases.values():
        if row.get('consumer_result'):
            result=read_json(row['consumer_result'])
            if result['run_id']!=row['run_id'] or result['grasp_executed'] or result['full_task_end_to_end']:
                raise ValueError('consumer provenance/scope mismatch')
    endpoints={}
    for path in args.endpoints:
        report=load(path)
        for row in report['cases']:
            key=row['case_id']
            if key in endpoints or not row['isolation_passed']:raise ValueError('duplicate/invalid endpoint probe')
            detail=read_json(row['result'])
            if detail['run_id']!=cases[key]['run_id'] or detail['path_planned'] or detail['execution_authority']:
                raise ValueError('endpoint probe provenance/scope mismatch')
            endpoints[key]=row
    passed={k for k,v in cases.items() if v['status']=='front_end_passed_task_not_executed'}
    if set(endpoints)!=passed:raise ValueError('endpoint probes do not cover every frontend pass exactly once')
    started=time.monotonic()
    with ProcessPoolExecutor(max_workers=args.jobs) as executor:
        inspected=list(executor.map(inspect_physics,cases.values()))
    pooled=[];totals=Counter()
    for row in inspected:
        pooled.extend(row.pop('costs'))
        for key in ('physical_steps','simulated_sec','step_wall_sec','controller_sec','observation_sec',
                    'serialization_sec','publication_io_sec','intentional_wait_sec'):
            totals[key]+=row['metrics'][key]
    performance=dict(totals, step_p50_us=percentile(pooled,.5)/1000,
        step_p95_us=percentile(pooled,.95)/1000,
        physics_only_rtf=totals['simulated_sec']/totals['step_wall_sec'],
        percentile_basis='all raw mj_step wall durations pooled; not averaged per-run percentiles',
        parallel_worker_totals_are_not_host_wall_time=True,windows_fps_used=False)
    regions={}
    for row in cases.values():
        key=','.join(map(str,row['image_region']))
        regions.setdefault(key,Counter())[row['status']]+=1
    summary=dict(schema=1,kind='verified_component_batch_review',sources=sources,
        proposed_initial_scenes=len(catalog['cases']),admitted_physical_scenes=len(cases),
        initial_admission_rejections=len(catalog['cases'])-len(cases),
        admission_failure_counts=dict(Counter(r['first_rejection'] for r in catalog['cases']
                                            if not r['center_and_visibility_preflight_passed'])),
        first_stage_counts=dict(Counter(r['status'] for r in cases.values())),
        failure_reasons=dict(Counter(r['reason'] if isinstance(r['reason'],str)
            else json.dumps(r['reason'],sort_keys=True,ensure_ascii=False)
            for r in cases.values() if r.get('reason'))),
        region_counts={k:dict(v) for k,v in regions.items()},
        stable_holds=sum(r['stability_qualified'] for r in inspected),
        physics_only_performance=performance,batch_budgets=budgets,
        frontend_passes=len(passed),ik_solutions=sum(r['ik_passed'] for r in endpoints.values()),
        collision_free_endpoints=sum(r['collision_free_endpoints'] for r in endpoints.values()),
        scenes_with_collision_free_endpoint=sum(r['collision_free_endpoints']>0 for r in endpoints.values()),
        full_task_trials=0,grasp_trials=0,grasp_success_rate=None,task_completion_rate=None,
        path_planning_trials=0,lift_tested=False,hardware_connected=False,
        limitations=['single 80x40x30 mm cuboid, varied pose/resting face; not a withheld object family',
            'nominal CAD optical model; no real-camera calibration acceptance',
            '4 s is settling duration, not a grasp duration limit',
            'headless batches are not connected to Windows publication',
            'endpoint collision tests do not prove continuous trajectories or supplementary-view reachability'],
        exact_unique_coverage_verified=True,raw_trajectories_sha256_verified=True,
        inspection_wall_sec=time.monotonic()-started,
        cases=[dict(case_id=k,run_id=v['run_id'],status=v['status'],reason=v.get('reason'),
            physics_result=v['physics_result'],consumer_result=v.get('consumer_result'),
            endpoint_result=endpoints[k]['result'] if k in endpoints else None) for k,v in sorted(cases.items())])
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--batch',type=Path,action='append',required=True)
    parser.add_argument('--pending',type=Path,action='append',default=[])
    parser.add_argument('--endpoints',type=Path,action='append',required=True)
    parser.add_argument('--jobs',type=int,choices=range(1,9),default=8)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    storage=binding=None
    if args.output:storage,binding=_storage(args.output,'ssd')
    result=review(args)
    brief={k:v for k,v in result.items() if k not in ('cases','sources','region_counts')}
    if args.output:
        args.output.mkdir();write_new(args.output/'results.json',result)
        (args.output/'analysis_summary.md').write_text(
            '# 已完成的组件实验核验\n\n完整任务和抓取试验均为 0；以下数据不代表抓取成功率。\n\n'
            + '```json\n'+json.dumps(brief,ensure_ascii=False,indent=2)+'\n```\n')
        storage.validate(args.output,expected=binding)
    print(json.dumps(brief,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
