"""Plan (default), run a finite list, collect originals, summarize, then exit."""
import argparse
import concurrent.futures
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from .evidence import reference,write_new
from .isolation import _storage,run_isolated,WORKSPACE
from .publication import atomic_replace_json,confined,publish


def parse_cases(value):
    cases=[int(x) for x in value.split(',')]
    if not 1<=len(cases)<=10 or any(x not in (0,1,2) for x in cases):
        raise ValueError('one to ten explicitly selected existing fixture cases required')
    return cases


def percentile(values,fraction):
    if not values:return None
    ordered=sorted(values);index=(len(ordered)-1)*fraction;lo=int(index);hi=min(lo+1,len(ordered)-1)
    return ordered[lo]+(ordered[hi]-ordered[lo])*(index-lo)


def collect_round(directory,run_id,case,isolation,host_events,host_metrics,termination=None):
    worker=directory/'physics';executions=[]
    worker.mkdir(exist_ok=True)
    for path in sorted(worker.glob('execution_*.json')):
        executions.append(json.loads(path.read_text()))
    original_responses=[dict(reference=reference(p),value=json.loads(p.read_text()))
        for p in sorted(worker.glob('original_response_*.json'))]
    trajectory=worker/'trajectory.jsonl';step_costs=[];simulated=0.;last_times={};malformed=0
    if trajectory.exists():
        with trajectory.open() as stream:
            for line in stream:
                try:row=json.loads(line)
                except ValueError:malformed+=1;continue
                if row.get('run_id')!=run_id:raise ValueError('trajectory identity changed')
                step_costs.append(row['mj_step_wall_ns']);cycle=row['cycle']
                simulated+=row['simulation_time_sec']-last_times.get(cycle,0.)
                last_times[cycle]=row['simulation_time_sec']
    else:
        trajectory.write_text('')
    status=termination or ('timeout' if isolation.get('returncode')==124 else
        'completed' if isolation.get('passed') else 'infrastructure_error')
    results=dict(schema=1,run_id=run_id,case=case,status=status,isolation=isolation,
        executions=executions,original_responses=original_responses,
        original_trajectory=reference(trajectory),raw_trajectory_rows=len(step_costs),
        malformed_trajectory_rows=malformed,host_timing=host_metrics,
        partial_physics_metrics=dict(mj_step_p50_us=(percentile(step_costs,.5) or 0)/1000. if step_costs else None,
            mj_step_p95_us=(percentile(step_costs,.95) or 0)/1000. if step_costs else None,
            simulated_sec=simulated,physics_only_rtf=simulated/(sum(step_costs)/1e9) if sum(step_costs) else None),
        hardware_connected=False,full_task_end_to_end=False,auto_retry=False,
        timing_definition=dict(physics_only_rtf='sum of actual mj_step simulation-time deltas / wall time inside mj_step only',
            controller='exclusive wall time in original _set_arm_qpos, _command_arm_joint_positions, _apply_velocity_consistent_arm_reference; includes their mj_forward',
            backend_other='original backend wall time outside mj_step, recorder and controller wrappers; includes IK, checks and small phase-event instrumentation',
            serialization='state-to-JSON within backend recording',publication='raw trajectory writes and atomic latest-state writes within backend recording',
            intentional_wait='pacing sleeps plus separately recorded publication barrier/grace waits',
            windows_display_hz_used=False))
    events=list(host_events)
    if (worker/'events.worker.jsonl').exists():
        for line in (worker/'events.worker.jsonl').read_text().splitlines():
            try:events.append(json.loads(line))
            except ValueError:events.append(dict(event='truncated_worker_event',raw=line,monotonic_ns=time.monotonic_ns(),origin='collector'))
    events.sort(key=lambda e:e['monotonic_ns'])
    with (directory/'events.jsonl').open('x') as stream:
        for event in events:stream.write(json.dumps(event,allow_nan=False)+'\n')
    results['events']=reference(directory/'events.jsonl')
    if (worker/'worker_results.json').exists():
        results['worker_results']=json.loads((worker/'worker_results.json').read_text())
        results['measurement_executions_completed']=sum(x['execution_role']=='measurement' for x in executions)
    if (directory/'package/publication.json').exists():results['publication']=json.loads((directory/'package/publication.json').read_text())
    write_new(directory/'results.json',results)
    lines=['# 隔离自动实验结果', '', 'run_id: '+run_id, '状态: '+status,
        '固定计划：一次真实参考采集，随后执行预定测量；不依据失败自动重试。',
        '参考 frames.json 来自本轮 cycle 0 的实际 mj_step；其后测量的完整状态另存原始 trajectory.jsonl。',
        '完整任务状态机/MoveIt/实机抓取验收：未通过本实验进行验证。', '',
        '| 段 | 原结果 | mj_step次数 | p50 μs | p95 μs | physics-only RTF |',
        '|---|---|---:|---:|---:|---:|']
    for execution in executions:
        m=execution['metrics'];p=execution['physics_result']
        lines.append('| %s/%d | %s; lift=%s | %d | %s | %s | %s |'%(execution['execution_role'],execution['cycle'],p.get('failure_code'),p['lift_success'],m['real_mj_step_calls'],m['mj_step_p50_us'],m['mj_step_p95_us'],m['physics_only_rtf']))
    for execution in executions:
        m=execution['metrics'];p=execution['physics_result']
        lines+=['','%s/%d 耗时秒：'%(execution['execution_role'],execution['cycle'])+json.dumps({k:v for k,v in m.items() if k.endswith('_sec')},ensure_ascii=False),
            '原失败原因：'+str(p.get('failure_reason'))]
    lines+=['','原始轨迹：'+str(trajectory),'原始轨迹有效行数：'+str(len(step_costs)),
        '控制器/非物理后端/采样/JSON/发布IO/故意等待分别计量；controller 与 physics-only RTF 定义见 results.json。',
        '宿主打包、原子发布及窗口准备等待：'+json.dumps(host_metrics,ensure_ascii=False),
        '未完成项：'+('等待人工读取本结果决定下一轮；不自动改代码或重新尝试。' if status=='completed' else '本轮未正常完成，不能把缺失结果判为物理失败或成功；保留原始片段，不自动重试。')]
    (directory/'analysis_summary.md').write_text('\n'.join(lines)+'\n')
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('plan','run'),nargs='?',default='plan')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-manifest',type=Path,required=True)
    parser.add_argument('--publication-root',type=Path,required=True)
    parser.add_argument('--publication-pointer',type=Path,required=True)
    parser.add_argument('--source',default='http://192.168.26.129:8766')
    parser.add_argument('--cases',default='0')
    parser.add_argument('--measurements',type=int,default=1)
    parser.add_argument('--timeout-sec',type=float,default=120.)
    parser.add_argument('--display-grace-sec',type=float,default=5.)
    parser.add_argument('--cpu',type=int,default=4)
    parser.add_argument('--pace',action='store_true')
    args=parser.parse_args();cases=parse_cases(args.cases)
    if not 1<=args.measurements<=5 or not 0<args.timeout_sec<=1800 or not 0<=args.display_grace_sec<=30:
        raise ValueError('invalid bounded experiment budget')
    if args.cpu not in os.sched_getaffinity(0):raise ValueError('CPU not available')
    storage,binding=_storage(args.output,'ssd')
    root=args.publication_root.resolve(strict=True)
    confined(args.output,root);confined(args.publication_pointer,root)
    if not args.publication_pointer.parent.is_dir():raise ValueError('publication parent must already exist on the verified root')
    storage.validate(root,expected=binding)
    plan=dict(schema=1,operation=args.operation,cases=cases,reference_executions_per_round=1,
        measurement_executions_per_round=args.measurements,worker_timeout_sec=args.timeout_sec,
        display_grace_sec=args.display_grace_sec,pace=args.pace,cpu=args.cpu,
        source_manifest=reference(args.source_manifest),storage_binding=binding,
        hardware_connected=False,auto_retry=False,production_changes=False,
        publication_root=str(root),publication_pointer=str(args.publication_pointer))
    if args.operation=='plan':print(json.dumps(plan,indent=2));return 0
    # One writer for this pointer. Display readers do not take this lock.
    lock=(args.publication_pointer.parent/'experiment_writer.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    args.output.mkdir();write_new(args.output/'plan.json',plan)
    stopping=False
    def stop_handler(signum,frame):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop_handler);signal.signal(signal.SIGINT,stop_handler)
    summaries=[]
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as executor:
        for index,case in enumerate(cases):
            if stopping:break
            directory=args.output/('round_%02d'%index);directory.mkdir();capture=directory/'physics'
            run_id='mujoco-'+uuid.uuid4().hex;events=[];host_metrics={};began=time.monotonic()
            event_file=(directory/'events.orchestrator.jsonl').open('a',buffering=1)
            def event(name,**fields):
                item=dict(schema=1,run_id=run_id,event=name,monotonic_ns=time.monotonic_ns(),
                    utc_ns=time.time_ns(),origin='orchestrator',**fields)
                events.append(item);event_file.write(json.dumps(item)+'\n')
            event('round_planned',case=case,reference_executions=1,measurement_executions=args.measurements)
            command=['-m','simulation_validation.experiment_capture','--case',str(case),
                '--run-id',run_id,'--measurements',str(args.measurements)]
            if args.pace:command.append('--pace')
            future=executor.submit(run_isolated,capture,args.source_manifest,command,cpus=[args.cpu],timeout_sec=args.timeout_sec)
            published=False;termination=None
            try:
                while not future.done():
                    storage.validate(args.output,expected=binding)
                    if stopping and capture.is_dir() and not (capture/'display_stop.json').exists():
                        write_new(capture/'display_stop.json',dict(run_id=run_id,reason='operator_stop'))
                    if not stopping and not published and (capture/'publication_ready.json').exists():
                        start=time.perf_counter()
                        with (directory/'package.log').open('w') as log:
                            subprocess.run([sys.executable,'-B','-m','simulation_validation.visual_package',
                                '--capture',str(capture),'--output',str(directory/'package'),'--source',args.source],
                                cwd=str(WORKSPACE),stdout=log,stderr=subprocess.STDOUT,check=True,timeout=30.)
                        host_metrics['package_wall_sec']=time.perf_counter()-start
                        start=time.perf_counter();descriptor=publish(args.publication_pointer,capture,directory/'package',root)
                        host_metrics['atomic_publish_wall_sec']=time.perf_counter()-start
                        published=True;event('generation_published',descriptor=descriptor)
                        start=time.monotonic()
                        while time.monotonic()-start<args.display_grace_sec and not stopping and not future.done():time.sleep(.05)
                        host_metrics['intentional_display_grace_sec']=time.monotonic()-start
                        if not stopping and not future.done():
                            write_new(capture/'measurement_release.json',dict(schema=1,run_id=run_id))
                            event('measurement_released')
                    time.sleep(.1)
                isolation=future.result()
            except Exception as exc:
                termination='infrastructure_error';event('orchestrator_error',error_type=type(exc).__name__,message=str(exc))
                if capture.is_dir() and not (capture/'display_stop.json').exists():
                    write_new(capture/'display_stop.json',dict(run_id=run_id,reason='orchestrator_error'))
                try:isolation=future.result()
                except Exception as worker_exc:isolation=dict(passed=False,returncode=None,error=str(worker_exc))
            if stopping:termination='interrupted'
            if (capture/'latest.json').exists():
                latest=json.loads((capture/'latest.json').read_text())
                if latest['run_id']!=run_id:raise ValueError('final state identity changed')
                latest.update(mode='finished_mj_step')
                if termination or not isolation.get('passed'):
                    latest['termination']=termination or ('timeout' if isolation.get('returncode')==124 else 'infrastructure_error')
                atomic_replace_json(capture/'latest.json',latest)
            host_metrics['round_wall_sec']=time.monotonic()-began
            event('round_worker_ended',returncode=isolation.get('returncode'),termination=termination)
            results=collect_round(directory,run_id,case,isolation,events,host_metrics,termination)
            event_file.close();summaries.append(dict(run_id=run_id,status=results['status'],results=reference(directory/'results.json'),summary=reference(directory/'analysis_summary.md')))
            print(json.dumps(summaries[-1]),flush=True)
            if results['status']!='completed':break
    write_new(args.output/'batch_results.json',dict(schema=1,planned_rounds=len(cases),completed_records=summaries,
        bounded=True,auto_retry=False,operator_stopped=stopping,hardware_connected=False))
    storage.validate(args.output,expected=binding);lock.close()
    return 0 if summaries and all(x['status']=='completed' for x in summaries) else 1


if __name__=='__main__':raise SystemExit(main())
