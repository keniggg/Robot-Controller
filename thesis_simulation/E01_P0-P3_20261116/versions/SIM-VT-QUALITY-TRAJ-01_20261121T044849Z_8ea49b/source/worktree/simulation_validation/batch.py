"""Plan by default; explicit run starts at most eight isolated replay workers."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import threading
import time

from .catalog import load_catalog
from .evidence import reference, write_new
from .isolation import _storage, run_isolated


def resources():
    memory={line.split(':')[0]:int(line.split()[1])*1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith(('MemTotal:','MemAvailable:'))}
    return dict(at_ns=time.time_ns(), affinity=sorted(os.sched_getaffinity(0)), memory=memory,
        loadavg=Path('/proc/loadavg').read_text().strip(), cpu_stat=Path('/proc/stat').read_text().splitlines()[0],
        pressure={name:(Path('/proc/pressure')/name).read_text().strip() for name in ('cpu','memory','io')},
        cpu_quota_us=(Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us').read_text().strip()
            if Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us').exists() else None))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',nargs='?',choices=['plan','run'],default='plan')
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--source-manifest',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--jobs',type=int,default=8)
    parser.add_argument('--timeout-sec',type=float,default=600)
    parser.add_argument('--check',choices=('components','action-transcript'),default='components')
    parser.add_argument('--recorded-batch',type=Path)
    args=parser.parse_args()
    if args.check=='action-transcript' and args.recorded_batch is None:
        raise ValueError('action transcript requires the prior bound extraction batch')
    cases=load_catalog(args.catalog)['cases']
    before=resources()
    affinity=before['affinity']
    # Leave the first four visible CPUs outside offline worker affinity when
    # possible. Each worker is single-threaded in the isolation environment.
    worker_cpus=affinity[4:] if len(affinity)>4 else affinity[-1:]
    requested=min(8,args.jobs,len(cases),len(worker_cpus))
    memory_jobs=max(1,int((before['memory']['MemAvailable']-3*1024**3)//(700*1024**2)))
    jobs=min(requested,memory_jobs)
    if args.jobs<1 or requested<1:
        raise ValueError('worker count must be positive')
    if before['cpu_quota_us'] not in (None,'-1'):
        # This host's quota needs an explicit budget calculation before launch.
        raise ValueError('finite cgroup CPU quota requires explicit resource budget')
    storage,binding=_storage(args.output,'ssd')
    stat=os.statvfs(args.output.parent)
    if stat.f_bavail*stat.f_frsize<5*1024**3:
        raise ValueError('less than 5 GiB available on selected recording disk')
    plan=dict(schema=1,operation=args.operation,catalog=reference(args.catalog),
        source_manifest=reference(args.source_manifest),jobs=jobs,requested_jobs=args.jobs,
        worker_cpus=worker_cpus[:jobs],resource_before=before,storage_binding=binding,
        case_ids=[c['id'] for c in cases],hardware_access=False,
        check=args.check,recorded_batch=str(args.recorded_batch) if args.recorded_batch else None,
        subprocess_workers_not_subagents=True)
    if args.operation=='plan':
        print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    args.output.mkdir()
    write_new(args.output/'plan.json',plan)
    stop=threading.Event();samples=[]
    def sample():
        while not stop.wait(1): samples.append(resources())
    sampler=threading.Thread(target=sample,daemon=True);sampler.start()
    started=time.monotonic();results=[]
    # Largest recorded inputs first reduces the long serial tail.
    ordered=sorted(cases,key=lambda c:c['bag_ref']['size_bytes'],reverse=True)
    locks={cpu:threading.Lock() for cpu in worker_cpus[:jobs]}
    def worker(index,case):
        cpu=worker_cpus[index%jobs]
        with locks[cpu]:
            try:
                module=('simulation_validation.replay' if args.check=='components'
                        else 'simulation_validation.action_transcript')
                command=['-m',module,'--catalog',str(args.catalog),'--case',case['id']]
                if args.check=='action-transcript':
                    command += ['--recorded-batch',str(args.recorded_batch)]
                isolation=run_isolated(args.output/case['id'],args.source_manifest,
                    command,
                    cpus=[cpu],timeout_sec=args.timeout_sec)
                result_path=args.output/case['id']/'case_result.json'
                case_result=json.loads(result_path.read_text()) if result_path.exists() else None
                return dict(case_id=case['id'],isolation_passed=isolation['passed'],
                    replay_passed=bool(case_result and case_result['replay_acceptance_passed']),
                    output=str(args.output/case['id']),wall_sec=isolation['wall_sec'])
            except BaseException as exc:
                return dict(case_id=case['id'],isolation_passed=False,replay_passed=False,error=repr(exc))
    try:
        with ThreadPoolExecutor(max_workers=jobs) as executor:
            pending=[executor.submit(worker,index,case) for index,case in enumerate(ordered)]
            for future in as_completed(pending):
                result=future.result();results.append(result)
                print(json.dumps(result,ensure_ascii=False),flush=True)
    finally:
        stop.set();sampler.join()
    actual_ids=[r['case_id'] for r in results]
    exact_set=sorted(actual_ids)==sorted(plan['case_ids']) and len(actual_ids)==len(set(actual_ids))
    result=dict(schema=1,results=sorted(results,key=lambda r:r['case_id']),
        wall_sec=time.monotonic()-started,exact_case_set=exact_set,
        recorded_input_acceptance_passed=exact_set and all(r['isolation_passed'] and r['replay_passed'] for r in results),
        full_task_end_to_end_passed=False,mujoco_mj_step_executed=False,
        actual_grasp_success=False,resource_after=resources())
    write_new(args.output/'resource_samples.json',samples)
    write_new(args.output/'result.json',result)
    storage.validate(args.output,expected=binding)
    print(json.dumps(dict(finished=True,passed=result['recorded_input_acceptance_passed'],
        cases=len(results),wall_sec=result['wall_sec']),ensure_ascii=False))
    return 0 if result['recorded_input_acceptance_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
