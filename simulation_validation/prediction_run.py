"""One bounded isolated prediction with existing atomic read-only publication.

Default: print the launch plan. Explicit run: no retries or parameter search.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from .evidence import reference,write_new
from .isolation import WORKSPACE,_storage,run_isolated
from .publication import publish


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=['plan','run'],nargs='?',default='plan')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-manifest',type=Path,required=True)
    parser.add_argument('--source-launch',type=Path,required=True)
    args=parser.parse_args()
    storage,binding=_storage(args.output,'ssd')
    argv=json.loads(args.source_launch.read_bytes())['argv']
    entries = ('simulation_validation.a_twin_evaluator',
               'simulation_validation.contact_force_diagnostic',
               'simulation_validation.post_lift_hold_diagnostic',
               'simulation_validation.closure_only_diagnostic')
    if (len(argv)<3 or argv[0]!='-m' or argv[1] not in entries
            or argv[2]!='diagnostic' or '--display-run-id' in argv):
        raise ValueError('one existing frozen diagnostic entry required')
    run_id='mujoco-'+uuid.uuid4().hex
    argv=[*argv,'--display-run-id',run_id]
    plan=dict(schema=1,kind='one_request_derived_prediction_with_display',run_id=run_id,
        source_manifest=reference(args.source_manifest),source_launch=reference(args.source_launch),
        argv=argv,hardware_connected=False,production_modified=False,maximum_runs=1,
        automatic_retry=False,outer_wall_budget_sec=90,storage_binding=binding)
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False));return
    args.output.mkdir();storage.validate(args.output,expected=binding)
    write_new(args.output/'configuration_criteria.json',plan)
    events=(args.output/'events.jsonl').open('x',buffering=1)
    def event(name,**fields):
        events.write(json.dumps(dict(run_id=run_id,event=name,utc_ns=time.time_ns(),
            monotonic_ns=time.monotonic_ns(),**fields),ensure_ascii=False)+'\n')
    stopping=False
    def stop(_signum,_frame):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    physics=args.output/'physics';capture=physics/'diagnostic';published=None;error=None
    pubroot=storage.base/'maintenance'
    pointer=pubroot/'simulation_automation_20261104_r1/serving/current.json'
    event('started',scope='original request prediction, no autonomous task')
    started=time.monotonic()
    with ThreadPoolExecutor(max_workers=1) as executor:
        job=executor.submit(run_isolated,physics,args.source_manifest,argv,
            cpus=[4,5,6,7],timeout_sec=90)
        while not job.done():
            try:
                storage.validate(args.output,expected=binding)
                if stopping or time.monotonic()-started>=80.:
                    if physics.exists() and not (physics/'display_stop.json').exists():
                        write_new(physics/'display_stop.json',dict(reason='operator_stop' if stopping else 'outer_wall_budget'))
                        event('stop_requested')
                if published is None and (capture/'publication_ready.json').exists():
                    tick=time.monotonic()
                    with (args.output/'package.log').open('x') as log:
                        subprocess.run([sys.executable,'-B','-m','simulation_validation.visual_package',
                            '--capture',str(capture),'--output',str(args.output/'package'),
                            '--source','http://192.168.26.129:8766'],cwd=WORKSPACE,
                            stdout=log,stderr=subprocess.STDOUT,check=True,timeout=15.)
                    published=publish(pointer,capture,args.output/'package',pubroot)
                    event('published',publication=published,package_and_publish_wall_sec=time.monotonic()-tick)
            except Exception as exc:
                if error is None:event('supervisor_error',error=str(exc));error=str(exc)
                stopping=True
            time.sleep(.1)
        isolation=job.result()
    result=capture/'result.json'
    report=json.loads(result.read_bytes()) if result.exists() else None
    terminal_annotation=None
    if report is not None and (capture/'latest.json').exists():
        from .prediction_terminal import annotate
        terminal_annotation=annotate(capture)
    summary=dict(schema=1,run_id=run_id,isolation=isolation,publication=published,error=error,
        result=reference(result) if result.exists() else None,
        first_failure=report.get('first_failure') if report else None,
        prediction_steps=report.get('prediction_mj_step_calls') if report else None,
        terminal_annotation=terminal_annotation,
        full_task_success=None,hardware_connected=False,auto_retry=False)
    write_new(args.output/'results.json',summary)
    event('finished',first_failure=summary['first_failure']);events.close()
    print(json.dumps(summary,ensure_ascii=False))


if __name__=='__main__':main()
