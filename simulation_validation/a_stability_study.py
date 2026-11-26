"""One frozen eight-case factorial comparison. No automatic tuning or retries."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
import uuid

from .a_model_semantics import PROFILES
from .evidence import reference, write_new
from .isolation import run_isolated, _storage


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=['plan','run'],default='plan',nargs='?')
    for name in ('output','source-manifest','static-scene','static-zip'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--workers',type=int,choices=range(1,9),default=8)
    args=p.parse_args()
    storage,binding=_storage(args.output,'ssd')
    plan=dict(schema=1,profiles=list(PROFILES),workers=args.workers,max_cases=8,
        per_case_sim_sec=4.,per_case_wall_limit_sec=30.,opening_m=.045,
        initialization_change='45mm commanded opening for all contrasts; 5mm actuation reserve below unchanged 50mm physical limit',
        source_manifest=reference(args.source_manifest),storage_binding=binding,
        factor_changes=['restore original URDF mimic','restore original SRDF base/Link1 adjacency','Euler versus implicitfast numerical integration'],
        fixed_physical_values=['mass','inertia','friction','gravity','timestep','CAD','joint/effort ranges','50mm maximum'],
        max_physical_trials=8,automatic_retry=False,grasp_success_evaluation=False,
        output=str(args.output),hardware_connected=False,publication=False,
        documentation=['https://mujoco.readthedocs.io/en/3.2.3/computation/index.html#collision-detection',
                       'https://mujoco.readthedocs.io/en/3.2.3/computation/index.html#numerical-integration'])
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    args.output.mkdir();write_new(args.output/'plan.json',plan)
    start=time.monotonic()
    def trial(item):
        index,profile=item
        path=args.output/profile
        run_id='mujoco-'+uuid.uuid4().hex
        argv=['-m','simulation_validation.a_physics_worker','--static-scene',str(args.static_scene),
              '--static-zip',str(args.static_zip),'--run-id',run_id,'--profile',profile,
              '--opening-m','.045','--round-sim-sec','4','--max-wall-sec','30',
              '--headless','--qualify-stability']
        isolated=run_isolated(path,args.source_manifest,argv,cpus=[4+index%8],timeout_sec=40.)
        result_path=path/'worker_results.json'
        value=json.loads(result_path.read_text()) if result_path.exists() else {}
        return dict(profile=profile,run_id=run_id,isolation_passed=isolated['passed'],
                    worker_result=reference(result_path) if value else None,
                    result=value,elapsed_wall_sec=isolated['wall_sec'])
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        results=list(pool.map(trial,enumerate(PROFILES)))
    storage.validate(args.output,expected=binding)
    result=dict(schema=1,cases=results,wall_sec=time.monotonic()-start,
                physical_trials=len(results),hardware_connected=False,success=None,
                qualified_profiles=[r['profile'] for r in results if r['isolation_passed'] and r['result'].get('stability_qualified')])
    write_new(args.output/'results.json',result)
    print(json.dumps(dict(qualified_profiles=result['qualified_profiles'],wall_sec=result['wall_sec'],results=str(args.output/'results.json'))))
    return 0 if all(r['isolation_passed'] for r in results) else 1


if __name__=='__main__':raise SystemExit(main())
