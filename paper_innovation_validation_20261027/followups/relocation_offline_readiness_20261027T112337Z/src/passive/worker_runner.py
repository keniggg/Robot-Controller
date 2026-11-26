"""Guarded post-relocation unittest worker; output and caches stay local."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import resource
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE/'tests')]
sys.dont_write_bytecode=True
sys.excepthook=sys.__excepthook__  # Do not invoke Ubuntu apport or other external exception hooks.


def main():
    p=argparse.ArgumentParser();p.add_argument('--test',required=True);p.add_argument('--output',required=True)
    args=p.parse_args()
    from research_paths import checked_output,layout,run_root
    permitted=run_root();candidate=Path(args.output)
    if not candidate.is_absolute():candidate=permitted/candidate
    candidate=candidate.resolve()
    try:candidate.relative_to(permitted);guard_root=candidate
    except ValueError:guard_root=permitted
    from offline_guard import install,audit_state
    blocked=install(guard_root)
    root=checked_output(args.output)
    if Path(args.test).name!=args.test or not args.test.startswith('test_') or not args.test.endswith('.py'):
        raise ValueError('single explicit test filename required')
    root.mkdir()
    for name in ('tmp','cache','mplconfig','home_cache'):(root/name).mkdir()
    os.environ.update(RGBD_WORKER_ROOT=str(root),TMPDIR=str(root/'tmp'),TMP=str(root/'tmp'),TEMP=str(root/'tmp'),
        XDG_CACHE_HOME=str(root/'cache'),MPLCONFIGDIR=str(root/'mplconfig'),NUMBA_CACHE_DIR=str(root/'cache/numba'),
        PYTHONPYCACHEPREFIX=str(root/'cache/pycache'),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',DISPLAY='')
    import tempfile
    import unittest
    tempfile.tempdir=str(root/'tmp')
    started=time.monotonic();cpu=time.process_time()
    suite=unittest.TestLoader().discover(str(HERE/'tests'),pattern=args.test,top_level_dir=str(HERE/'tests'))
    ids=[]
    def collect(item):
        if isinstance(item,unittest.TestSuite):
            for x in item:collect(x)
        else:ids.append(item.id())
    collect(suite)
    with (root/'unittest.log').open('x',encoding='utf-8') as f:result=unittest.TextTestRunner(stream=f,verbosity=2).run(suite)
    modules={name:str(Path(module.__file__).resolve()) for name,module in list(sys.modules.items())
        if getattr(module,'__file__',None) and (name in ('research_paths','frozen_helpers','frames','recorder','passive_runtime','offline_guard')
        or name.startswith('alicia_flexible_grasp.vision.'))}
    forbidden=[n for n in sys.modules if n.split('.')[0] in ('rospy','roslaunch','pyrealsense2','torch','tensorflow','onnxruntime')]
    status=dict(test_file=args.test,case_ids=ids,tests_run=result.testsRun,passed=result.wasSuccessful() and not forbidden,
        failures=[(t.id(),s) for t,s in result.failures],errors=[(t.id(),s) for t,s in result.errors],skipped=[(t.id(),s) for t,s in result.skipped],
        cwd=os.getcwd(),code_root=str(HERE),output_root=str(root),module_origins=modules,
        process_cpu_sec=time.process_time()-cpu,wall_elapsed_sec=time.monotonic()-started,
        maximum_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        guard_blocked_actions=blocked,prohibited_modules_loaded=forbidden,
        bytecode_disabled=sys.dont_write_bytecode,cache_environment={k:os.environ[k] for k in ('TMPDIR','XDG_CACHE_HOME','MPLCONFIGDIR','NUMBA_CACHE_DIR','PYTHONPYCACHEPREFIX')},
        code_sha256={str(x.relative_to(HERE)):hashlib.sha256(x.read_bytes()).hexdigest() for x in HERE.rglob('*.py')},
        source_kind='synthetic_fixture_or_legacy_saved_offline',actual_capture_performed=False,physical_accuracy_verified=False,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (root/'result.json').write_text(json.dumps(status,ensure_ascii=False,indent=2)+'\n')
    (root/'actual_python_io.json').write_text(json.dumps(audit_state(),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:status[k] for k in ('test_file','tests_run','passed','wall_elapsed_sec')},ensure_ascii=False))
    return 0 if status['passed'] and status['tests_run']>0 else 1


if __name__=='__main__':
    try:code=main()
    except (ValueError,OSError) as exc:
        print('NOT_RUN_OFFLINE_BOUNDARY: '+str(exc),file=sys.stderr);code=78
    raise SystemExit(code)
