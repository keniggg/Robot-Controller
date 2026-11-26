"""One isolated test file per worker, with a persisted exact unittest case list."""
import argparse
import datetime
import json
import os
from pathlib import Path
import resource
import sys
import time
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE/'tests')]
sys.dont_write_bytecode = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--test', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.output.resolve()
    if not os.path.ismount('/media/zhuyupei/SanStand'):
        raise SystemExit('SanStand unavailable, no fallback')
    root.mkdir(exist_ok=False)
    os.environ.update(RGBD_WORKER_ROOT=str(root), TMPDIR=str(root), OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    from offline_guard import install
    blocked = install(root)
    before = time.monotonic(); cpu = time.process_time()
    loader = unittest.TestLoader()
    suite = loader.discover(str(HERE/'tests'), pattern=args.test, top_level_dir=str(HERE/'tests'))
    ids = []
    def collect(item):
        if isinstance(item, unittest.TestSuite):
            for sub in item: collect(sub)
        else: ids.append(item.id())
    collect(suite)
    with (root/'unittest.log').open('x', encoding='utf-8') as log:
        result = unittest.TextTestRunner(stream=log, verbosity=2).run(suite)
    status = dict(test_file=args.test, case_ids=ids, tests_run=result.testsRun,
        failures=[(t.id(), s) for t, s in result.failures], errors=[(t.id(), s) for t, s in result.errors],
        skipped=[(t.id(), s) for t, s in result.skipped], passed=result.wasSuccessful(),
        process_cpu_sec=time.process_time()-cpu, wall_elapsed_sec=time.monotonic()-before,
        maximum_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        process_status_memory={k: v.strip() for k, v in (line.split(':', 1) for line in Path('/proc/self/status').read_text().splitlines() if ':' in line)
                               if k in ('VmHWM', 'VmRSS')},
        guard_blocked_actions=blocked, prohibited_modules_loaded=[n for n in sys.modules if n.split('.')[0] in ('rospy','roslaunch','pyrealsense2','torch','tensorflow')],
        physical_accuracy_verified=False, actual_capture_performed=False, complete_repo_regression=False,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (root/'result.json').write_text(json.dumps(status, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: status[k] for k in ('test_file','tests_run','passed','wall_elapsed_sec','process_cpu_sec')},ensure_ascii=False))
    return 0 if result.wasSuccessful() and result.testsRun > 0 and not status['prohibited_modules_loaded'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
