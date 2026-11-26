#!/usr/bin/env python3
"""Run eight relevant test files in isolated processes, with SSD receipts."""
import concurrent.futures
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

import psutil
from experiment_storage import select

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT/'src/alicia_flexible_grasp_supervisor'
FILES = ['test_tactile_calibration_session.py', 'test_tactile_calibration_widget.py',
         'test_tactile_calibration_node.py', 'test_tactile_dual_slave.py',
         'test_tactile_slip_detector.py', 'test_tactile_launch_sdk_path.py',
         'test_gui_ros_lifecycle.py', 'test_gui_layout_contract.py']


def main():
    selected = select('ssd')
    binding = selected.validate()
    run = selected.maintenance_root/('tactile_calibration_validation_'+time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())+'_'+uuid.uuid4().hex[:6])
    run.mkdir()
    cpu = psutil.cpu_percent(interval=0.5)
    memory = psutil.virtual_memory()
    workers = min(8, len(os.sched_getaffinity(0)), len(FILES))
    if cpu > 70 or memory.available < 4*1024**3:
        workers = min(workers, 2)
    started = time.monotonic()
    def test(name):
        selected.validate(run, expected=binding)
        worker = run/Path(name).stem
        worker.mkdir()
        env = dict(os.environ, QT_QPA_PLATFORM='offscreen', PYTHONDONTWRITEBYTECODE='1',
                   PYTEST_DISABLE_PLUGIN_AUTOLOAD='1', ROS_LOG_DIR=str(worker/'ros_log'),
                   TMPDIR=str(worker), OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        paths = [PACKAGE, PACKAGE/'src', ROOT/'devel/lib/python3/dist-packages',
                 ROOT.parents[1]/'devel/lib/python3/dist-packages', '/opt/ros/noetic/lib/python3/dist-packages']
        env['PYTHONPATH'] = ':'.join(map(str, paths))+':'+env.get('PYTHONPATH', '')
        tick = time.monotonic()
        with (worker/'pytest.log').open('w') as log:
            result = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider',
                         '--basetemp='+str(worker/'tmp'), '--junitxml='+str(worker/'junit.xml'), str(PACKAGE/'tests'/name)],
                         cwd=str(ROOT), env=env, stdout=log, stderr=subprocess.STDOUT, timeout=90)
        return dict(file=name, returncode=result.returncode, elapsed_sec=time.monotonic()-tick)
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(test, FILES))
    assert sorted(r['file'] for r in results) == sorted(FILES) and len(set(FILES)) == len(FILES)
    report = dict(workers=workers, cpu_percent_before=cpu, available_bytes_before=memory.available,
                  elapsed_sec=time.monotonic()-started, results=results, storage=binding)
    (run/'result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(dict(directory=str(run), **report), indent=2), flush=True)
    return int(any(r['returncode'] for r in results))


if __name__ == '__main__':
    sys.exit(main())
