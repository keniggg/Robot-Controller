#!/usr/bin/python3
"""Run isolated candidate files, without modifying the installed tree."""
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

W = Path(__file__).resolve().parents[2]
I = Path(__file__).resolve().parent
E = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write('\n')


def main():
    output, list_file = (Path(value).resolve() for value in sys.argv[1:])
    assert Path('/media/zhuyupei/SanStand').is_mount() and E in output.parents
    assert sys.flags.no_user_site and not sys.flags.optimize
    output.mkdir()
    files = [line.strip() for line in list_file.read_text().splitlines() if line.strip()]
    assert not files, 'this delta run covers the corrected admission file only'
    files.append(str(I/'src/alicia_flexible_grasp_supervisor/tests/test_contact_joint_placement_admission.py'))
    source = W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp'
    overlay = I/'grasp_overlay_r4'
    shutil.copytree(source, overlay, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    helper = W/'.runtime/contact_joint_placement_r18/r2/candidate/alicia_flexible_grasp/grasp/contact_joint_placement.py'
    assert sha(helper) == 'f8a7ce40a8460269eaa5a788f170cdb4b46d621166114e8f23aa7b5d60930c8f'
    shutil.copy2(helper, overlay/helper.name)
    remote_relative = 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
    remote = I/remote_relative
    assert sha(remote) == 'dc4c8f585abc0c43a5de407b35460929461df4afea5ce16b3ce7b2ddd0c95592'
    sources = {str(p): sha(p) for p in overlay.rglob('*') if p.is_file()}
    sources.update({str(remote): sha(remote), str(W/remote_relative): sha(W/remote_relative),
                    files[-1]: sha(Path(files[-1]))})
    for value in files[:-1]:
        sources[str(W/value)] = sha(W/value)
    plugin = output/'plugin'
    plugin.mkdir()
    (plugin/'candidate_case_audit.py').write_text('''import json, os
from pathlib import Path
items=[]
reports=[]
collection=[]
def pytest_collection_finish(session):
    items.extend(item.nodeid for item in session.items)
def pytest_collectreport(report):
    collection.append(dict(nodeid=report.nodeid,outcome=report.outcome))
def pytest_runtest_logreport(report):
    reports.append(dict(nodeid=report.nodeid,when=report.when,outcome=report.outcome,duration=report.duration))
def pytest_sessionfinish(session,exitstatus):
    Path(os.environ['CASE_REPORT']).write_text(json.dumps(dict(items=items,reports=reports,collection=collection,exitstatus=int(exitstatus))))
''')
    def cpu():
        return [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
    before = cpu()
    time.sleep(.5)
    after = cpu()
    delta = [b-a for a, b in zip(before, after)]
    prelaunch = dict(affinity=list(os.sched_getaffinity(0)), load=os.getloadavg(),
        memory=Path('/proc/meminfo').read_text(), cpu_interval_seconds=.5,
        host_busy_fraction=(sum(delta)-delta[3]-delta[4])/sum(delta),
        iowait_fraction=delta[4]/sum(delta), disk_free_bytes=shutil.disk_usage(E).free,
        jobs=2, user_maximum_jobs=8,
        allocation_reason='Two candidate workers reserve resources for the live manual ROS/camera/GUI stack and two independent review computations.')
    save(output/'prelaunch_resources.json', prelaunch)
    save(output/'manifest.json', dict(files=files, sources=sources, helper_source=sha(helper),
        production_modified=False, full_declared_scope=False, sandbox='private network, dev, run, sys and tmp; read-only project with exact candidate binds'))

    def run(index, value):
        worker = output/('worker_%02d' % index)
        worker.mkdir()
        for name in ('tmp', 'ros_home', 'ros_log'):
            (worker/name).mkdir()
        env = os.environ.copy()
        env.update(PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
            PYTHONPYCACHEPREFIX=str(worker/'unused_cache'),
            PYTEST_DISABLE_PLUGIN_AUTOLOAD='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
            ROS_HOME=str(worker/'ros_home'), ROS_LOG_DIR=str(worker/'ros_log'),
            CASE_REPORT=str(worker/'cases.json'))
        env['PYTHONPATH'] = ':'.join((str(plugin), str(W/'src/alicia_flexible_grasp_supervisor/tests'),
                                      env.get('PYTHONPATH', '')))
        command = ['/usr/bin/time', '-v', '-o', str(worker/'resources.txt'),
            '/usr/bin/bwrap', '--die-with-parent', '--unshare-all', '--ro-bind', '/', '/',
            '--proc', '/proc', '--dev', '/dev', '--tmpfs', '/run', '--tmpfs', '/sys', '--tmpfs', '/tmp',
            '--bind', str(worker), str(worker), '--ro-bind', str(overlay), str(source),
            '--ro-bind', str(remote), str(W/remote_relative), '--chdir', str(W),
            sys.executable, '-B', '-m', 'pytest', str(W/value) if not Path(value).is_absolute() else value,
            '-p', 'candidate_case_audit', '--basetemp', str(worker/'tmp'),
            '-o', 'cache_dir='+str(worker/'pytest_cache'), '-q', '--junitxml='+str(worker/'junit.xml')]
        save(worker/'command.json', command)
        start = time.monotonic()
        with (worker/'pytest.log').open('x') as log:
            result = subprocess.run(command, cwd=W, env=env, stdout=log, stderr=subprocess.STDOUT)
        return dict(path=value, output=str(worker), returncode=result.returncode, wall_sec=time.monotonic()-start)

    start = time.monotonic()
    rows = []
    with ThreadPoolExecutor(max_workers=2) as pool:
        for future in as_completed([pool.submit(run, i, value) for i, value in enumerate(files)]):
            row = future.result()
            rows.append(row)
            print(json.dumps(row), flush=True)
    changed = [value for value, digest in sources.items() if sha(Path(value)) != digest]
    items, phase_reports, bad = [], [], []
    for row in rows:
        report = Path(row['output'])/'cases.json'
        if not report.exists():
            bad.append(row)
            continue
        data = json.loads(report.read_bytes())
        items.extend(data['items'])
        phase_reports.extend(data['reports'])
        if row['returncode'] or data['exitstatus'] or any(r['outcome'] == 'failed' for r in data['collection']):
            bad.append(row)
    passed = (not changed and not bad and len(items) == len(set(items)) and
              len([r for r in phase_reports if r['when'] == 'call' and r['outcome'] == 'passed']) == len(items) and
              all(r['outcome'] == 'passed' for r in phase_reports))
    result = dict(passed=passed, tests=len(items), files=rows, expected_case_ids=items,
        reports=phase_reports, bad_files=bad, changed_sources=changed, wall_sec=time.monotonic()-start,
        installed=False, full_declared_scope=False, physical_execution=False)
    save(output/'result.json', result)
    print(json.dumps({key: result[key] for key in ('passed', 'tests', 'wall_sec', 'bad_files', 'changed_sources')}), flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
