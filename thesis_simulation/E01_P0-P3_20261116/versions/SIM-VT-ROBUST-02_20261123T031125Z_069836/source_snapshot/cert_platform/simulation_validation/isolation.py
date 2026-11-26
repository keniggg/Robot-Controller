"""No-fallback kernel isolation for explicitly requested offline runs.

The default CLI prints a plan. No ROS client or production module is imported
by this host-side launcher. Only a new, verified experiment directory is writable.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[1]


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _storage(output, backend):
    sys.path.insert(0, str(WORKSPACE / 'tools'))
    from experiment_storage import select
    storage = select(backend)
    output = Path(output).absolute()
    if output.exists() or output.resolve() != output or storage.base not in output.parents:
        raise ValueError('output must be a new canonical directory on the selected experiment disk')
    return storage, storage.validate(output.parent)


def describe(output, manifest, argv, *, backend='ssd', cpus=None, timeout_sec=300,
             display_until_stopped=False):
    output, manifest = Path(output).absolute(), Path(manifest).resolve(strict=True)
    storage, binding = _storage(output, backend)
    if not Path('/usr/bin/bwrap').is_file():
        raise RuntimeError('bwrap unavailable; no unsandboxed fallback')
    cpus = list(cpus if cpus is not None else sorted(os.sched_getaffinity(0)))
    if not cpus or not set(cpus) <= os.sched_getaffinity(0):
        raise ValueError('invalid CPU affinity')
    if not 0 < timeout_sec <= 1800 or not argv:
        raise ValueError('explicit bounded command required')
    if display_until_stopped and (argv[:2]!=['-m','simulation_validation.visual_capture']
            or '--until-stopped' not in argv or '--pace' not in argv):
        raise ValueError('renewable lifetime is restricted to the paced display producer')
    # Only Python scripts/modules through our bootstrap, never shell commands.
    if argv[0] not in ('-m', '-c') and not Path(argv[0]).is_file():
        raise ValueError('expected Python script, -m module, or -c expression')
    command = ['/usr/bin/bwrap', '--die-with-parent', '--new-session',
        '--unshare-all', '--cap-drop', 'ALL', '--ro-bind', '/', '/',
        '--dev', '/dev', '--proc', '/proc', '--bind', str(output), str(output),
        '--tmpfs', '/tmp', '--tmpfs', '/var/tmp',
        # A second name for the SAME verified output inode, not another
        # writable storage tree. Original audit writers explicitly support
        # offline output paths; host volume validation remains authoritative.
        '--dir', '/tmp/simulation_output', '--bind', str(output), '/tmp/simulation_output',
        '--ro-bind', str(output / 'empty'), '/run',
        '--ro-bind', str(output / 'empty'), '/sys',
        '--chdir', str(WORKSPACE), '/usr/bin/taskset', '-c', ','.join(map(str, cpus)),
        '/usr/bin/nice', '-n', '10', '/usr/bin/time', '-v', '-o', str(output / 'resources.txt'),
        '/usr/bin/python3', '-B', '-s', str(WORKSPACE / 'simulation_validation/child_bootstrap.py'),
        *argv]
    return dict(schema=1, kind='simulation_validation_isolation_plan', command=command,
        output=str(output), manifest=str(manifest), manifest_sha256=_sha(manifest),
        storage_binding=binding, backend=backend, cpus=cpus, timeout_sec=timeout_sec,
        host_net_namespace=os.readlink('/proc/self/ns/net'),
        host_mount_namespace=os.readlink('/proc/self/ns/mnt'),
        host_pid_namespace=os.readlink('/proc/self/ns/pid'),
        hardware_access=False, production_writable=False, network_permitted=False,
        output_alias='/tmp/simulation_output',output_alias_scope='same verified SSD output subtree, no fallback',
        display_until_stopped=bool(display_until_stopped))


def _wait_display(child, output, timeout_sec, storage, binding):
    """Renew the display-only watchdog on actual producer progress, never HTTP."""
    deadline=time.monotonic()+timeout_sec
    last_sequence=-1;last_producer_ns=-1;run_id=None;stop_deadline=None
    next_storage_check=time.monotonic()+10.
    while True:
        try:return child.wait(timeout=.5)
        except subprocess.TimeoutExpired:pass
        now=time.monotonic()
        if now>=next_storage_check:
            storage.validate(output,expected=binding);next_storage_check=now+10.
        if (output/'display_stop.json').exists() and stop_deadline is None:
            stop_deadline=now+15.
        path=output/'latest.json'
        if path.is_file():
            state=json.loads(path.read_bytes())
            if run_id is None:run_id=state['run_id']
            if state['run_id']!=run_id:raise RuntimeError('display producer identity changed')
            if state['sequence']>last_sequence and state['producer_monotonic_ns']>last_producer_ns:
                last_sequence=state['sequence'];last_producer_ns=state['producer_monotonic_ns']
                deadline=now+timeout_sec
        if now>deadline or (stop_deadline is not None and now>stop_deadline):
            raise subprocess.TimeoutExpired(child.args,timeout_sec)


def run_isolated(output, manifest, argv, **kwargs):
    plan = describe(output, manifest, argv, **kwargs)
    output, manifest = Path(plan['output']), Path(plan['manifest'])
    storage, binding = _storage(output, plan['backend'])
    source = json.loads(manifest.read_bytes())
    for path, digest in source['canonical_source_sha256'].items():
        if _sha(path) != digest:
            raise RuntimeError('frozen source changed: ' + path)
    output.mkdir()
    (output/'storage_alias.json').write_text(json.dumps(dict(schema=1,
        isolated_path='/tmp/simulation_output',host_path=str(output),
        physical_storage_binding=binding,device=output.stat().st_dev,inode=output.stat().st_ino,
        same_physical_output=True,copy_or_fallback=False),ensure_ascii=False,indent=2)+'\n')
    for name in ('bootstrap', 'empty', 'ros', 'cache', 'pycache'):
        (output / name).mkdir()
    bootstrap = {}
    for original, destination in (
            ('.runtime/integrated_offline_guard.py', 'sitecustomize.py'),
            ('.runtime/integrated_import_audit.py', 'handoff_import_audit.py')):
        target = output / 'bootstrap' / destination
        target.write_bytes((WORKSPACE / original).read_bytes())
        bootstrap[str(target)] = _sha(target)
    (output / 'bootstrap_manifest.json').write_text(json.dumps(bootstrap, indent=2) + '\n')
    (output / 'command.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2) + '\n')
    # Build a small allowlist, never inherit ROS, proxies, credentials or display.
    env = dict(PATH='/usr/bin:/bin', LANG='C.UTF-8', LC_ALL='C.UTF-8',
        PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1',
        PYTHONPYCACHEPREFIX=str(output / 'pycache'),
        PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',
        OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', NUMEXPR_NUM_THREADS='1',
        LD_LIBRARY_PATH='/opt/ros/noetic/lib:/opt/ros/noetic/lib/x86_64-linux-gnu',
        ROS_MASTER_URI='http://127.0.0.1:1', ROS_LOG_DIR=str(output / 'ros'), ROS_HOME='/tmp/ros_home',
        ROS_PACKAGE_PATH=str(WORKSPACE / 'src') + ':/opt/ros/noetic/share',
        TMPDIR='/tmp', XDG_CACHE_HOME=str(output / 'cache'),
        OFFLINE_BOUNDARY_LOG=str(output / 'boundary.jsonl'),
        OFFLINE_SANDBOX_LOG=str(output / 'sandbox.jsonl'),
        OFFLINE_FIXTURE_NETWORK_LOG=str(output / 'fixture_network.jsonl'),
        OFFLINE_ALLOW_OWN_LOOPBACK='0', INTEGRATED_SANDBOX='1',
        INTEGRATED_HOST_NET_NS=plan['host_net_namespace'],
        INTEGRATED_WORKSPACE_ROOT=str(WORKSPACE),
        # Audit both the local overlay and its read-only, canonical archive dependencies.
        INTEGRATED_PROJECT_ROOT=str(WORKSPACE.parents[2]),
        INTEGRATED_EXPERIMENT_ROOT=str(storage.base),
        INTEGRATED_EXPERIMENT_ROOTS=json.dumps([str(storage.base)]),
        INTEGRATED_WORKER_DIR=str(output), INTEGRATED_GENERATED_ROOTS=json.dumps(['/tmp', '/var/tmp']),
        INTEGRATED_SOURCE_MANIFEST=str(manifest),
        INTEGRATED_BOOTSTRAP_MANIFEST=str(output / 'bootstrap_manifest.json'),
        SIMULATION_VALIDATION_OUTPUT=str(output),SIMULATION_VALIDATION_OUTPUT_ALIAS='/tmp/simulation_output')
    env['SIMULATION_EXPERIMENT_CPU_BUDGET']=json.dumps(plan['cpus'])
    env['PYTHONPATH'] = ':'.join(map(str, (output / 'bootstrap', WORKSPACE,
        WORKSPACE / 'src/alicia_grasp_modes/src',
        WORKSPACE / 'src/alicia_flexible_grasp_supervisor/src', WORKSPACE / 'tools',
        WORKSPACE / 'devel/lib/python3/dist-packages', Path('/opt/ros/noetic/lib/python3/dist-packages'))))
    started = time.monotonic()
    with (output / 'stdout.log').open('w') as log:
        child = subprocess.Popen(plan['command'], env=env, cwd=WORKSPACE, stdout=log,
                                 stderr=subprocess.STDOUT, close_fds=True, start_new_session=True)
        try:
            code = (_wait_display(child,output,plan['timeout_sec'],storage,binding)
                    if plan['display_until_stopped'] else child.wait(timeout=plan['timeout_sec']))
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()
            code = 124
        except BaseException:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGKILL);child.wait()
            raise
    changed = [path for path, digest in source['canonical_source_sha256'].items() if _sha(path) != digest]
    audits = [json.loads(p.read_bytes()) for p in sorted(output.glob('imports.*.json'))]
    boundary = (output / 'boundary.jsonl').read_text().splitlines() if (output / 'boundary.jsonl').exists() else []
    result = dict(schema=1, returncode=code, wall_sec=time.monotonic() - started,
        source_changed=changed, source_manifest_sha256=_sha(manifest),
        imported_source_audits=len(audits), import_violations=[v for a in audits for v in a['violations']],
        boundary_attempts=[json.loads(line) for line in boundary],
        sandbox=json.loads((output / 'sandbox.jsonl').read_text().splitlines()[0])
            if (output / 'sandbox.jsonl').exists() else None,
        seccomp=json.loads((output / 'seccomp.json').read_bytes()) if (output / 'seccomp.json').exists() else None)
    result['passed'] = bool(code == 0 and not changed and audits
        and all(a['complete'] for a in audits) and not result['import_violations']
        and not boundary and result['sandbox'] and result['seccomp'])
    (output / 'isolation_result.json').write_text(json.dumps(result, indent=2) + '\n')
    storage.validate(output, expected=binding)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['plan', 'run'], nargs='?', default='plan')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--source-manifest', type=Path, required=True)
    parser.add_argument('--storage-backend', choices=['ssd', 'sanstand'], default='ssd')
    parser.add_argument('--cpus', default='4,5,6,7,8,9,10,11')
    parser.add_argument('--timeout-sec', type=float, default=300.)
    args, command = parser.parse_known_args()
    if command[:1] == ['--']:
        command = command[1:]
    options = dict(backend=args.storage_backend, cpus=[int(x) for x in args.cpus.split(',')],
                   timeout_sec=args.timeout_sec)
    value = (describe if args.operation == 'plan' else run_isolated)(
        args.output, args.source_manifest, command, **options)
    print(json.dumps(value, ensure_ascii=False, indent=2))
    return 0 if args.operation == 'plan' or value['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

