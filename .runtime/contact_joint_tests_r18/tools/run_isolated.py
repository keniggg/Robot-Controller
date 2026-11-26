"""Run this independent new file in the native offline boundary, one CPU.

No source copying or project writes occur in the sandbox. Each run retains its
own unmodified inventory, log, inputs and import hashes, including failures.
"""
import ast
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
E = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
HERE = Path(__file__).resolve().parents[1]
output, baseline, candidate = map(Path, sys.argv[1:4])
arguments = sys.argv[4:]
assert E.is_dir() and Path('/media/zhuyupei/SanStand').is_mount()
output.mkdir(parents=True, exist_ok=False)
for name in ('bootstrap', 'tmp', 'empty', 'cache', 'pycache', 'ros', 'ros_home'):
    (output / name).mkdir()
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
def write(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False)+'\n')

old = json.loads(baseline.read_bytes())
sources = {str(Path(name).resolve()): sha(Path(name))
           for name in old['canonical_source_sha256'] if Path(name).is_file()}
for path in list(HERE.rglob('*.py')) + list((HERE/'fixtures').glob('*')) + [candidate]:
    sources[str(path.resolve())] = sha(path)
source_manifest = output / 'manifest.json'
write(source_manifest, dict(canonical_source_sha256=sources,
    candidate=dict(path=str(candidate), sha256=sha(candidate)),
    test=dict(path=str(HERE/'test_contact_joint_placement.py'), sha256=sha(HERE/'test_contact_joint_placement.py')),
    fixture=dict(path=str(HERE/'fixtures/contact_joint_terminal_20261027.json'),
                 sha256=sha(HERE/'fixtures/contact_joint_terminal_20261027.json')),
    cpu_affinity=[9], load_before=os.getloadavg(),
    meminfo_before=Path('/proc/meminfo').read_text(),
    full_regression=False, hardware_or_ros_access=False))
tree = ast.parse((W/'.runtime/verify_integrated_failure_repair.py').read_text())
plugin = next(ast.literal_eval(node.value) for node in tree.body
              if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'PLUGIN' for t in node.targets))
(output/'bootstrap/sitecustomize.py').write_bytes((W/'.runtime/integrated_offline_guard.py').read_bytes())
(output/'bootstrap/handoff_import_audit.py').write_bytes((W/'.runtime/integrated_import_audit.py').read_bytes())
(output/'bootstrap/integrated_cases.py').write_text(plugin)
(output/'bootstrap/run_candidate.py').write_text(
    "import importlib.util,sys\n"
    "import alicia_flexible_grasp.grasp\n"
    "spec=importlib.util.spec_from_file_location('alicia_flexible_grasp.grasp.contact_joint_placement', "+repr(str(candidate))+")\n"
    "module=importlib.util.module_from_spec(spec)\n"
    "sys.modules[spec.name]=module\n"
    "spec.loader.exec_module(module)\n"
    "import pytest\n"
    "raise SystemExit(pytest.main(sys.argv[1:]))\n")
write(output/'bootstrap_manifest.json', {str(p.resolve()): sha(p) for p in (output/'bootstrap').iterdir()})
env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1',
    PYTHONPYCACHEPREFIX=str(output/'pycache'), PYTEST_DISABLE_PLUGIN_AUTOLOAD='1',
    OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', NUMEXPR_NUM_THREADS='1',
    LD_LIBRARY_PATH='/opt/ros/noetic/lib:/opt/ros/noetic/lib/x86_64-linux-gnu',
    ROS_MASTER_URI='http://127.0.0.1:1', ROS_LOG_DIR=str(output/'ros'), ROS_HOME=str(output/'ros_home'),
    TMPDIR=str(output/'tmp'), TMP=str(output/'tmp'), TEMP=str(output/'tmp'), XDG_CACHE_HOME=str(output/'cache'),
    OFFLINE_BOUNDARY_LOG=str(output/'boundary.jsonl'), OFFLINE_SANDBOX_LOG=str(output/'sandbox.jsonl'),
    OFFLINE_FIXTURE_NETWORK_LOG=str(output/'fixture_network.jsonl'), OFFLINE_ALLOW_OWN_LOOPBACK='0',
    INTEGRATED_SANDBOX='1', INTEGRATED_HOST_NET_NS=os.readlink('/proc/self/ns/net'),
    INTEGRATED_WORKSPACE_ROOT=str(W), INTEGRATED_PROJECT_ROOT=str(W.parents[1]),
    INTEGRATED_EXPERIMENT_ROOT=str(E), INTEGRATED_WORKER_DIR=str(output),
    INTEGRATED_GENERATED_ROOTS=json.dumps(['/tmp','/var/tmp']),
    INTEGRATED_SOURCE_MANIFEST=str(source_manifest),
    INTEGRATED_BOOTSTRAP_MANIFEST=str(output/'bootstrap_manifest.json'),
    CASE_REPORT=str(output/'cases.json'), CASE_INVENTORY=str(output/'collected_before_execution.json'),
    ROS_PACKAGE_PATH=str(W/'src')+':/opt/ros/noetic/share')
for key in ('PYTEST_ADDOPTS', 'PYTEST_PLUGINS', 'PYTHONHOME', 'LD_PRELOAD', 'DISPLAY', 'WAYLAND_DISPLAY',
            'DBUS_SESSION_BUS_ADDRESS', 'ROS_IP', 'ROS_HOSTNAME', 'ROS_NAMESPACE',
            'HTTP_PROXY', 'HTTPS_PROXY', 'ALL_PROXY', 'http_proxy', 'https_proxy', 'all_proxy'):
    env.pop(key, None)
env['PYTHONPATH'] = ':'.join(map(str, (output/'bootstrap', W/'src/alicia_flexible_grasp_supervisor/tests',
    W/'src/alicia_grasp_modes/tests', W/'src/alicia_grasp_modes/src',
    W/'src/alicia_flexible_grasp_supervisor/src', W/'tools',
    W/'devel/lib/python3/dist-packages', Path('/opt/ros/noetic/lib/python3/dist-packages'))))
command = ['/usr/bin/taskset','-c','9','/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all',
    '--ro-bind','/','/','--dev','/dev','--proc','/proc','--bind',str(output),str(output),
    '--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(output/'empty'),'/run',
    '--ro-bind',str(output/'empty'),'/sys','--chdir',str(W),
    '/usr/bin/time','-v','-o',str(output/'resources.txt'),'/usr/bin/python3','-B',
    str(output/'bootstrap/run_candidate.py'),'-q','-o','addopts=','--rootdir='+str(HERE),
    '-p','no:cacheprovider','-p','handoff_import_audit','-p','integrated_cases',
    '--basetemp='+str(output/'pytest_tmp'),'--junitxml='+str(output/'pytest.xml'),
    '--tb=short',str(HERE/'test_contact_joint_placement.py')] + arguments
write(output/'command.json', dict(argv=command, namespace_before=env['INTEGRATED_HOST_NET_NS'],
    isolated=True, hardware_or_ros_allowed=False, cpu_limit=1))
started = time.monotonic()
with (output/'pytest.log').open('w') as stream:
    result = subprocess.run(command, cwd=W, env=env, stdout=stream, stderr=subprocess.STDOUT, timeout=240.)
elapsed = time.monotonic() - started
changed = [name for name, expected in sources.items()
           if not Path(name).is_file() or sha(Path(name)) != expected]
audits = [json.loads(p.read_bytes()) for p in output.glob('imports.*.json')]
violations = [v for audit in audits for v in audit.get('violations', [])]
cases = json.loads((output/'cases.json').read_bytes()) if (output/'cases.json').exists() else {}
reports = cases.get('reports', [])
counts = {outcome: sum(r.get('when') == 'call' and r.get('outcome') == outcome for r in reports)
          for outcome in ('passed','failed','skipped')}
write(output/'execution.json', dict(returncode=result.returncode, elapsed_sec=elapsed,
    cases=counts, collection_count=len(cases.get('items',[])), source_unchanged=not changed,
    changed_sources=changed, import_violations=violations,
    boundary_violations=(output/'boundary.jsonl').read_text() if (output/'boundary.jsonl').exists() else '',
    candidate_sha256=sha(candidate), test_sha256=sha(HERE/'test_contact_joint_placement.py')))
print(json.dumps(dict(output=str(output), returncode=result.returncode, elapsed_sec=elapsed,
                     counts=counts, changed_sources=changed, import_violations=violations)))
raise SystemExit(result.returncode)

