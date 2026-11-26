import ast
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
import time
import xmlrpc.client
from xml.parsers import expat

import rosgraph
import rospy
from alicia_flexible_grasp_supervisor.msg import GraspState
from actionlib_msgs.msg import GoalStatusArray
from std_msgs.msg import Bool


stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_text())
work = Path(plan['worktree'])
previous = Path(plan['previous_stage'])
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select

storage = select('ssd', config_path=work / '.runtime/experiment_storage.json')
output = storage.maintenance_root / plan['run_id']
disk = storage.validate(output)
previous_output = Path(json.loads((previous / 'output.json').read_text())['output'])
source_info = json.loads((previous / 'handoff_candidate_baseline.json').read_text())
target = Path(source_info['source'])
candidate = Path(source_info['candidate'])
old_sha = '98340a11612c587779e9cae5708d69b18574fa2686e727f5d9a1c3ac84a1b4d6'
new_sha = '8ad7c0d7fc01bd1893a4a8aa94c5a39f211399a4e02d384cb5e4bef1607c78bf'
name = '/unknown_tabletop_perception'
terminal = json.loads((previous_output / 'attempt_terminal.json').read_text())
assert terminal['manual_return_passed'] and terminal['recorder_outcome']['bag_closed']
assert target == work / 'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_producer.py'
assert target.resolve() == target and candidate.resolve() == candidate and candidate.parent == previous / 'handoff_candidate'


def hash_bytes(data):
    return hashlib.sha256(data).hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write('\n')


def read_json(path):
    return json.loads(path.read_text())


def git(*args):
    return subprocess.check_output(['git', *args], cwd=work)


class Transport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 3
        return connection


def proxy(uri):
    return xmlrpc.client.ServerProxy(uri, transport=Transport())


def node(n):
    uri = master.lookupNode(n)
    code, _, pid = proxy(uri).getPid(rospy.get_name())
    assert code == 1
    proc = Path('/proc') / str(pid)
    return dict(pid=pid, node_uri=uri,
                start_ticks=proc.joinpath('stat').read_text().rsplit(')', 1)[1].split()[19])


rospy.init_node('approved_contact_handoff_reload', anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())
manual = rospy.wait_for_message('/gui/joint_direct_mode', Bool, timeout=3)
task = rospy.wait_for_message('/grasp/state', GraspState, timeout=3)
assert manual.data and manual._connection_header.get('callerid') == '/alicia_supervisor_gui'
assert not task.active and task._connection_header.get('callerid') == '/grasp_task_node'
assert rospy.get_param('/gui/joint_direct_mode') is True
for controller in ('alicia_controller', 'hand_controller'):
    status = rospy.wait_for_message('/' + controller + '/follow_joint_trajectory/status', GoalStatusArray, timeout=3)
    assert not any(goal.status in (0, 1, 6, 7) for goal in status.status_list)
keys = ['/grasp', '/handeye', '/robot_description', '/grasp_6d/remote/server_url',
        '/mujoco_digital_twin/server_url']
parameters = {key: rospy.get_param(key) for key in keys}
assert parameters['/grasp']['unknown_observe_return_max_observations'] == 1
expected = read_json(previous_output / 'current_runtime_binding.json')['nodes']
assert all(node(n) == item for n, item in expected.items()), 'prior live process binding drifted'
before = expected[name]
proc = Path('/proc') / str(before['pid'])
argv = [item.decode() for item in (proc / 'cmdline').read_bytes().split(b'\0') if item]
env = dict(item.split('=', 1) for item in (proc / 'environ').read_bytes().decode().split('\0') if '=' in item)
cwd = str((proc / 'cwd').resolve())
wrapper = work / 'devel/lib/alicia_grasp_modes/unknown_tabletop_perception.py'
entry = work / 'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'
assert argv[:2] == ['/usr/bin/python3', str(wrapper)] and '__name:=unknown_tabletop_perception' in argv
relayed_entry = [statement.value.value for statement in ast.parse(wrapper.read_text()).body
                 if isinstance(statement, ast.Assign) and isinstance(statement.targets[0], ast.Name)
                 and statement.targets[0].id == 'python_script']
assert relayed_entry == [str(entry)]

old = target.read_bytes()
new = candidate.read_bytes()
assert hash_bytes(old) == source_info['before_sha256'] == old_sha
assert hash_bytes(new) == source_info['after_sha256'] == new_sha
assert read_json(previous_output / 'handoff_atomic_regression_a01/result.json')['exit_code'] == 0
parser = expat.ParserCreate()
suites = []
parser.StartElementHandler = lambda tag, attrs: suites.append(attrs) if tag == 'testsuite' else None
parser.Parse((previous_output / 'handoff_atomic_regression_a01/junit.xml').read_bytes(), True)
assert len(suites) == 1 and all(suites[0][key] == value for key, value in
    dict(tests='165', errors='0', failures='0', skipped='0').items())
compile(new, str(target), 'exec')
baseline = git('diff', '--binary', '--', '.', ':(exclude)' + str(target.relative_to(work)))
index = git('diff', '--cached', '--binary')
file_mode = stat.S_IMODE(target.stat().st_mode)

output.mkdir(exist_ok=False)
save(stage / 'output.json', {'output': str(output)})
backup = output / 'station_compute_wait_producer.before.py'
with backup.open('xb') as stream:
    stream.write(old)
assert hash_bytes(backup.read_bytes()) == old_sha
save(output / 'authorization_and_baseline.json', dict(
    instruction=plan['user_instruction'], target=str(target), source=str(candidate), backup=str(backup),
    mode=file_mode, current_nodes=expected, storage=disk, pre_sha256=old_sha, approved_sha256=new_sha))

pending = target.with_name('.' + target.name + '.' + plan['run_id'] + '.pending')
fd = os.open(pending, os.O_CREAT | os.O_EXCL | os.O_WRONLY, file_mode)
try:
    with os.fdopen(fd, 'wb') as stream:
        stream.write(new)
        stream.flush()
        os.fsync(stream.fileno())
    pending.chmod(file_mode)
    assert hash_bytes(pending.read_bytes()) == new_sha and hash_bytes(target.read_bytes()) == old_sha
    os.replace(pending, target)
finally:
    if pending.exists():
        pending.unlink()
assert hash_bytes(target.read_bytes()) == new_sha
assert git('diff', '--binary', '--', '.', ':(exclude)' + str(target.relative_to(work))) == baseline
assert git('diff', '--cached', '--binary') == index
save(output / 'SOURCE_LANDED.json', dict(target=str(target), backup=str(backup), before_sha256=old_sha,
    after_sha256=new_sha, mode=file_mode, other_tracked_diffs_unchanged=True, index_unchanged=True))
print('SOURCE_LANDED', new_sha, output, flush=True)

console = output / 'perception_console.log'
# Resolve the production package in the original node environment, then run
# the exact wrapper in the same interpreter with that module already loaded.
bootstrap = stage / 'perception_bootstrap.py'
definition = '''import hashlib
from pathlib import Path
import runpy
import sys
import alicia_grasp_modes.station_compute_wait_producer as checked_module
expected = Path(EXPECTED_MODULE)
assert Path(checked_module.__file__).resolve() == expected
digest = hashlib.sha256(expected.read_bytes()).hexdigest()
assert digest == EXPECTED_HASH
assert all(hasattr(checked_module.StationComputeWaitProducerMixin, method) for method in (
    '_station_compute_scope_locked', '_station_compute_reference_lifetime_locked'))
print('HANDOFF_MODULE_LOADED', digest, expected, flush=True)
sys.argv[:] = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name='__main__')
'''
bootstrap.write_text(definition.replace('EXPECTED_MODULE', repr(str(target))).replace('EXPECTED_HASH', repr(new_sha)))
env.update(ROS_LOG_DIR=str(output / 'perception_ros'), ALICIA_SESSION_LOG_DIR=str(output),
           PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1')
argv = ['-sB', str(bootstrap)] + [arg if not arg.startswith('__log:=') else
        '__log:=' + str(output / 'perception_node.log') for arg in argv[1:]]
launch = stage / 'launch_perception.py'
launch.write_text('import json, os, sys\nfrom pathlib import Path\nspec = json.loads(Path(sys.argv[1]).read_text())\nos.chdir(spec["cwd"])\nos.execve(spec["exe"], [spec["exe"]] + spec["argv"], spec["env"])\n')
private = output / '.private-perception-spec.json'
fd = os.open(private, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
with os.fdopen(fd, 'w') as stream:
    json.dump(dict(exe='/usr/bin/python3', argv=argv, cwd=cwd, env=env), stream)
assert node(name) == before
save(output / 'RELOAD_STARTED.json', dict(before=before, argv=argv, cwd=cwd))
try:
    code, message, result = proxy(before['node_uri']).shutdown(rospy.get_name(), 'approved contact handoff reload')
    shutdown = dict(code=code, message=message, result=result)
except (OSError, xmlrpc.client.Error) as exc:
    shutdown = dict(error=repr(exc))
save(output / 'perception_shutdown.json', shutdown)
deadline = time.monotonic() + 12
while proc.exists() and time.monotonic() < deadline:
    time.sleep(.05)
assert not proc.exists(), 'old perception process did not exit'
unit = plan['run_id'].replace('_', '-') + '-perception'
command = ['systemd-run', '--user', '--unit=' + unit, '--property=Type=exec',
           '--property=Restart=no', '--property=StandardOutput=append:' + str(console),
           '--property=StandardError=append:' + str(console), '/usr/bin/python3', '-sB',
           str(launch), str(private)]
dispatch = subprocess.run(command, capture_output=True, text=True, timeout=15)
save(output / 'perception_dispatch.json', dict(unit=unit, command=command,
     returncode=dispatch.returncode, stdout=dispatch.stdout, stderr=dispatch.stderr))
assert dispatch.returncode == 0
deadline = time.monotonic() + 25
while True:
    try:
        now = node(name)
        if now['pid'] != before['pid']:
            break
    except (OSError, rosgraph.MasterError, xmlrpc.client.Error):
        pass
    if time.monotonic() >= deadline:
        raise RuntimeError('new perception process did not register')
    time.sleep(.15)
topic = '/perception/unknown/detector_status'
status = rospy.wait_for_message(topic, __import__('std_msgs.msg', fromlist=['String']).String, timeout=8)
assert status._connection_header.get('callerid') == name
assert ('HANDOFF_MODULE_LOADED ' + new_sha) in console.read_text(errors='replace')
preserved = {n: item for n, item in expected.items() if n != name}
assert all(node(n) == item for n, item in preserved.items())
assert all(rospy.get_param(key) == value for key, value in parameters.items())
save(output / 'RELOAD_COMPLETED.json', dict(new={name: now}, preserved=preserved, unit=unit,
     validated_loaded_source_sha256=new_sha, parameters_unchanged=True,
     perception_status=str(json.loads(status.data).get('state'))))
print('RELOAD_COMPLETED', now['pid'], unit, output, flush=True)
