"""Normal restart of original control processes; no torque or motion service."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xmlrpc.client

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'restart_plan.json').read_bytes())
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
out = Path(plan['out'])
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()

def save(path, value):
    with Path(path).open('x') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)

def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)

if len(sys.argv) > 1 and sys.argv[1] == '--exec-original':
    p, expected = Path(sys.argv[2]), sys.argv[3]
    require(sha(p) == expected, 'private original process recipe changed')
    recipe = json.loads(p.read_bytes())
    require(sha(recipe['executable']) == recipe['executable_sha256'], 'original executable changed')
    require(sha(__file__) == recipe['restart_script_sha256'], 'restart script changed')
    save(recipe['startup_receipt'], dict(argv=recipe['argv'], executable_sha256=recipe['executable_sha256'],
         pid=os.getpid(), source_sha256=recipe.get('source_sha256'), actual_start_unix_ns=time.time_ns()))
    p.unlink()
    os.chdir(recipe['cwd'])
    os.execve(recipe['argv'][0], recipe['argv'], recipe['environment'])

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String
from controller_manager_msgs.srv import ListControllers

sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
store = select('ssd', config_path=work / '.runtime/experiment_storage.json')
require(store.validate(out)['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'SSD identity changed')
require(sha(plan['source']) == plan['expected_candidate_sha256'], 'approved gateway source changed')
require(not (out / 'RELOAD_STARTED.json').exists(), 'restart has already been used')
rospy.init_node('approved_control_process_restart', anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())

class Transport(xmlrpc.client.Transport):
    def make_connection(self, host):
        c = super().make_connection(host)
        c.timeout = 3.
        return c

def node(name):
    uri = master.lookupNode(name)
    code, _, pid = xmlrpc.client.ServerProxy(uri, transport=Transport()).getPid(rospy.get_name())
    require(code == 1, 'node identity unavailable: ' + name)
    p = Path('/proc') / str(pid)
    return dict(name=name, pid=pid, uri=uri,
        start_ticks=(p / 'stat').read_text().rsplit(')', 1)[1].split()[19],
        argv=[v.decode() for v in (p / 'cmdline').read_bytes().split(b'\0') if v],
        cwd=str((p / 'cwd').resolve()))

def explicit_idle():
    require(rospy.get_param('/gui/joint_direct_mode') is True, 'manual parameter required')
    m = rospy.wait_for_message('/gui/joint_direct_mode', Bool, timeout=3)
    require(m.data is True and m._connection_header.get('callerid') == '/alicia_supervisor_gui', 'GUI manual acknowledgment required')
    m = rospy.wait_for_message('/grasp/state', GraspState, timeout=3)
    require(m.active is False and m._connection_header.get('callerid') == '/grasp_task_node', 'task idle required')

def wait_old_exit(record):
    end = time.monotonic() + 12.
    p = Path('/proc') / str(record['pid']) / 'stat'
    while p.exists() and time.monotonic() < end:
        time.sleep(.05)
    require(not p.exists(), 'old process did not exit; no forced termination: ' + record['name'])

def shutdown_original(record):
    require(node(record['name']) == record, 'original process changed before normal shutdown')
    code, _, _ = xmlrpc.client.ServerProxy(record['uri'], transport=Transport()).shutdown(
        rospy.get_name(), 'user-approved control reference fix; normal process restart')
    require(code == 1, 'normal shutdown rejected')
    wait_old_exit(record)

def wait_new(name, previous):
    end = time.monotonic() + 30.
    last = None
    while time.monotonic() < end:
        try:
            current = node(name)
            if current['pid'] != previous['pid'] and current['start_ticks'] != previous['start_ticks']:
                return current
        except Exception as exc:
            last = type(exc).__name__
        time.sleep(.1)
    raise RuntimeError('new original node did not appear: ' + name + ' ' + str(last))

def start_original(record, environment, label):
    directory = out / label
    directory.mkdir(exist_ok=False)
    argv = [arg if not arg.startswith('__log:=') else '__log:=' + str(directory / 'node.log') for arg in record['argv']]
    environment = dict(environment, ROS_LOG_DIR=str(directory / 'ros'))
    executable = str(Path(argv[0]).resolve())
    recipe = dict(argv=argv, environment=environment, cwd=record['cwd'], executable=executable,
        executable_sha256=sha(executable), startup_receipt=str(directory / 'STARTED.json'),
        restart_script_sha256=sha(__file__))
    path = out / ('.private-' + label + '.json')
    fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    with os.fdopen(fd, 'w') as stream:
        json.dump(recipe, stream)
    unit = plan['run_id'].replace('_', '-') + '-' + label
    command = ['systemd-run', '--user', '--unit=' + unit,
        '--property=Type=exec', '--property=Restart=no',
        '--property=StandardOutput=append:' + str(directory / 'console.log'),
        '--property=StandardError=append:' + str(directory / 'console.log'),
        '/usr/bin/python3', '-sB', str(Path(__file__).resolve()), '--exec-original', str(path), sha(path)]
    subprocess.run(command, check=True, timeout=10, capture_output=True)
    return dict(unit=unit, log=str(directory / 'console.log'))

report = dict(user_instruction=plan['user_instruction'], no_torque_disable_requested=True,
              physical_grasp_started=False, motion_service_called=False,
              distinction='New process/control epoch reconstruction; not successful cleanup of the old lease')
try:
    explicit_idle()
    for topic in ('/alicia_controller/follow_joint_trajectory/status', '/hand_controller/follow_joint_trajectory/status'):
        msg = rospy.wait_for_message(topic, GoalStatusArray, timeout=3)
        require(not any(s.status in (0, 1, 6, 7) for s in msg.status_list), 'active controller action')
    old = {name: node(name) for name in ('/alicia_d_driver_node', '/bessica_d_hw_interface', '/motion_gateway')}
    for name, state in old.items():
        expected = plan['expected_nodes'][name]
        require((state['pid'], state['start_ticks'], state['uri']) ==
                (expected['pid'], expected['start_ticks'], expected['node_uri']),
                'protected control process identity changed: ' + name)

    retained_names = ('/supervisor_camera', '/alicia_supervisor_gui', '/move_group', '/robot_state_publisher',
                      '/grasp_task_node', '/grasp_mode_router', '/remote_grasp6d_node', '/unknown_tabletop_perception', '/handeye_transform')
    retained = {name: node(name) for name in retained_names}
    for name, state in retained.items():
        expected = plan['expected_nodes'][name]
        require((state['pid'], state['start_ticks']) == (expected['pid'], expected['start_ticks']),
                'retained prior process drifted: ' + name)
    configs = {p: rospy.get_param(p) for p in ('/grasp', '/robot', '/handeye', '/alicia_d_driver_node',
                '/bessica_d_hw_interface', '/alicia_controller', '/hand_controller')}
    require(configs['/alicia_d_driver_node']['software_temperature_monitoring_enabled'] is False,
            'original temperature monitoring configuration changed')
    require(configs['/alicia_d_driver_node']['temperature_poll_rate_hz'] == 0., 'original polling policy changed')
    original_model = hashlib.sha256(rospy.get_param('/robot_description').encode()).hexdigest()
    original_handeye = sha(rospy.get_param('/handeye/calibration_file'))
    require(original_model == '636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342', 'active model changed')
    require(original_handeye == '684bb794650fd5aef72c6568feca4ee92cb4d020abe6d1fa3568d6ece2be921c', 'active handeye changed')
    epoch = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3).stamp.to_nsec()
    require(epoch == plan['observed_blocker']['current_epoch_ns'], 'control epoch changed since approval request')
    require(configs['/alicia_d_driver_node']['auto_torque_on_startup'] is True, 'startup torque policy drifted')
    before_faults = {}
    for topic in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
        msg = rospy.wait_for_message(topic, PhysicalReferenceState, timeout=3)
        expected = plan['observed_blocker']['reference_states'][topic.rsplit('/', 1)[0]]
        require(all(getattr(msg, field)==expected[field] for field in
                ('phase', 'code', 'binding_id', 'epoch_ns', 'action_goal_id', 'goal_terminal',
                'pending_complete', 'stationary', 'output_gated')),
                'expected retained idle fault changed: ' + topic)
        before_faults[topic] = dict(phase=msg.phase, code=msg.code, binding_id=msg.binding_id,
            epoch_ns=msg.epoch_ns, request_sequence=msg.request_sequence,
            sdk_counts=list(msg.sdk_counts), state_stamp_ns=msg.header.stamp.to_nsec())
    environments = {name: dict(v.decode().split('=', 1) for v in
        (Path('/proc') / str(old[name]['pid']) / 'environ').read_bytes().split(b'\0') if v)
        for name in ('/alicia_d_driver_node', '/bessica_d_hw_interface')}
    save(out / 'RELOAD_STARTED.json', dict(old_nodes=old, retained_nodes=retained, old_epoch_ns=epoch,
        original_faults=before_faults, model_sha256=original_model, handeye_sha256=original_handeye,
        approved_gateway_sha256=sha(plan['source']), user_instruction=plan['user_instruction']))
    save(out / 'RESTART_AUTHORIZATION.json', dict(reply=plan['user_instruction'],
        scope=plan['approval_scope'], current_epoch_ns=epoch,
        verified_old_nodes={n: r['pid'] for n, r in old.items()}))
    shutdown_original(old['/bessica_d_hw_interface'])
    explicit_idle()
    shutdown_original(old['/alicia_d_driver_node'])
    report['driver_unit'] = start_original(old['/alicia_d_driver_node'], environments['/alicia_d_driver_node'], 'driver')
    driver = wait_new('/alicia_d_driver_node', old['/alicia_d_driver_node'])
    rospy.wait_for_message('/alicia_d/accepted_joint_states', JointState, timeout=12)
    new_epoch = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3).stamp.to_nsec()
    require(new_epoch > epoch, 'new driver must establish a real new control epoch')
    report['hardware_unit'] = start_original(old['/bessica_d_hw_interface'], environments['/bessica_d_hw_interface'], 'hardware')
    hardware = wait_new('/bessica_d_hw_interface', old['/bessica_d_hw_interface'])
    loader = work / 'devel/lib/alicia_d_driver/controller_loader_once.py'
    loader_env = dict(environments['/bessica_d_hw_interface'], ROS_LOG_DIR=str(out / 'loader_ros'))
    loaded = subprocess.run(['/usr/bin/python3', '-sB', str(loader), 'alicia_controller', 'hand_controller',
          '__name:=controller_loader_once', '__log:=' + str(out / 'controller_loader.log')],
          env=loader_env, cwd=work, capture_output=True, text=True, timeout=40)
    (out / 'loader.stdout').write_text(loaded.stdout)
    (out / 'loader.stderr').write_text(loaded.stderr)
    save(out / 'loader_result.json', dict(exit_code=loaded.returncode, loader=str(loader), sha256=sha(loader)))
    require(loaded.returncode == 0, 'original one-shot controller loader failed')
    rospy.wait_for_service('/controller_manager/list_controllers', timeout=3)
    controllers = rospy.ServiceProxy('/controller_manager/list_controllers', ListControllers)()
    states = {c.name: c.state for c in controllers.controller}
    require(states.get('alicia_controller') == states.get('hand_controller') == 'running', 'controllers not running')
    explicit_idle()
    shutdown_original(old['/motion_gateway'])
    gateway = wait_new('/motion_gateway', old['/motion_gateway'])
    require(sha(plan['source']) == plan['expected_candidate_sha256'], 'gateway source changed during original respawn')
    require(gateway['argv'][0:2] == old['/motion_gateway']['argv'][0:2], 'gateway wrapper changed')
    rospy.wait_for_service('/supervisor/move_contact_pregrasp', timeout=10)
    require(dict(master.getSystemState()[2]).get('/supervisor/move_contact_pregrasp') ==
            ['/motion_gateway'], 'new gateway does not own pregrasp service')
    gateway_env = dict(v.decode().split('=', 1) for v in
        (Path('/proc') / str(gateway['pid']) / 'environ').read_bytes().split(b'\0') if v)
    checked = subprocess.check_output(['/usr/bin/python3', '-B', '-c',
        "import hashlib,pathlib; from alicia_flexible_grasp.robot import physical_reference_client as m; "
        "p=pathlib.Path(m.__file__).resolve(); "
        "assert 'PHYSICAL_QUIESCE_QUEUE_BARRIER_TIMEOUT' in m.PhysicalReferenceLease.quiesce.__code__.co_consts; "
        "print(p); print(hashlib.sha256(p.read_bytes()).hexdigest())"],
        env=gateway_env, cwd=gateway['cwd'], timeout=8, text=True)
    require(checked.splitlines() == [plan['source'], plan['expected_candidate_sha256']],
            'original gateway runtime cannot resolve fixed module')

    for name, original in retained.items():
        require(node(name) == original, 'retained process changed: ' + name)
    require(hashlib.sha256(rospy.get_param('/robot_description').encode()).hexdigest() == original_model, 'model changed')
    require(sha(rospy.get_param('/handeye/calibration_file')) == original_handeye, 'handeye changed')
    require(all(rospy.get_param(p) == cfg for p, cfg in configs.items()), 'control parameters changed')
    after_states = {}
    for topic in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
        msg = rospy.wait_for_message(topic, PhysicalReferenceState, timeout=5)
        require(msg.phase == 0 and not msg.output_gated and msg.epoch_ns == new_epoch, 'new native reference state not LEGACY')
        after_states[topic] = dict(phase=msg.phase, output_gated=msg.output_gated, epoch_ns=msg.epoch_ns,
                                  code=msg.code, stamp_ns=msg.header.stamp.to_nsec())
    report.update(status='new_control_processes_running', driver=driver, hardware=hardware, gateway=gateway,
        new_epoch_ns=new_epoch, old_epoch_ns=epoch, controllers=states, native_states=after_states,
        actuation_status=rospy.wait_for_message('/alicia_d/actuation_status', String, timeout=3).data,
        model_and_handeye_preserved=True, approved_gateway_sha256=sha(plan['source']))
    def identity(row):
        return dict(pid=row['pid'], node_uri=row['uri'], start_ticks=row['start_ticks'])
    report.update(new={n: identity(r) for n, r in (
        ('/alicia_d_driver_node', driver), ('/bessica_d_hw_interface', hardware), ('/motion_gateway', gateway))},
        preserved={n: identity(r) for n, r in retained.items()},
        module_path=plan['source'], resolved_import_sha256=plan['expected_candidate_sha256'],
        fresh_gateway_pid_wrapped=True, epoch_ns=new_epoch)
    save(out / 'RELOAD_COMPLETED.json', report)
    print(json.dumps({k: report[k] for k in ('status', 'new_epoch_ns', 'actuation_status', 'approved_gateway_sha256')}, ensure_ascii=False))
except BaseException as exc:
    report.update(error=repr(exc), failed_unix_ns=time.time_ns())
    save(out / 'RELOAD_FAILED.json', report)
    raise
