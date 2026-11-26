"""Load the reviewed speed on just the current, idle driver process."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time
import xmlrpc.client

from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
import rosgraph
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String

ROOT = Path(__file__).resolve().parents[2]
RECIPE_LOADER = ROOT / '.runtime/pregrasp_quiesce_live_20261125/restart_control.py'
DRIVER = '/alicia_d_driver_node'
HARDWARE = '/bessica_d_hw_interface'
DRIVER_BIN = ROOT / '.worktrees/protocol-v3-upgrade/devel/lib/alicia_d_driver/alicia_d_driver_node'
SPEED = DRIVER + '/joint_speed_deg_s'
PLANNER_SPEED = '/robot/unknown_pregrasp_timing/joint_velocity_rad_s'
OUTPUT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/j5_sdk_speed_live_20261125')
UNIT = 'j5-sdk-speed-live-20261125-driver'
DRIVER_PID = 47786
ORIGINAL_EPOCH = 1795593458940965370
output_created = False


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def save(name, data):
    with (OUTPUT / name).open('x') as record:
        json.dump(data, record, ensure_ascii=False, indent=2)
        record.write('\n')


def message(topic, msg_type, owner, timeout=3.0):
    value = rospy.wait_for_message(topic, msg_type, timeout=timeout)
    require(value._connection_header.get('callerid') == owner, 'unexpected publisher: ' + topic)
    return value


class Transport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 4.0
        return connection


def lookup(master, node):
    uri = master.lookupNode(node)
    rpc = xmlrpc.client.ServerProxy(uri, transport=Transport())
    status, _, pid = rpc.getPid(rospy.get_name())
    require(status == 1, 'cannot resolve PID for ' + node)
    return pid, uri, rpc


def settled_samples():
    values = []
    for _ in range(10):
        msg = message('/alicia_d/accepted_joint_states', JointState, DRIVER)
        if not values or msg.header.stamp > values[-1].header.stamp:
            values.append(msg)
        time.sleep(.10)
    require(len(values) >= 8, 'insufficient distinct encoder feedback')
    duration = (values[-1].header.stamp - values[0].header.stamp).to_sec()
    require(duration >= .8, 'encoder sample window too short')
    require(0 <= (rospy.Time.now() - values[-1].header.stamp).to_sec() <= .5, 'encoder feedback stale')
    positions = [row.position[:6] for row in values]
    require(all(len(row) == 6 and all(map(math.isfinite, row)) for row in positions), 'invalid arm feedback')
    span = max(max(axis) - min(axis) for axis in zip(*positions))
    require(span <= .0025, 'arm feedback is not stationary')
    return dict(samples=len(values), span_rad=span, elapsed_sec=duration,
                joint5_deg=math.degrees(positions[-1][4]))


def idle():
    require(rospy.get_param('/gui/joint_direct_mode') is True and
            message('/gui/joint_direct_mode', Bool, '/alicia_supervisor_gui').data is True, 'GUI is not in manual')
    require(not message('/grasp/state', GraspState, '/grasp_task_node').active, 'grasp task is active')
    for name in ('alicia_controller', 'hand_controller'):
        actions = message('/' + name + '/follow_joint_trajectory/status', GoalStatusArray, HARDWARE)
        require(all(goal.status not in (0, 1, 6, 7) for goal in actions.status_list), 'controller action active')


def run(result):
    global output_created
    require(subprocess.check_output(
        ['findmnt', '-n', '-o', 'FSTYPE,UUID', '-T', str(OUTPUT.parent)], text=True
    ).split() == ['ext4', '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'], 'unexpected SSD mount')
    require(OUTPUT.parent.resolve(strict=True) == OUTPUT.parent, 'unexpected SSD path resolution')
    require(digest(RECIPE_LOADER) == '85402f93ad0d69c5c380c6ff2d48a7cc7c0be76840681f8b915c80a6d0d80d68',
            'existing launch helper changed')
    binary_hash = digest(DRIVER_BIN)
    require(binary_hash == '394343de03762ed0deb5d35c83bd8a65a9343155338203e54f476ef91c127202',
            'driver binary changed')
    rospy.init_node('approved_j5_speed_load', anonymous=True, disable_rosout=True)
    master = rosgraph.Master(rospy.get_name())
    pid, uri, rpc = lookup(master, DRIVER)
    require(pid == DRIVER_PID, 'running driver identity changed')
    proc = Path('/proc') / str(pid)
    require((proc / 'exe').resolve(strict=True) == DRIVER_BIN, 'running binary path differs')
    before_params = rospy.get_param(DRIVER)
    require(rospy.get_param(SPEED) == 15.0 and rospy.get_param(PLANNER_SPEED) == .03, 'speed baseline changed')
    require(before_params['auto_torque_on_startup'] is True and
            before_params['software_temperature_monitoring_enabled'] is False and
            before_params['temperature_poll_rate_hz'] == 0., 'driver startup policy changed')
    require(message('/alicia_d/control_reference_epoch', Header, DRIVER).stamp.to_nsec() ==
            ORIGINAL_EPOCH, 'controller epoch changed')
    for topic, owner in (('/alicia_d/physical_reference_state', DRIVER),
                         (HARDWARE + '/physical_reference_state', HARDWARE)):
        state = message(topic, PhysicalReferenceState, owner)
        require(state.phase == 0 and not state.output_gated and not state.binding_id and
                state.epoch_ns == ORIGINAL_EPOCH, 'an active reference transaction or fault remains')
    argv = [os.fsdecode(part) for part in (proc / 'cmdline').read_bytes().rstrip(b'\0').split(b'\0')]
    require(argv[0] == str(DRIVER_BIN) and argv[1] == '__name:=alicia_d_driver_node' and
            len(argv) == 3 and argv[2].startswith('__log:='), 'driver command unexpected')
    environment = dict(os.fsdecode(part).split('=', 1)
                       for part in (proc / 'environ').read_bytes().rstrip(b'\0').split(b'\0'))
    cwd = str((proc / 'cwd').resolve(strict=True))
    OUTPUT.mkdir(exist_ok=False)
    output_created = True
    idle()
    result['before'] = settled_samples()
    require(lookup(master, DRIVER)[:2] == (pid, uri), 'running driver changed during observation')
    argv[2] = '__log:=' + str(OUTPUT / 'node.log')
    argv.append('_joint_speed_deg_s:=10.0')
    environment['ROS_LOG_DIR'] = str(OUTPUT / 'ros')
    recipe = dict(argv=argv, environment=environment, cwd=cwd, executable=str(DRIVER_BIN),
                  executable_sha256=binary_hash, startup_receipt=str(OUTPUT / 'DRIVER_STARTED.json'),
                  restart_script_sha256=digest(RECIPE_LOADER))
    recipe_path = OUTPUT / '.private-launch.json'
    fd = os.open(recipe_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    with os.fdopen(fd, 'w') as stream:
        json.dump(recipe, stream)
    save('RELOAD_REQUEST.json', dict(old_pid=pid, old_epoch_ns=ORIGINAL_EPOCH, unit=UNIT,
                                    digest=binary_hash, startup_speed_deg_s=10.0, planner_speed_rad_s=.03,
                                    baseline_deg_s=15.0, startup_requests_enable=True, grasp_started=False))
    status, _, _ = rpc.shutdown(rospy.get_name(), 'approved driver-only SDK speed change')
    require(status == 1, 'old driver shutdown was not acknowledged')
    result['old_shutdown_ack'] = True
    until = time.monotonic() + 10
    while proc.exists() and time.monotonic() < until:
        time.sleep(.05)
    require(not proc.exists(), 'old driver did not exit')
    command = ['systemd-run', '--user', '--unit=' + UNIT, '--property=Type=exec',
               '--property=Restart=no', '--property=StandardOutput=append:' + str(OUTPUT / 'console.log'),
               '--property=StandardError=append:' + str(OUTPUT / 'console.log'),
               '/usr/bin/python3', '-sB', str(RECIPE_LOADER), '--exec-original', str(recipe_path), digest(recipe_path)]
    launched = subprocess.run(command, capture_output=True, text=True, timeout=12)
    (OUTPUT / 'systemd_start.stdout').write_text(launched.stdout)
    (OUTPUT / 'systemd_start.stderr').write_text(launched.stderr)
    result['start_exit_code'] = launched.returncode
    launched.check_returncode()
    message('/alicia_d/accepted_joint_states', JointState, DRIVER, timeout=15.)
    new_pid, _, _ = lookup(master, DRIVER)
    require(new_pid != pid, 'driver PID unchanged')
    result['new_pid'] = new_pid
    after_params = rospy.get_param(DRIVER)
    require(after_params == dict(before_params, joint_speed_deg_s=10.0) and
            rospy.get_param(PLANNER_SPEED) == .03, 'runtime configuration did not match the speed-only change')
    result['actual_sdk_speed_parameter_deg_s'] = after_params['joint_speed_deg_s']
    new_epoch = message('/alicia_d/control_reference_epoch', Header, DRIVER).stamp.to_nsec()
    require(new_epoch > ORIGINAL_EPOCH, 'control epoch did not advance')
    result['new_epoch_ns'] = new_epoch
    idle()
    result['after_at_current_pose'] = settled_samples()
    result['actuation_status'] = message('/alicia_d/actuation_status', String, DRIVER).data
    result['status'] = 'driver_reloaded_current_pose_sampled'


report = dict(status='stopped', grasp_started=False, observation_motion_started=False)
try:
    run(report)
except Exception as exc:
    report['error'] = f'{type(exc).__name__}: {exc}'
    raise
finally:
    if output_created:
        save('RESULT.json', report)
    print(json.dumps(report, ensure_ascii=False), flush=True)
