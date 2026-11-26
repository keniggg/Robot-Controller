"""Replace only the idle, confirmed manual driver for the authorized trial."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import xmlrpc.client

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String


STAGE = Path(__file__).resolve().parent
ROOT = STAGE.parents[1]
ORIGINAL = ROOT / '.worktrees/protocol-v3-upgrade/devel/lib/alicia_d_driver/alicia_d_driver_node'
CANDIDATE = STAGE / 'alicia_d_driver_single_hold_candidate'
PREVIOUS_LOADER = ROOT / '.runtime/pregrasp_quiesce_live_20261125/restart_control.py'
OUTPUT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/j5_single_hold_live_20261125')
DRIVER = '/alicia_d_driver_node'
FLAG = DRIVER + '/allow_isolated_single_hold_trial'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def owned(topic, spec, source, timeout=3.0):
    m = rospy.wait_for_message(topic, spec, timeout=timeout)
    assert m._connection_header.get('callerid') == source, 'topic owner changed: ' + topic
    return m


def save(path, value, private=False):
    if private:
        fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        target = os.fdopen(fd, 'w')
    else:
        target = path.open('x')
    with target:
        json.dump(value, target, ensure_ascii=False, indent=2)
        target.write('\n')


def idle_and_confirmed():
    assert rospy.get_param('/gui/joint_direct_mode') is True
    assert owned('/gui/joint_direct_mode', Bool, '/alicia_supervisor_gui').data is True
    assert not owned('/grasp/state', GraspState, '/grasp_task_node').active
    for name in ('alicia_controller','hand_controller'):
        m = owned('/'+name+'/follow_joint_trajectory/status', GoalStatusArray, '/bessica_d_hw_interface')
        assert all(s.status not in (0,1,6,7) for s in m.status_list), 'controller action active'
    assert owned('/alicia_d/motion_enabled', Bool, DRIVER).data
    act = owned('/alicia_d/actuation_status', String, DRIVER)
    assert act.data.startswith('CONFIRMED:')
    epoch = owned('/alicia_d/control_reference_epoch', Header, DRIVER).stamp.to_nsec()
    m = owned('/alicia_d/physical_reference_state', PhysicalReferenceState, DRIVER)
    assert m.phase == 0 and not m.output_gated and not m.binding_id and m.epoch_ns == epoch
    return epoch


def stationary():
    samples = []
    for _ in range(11):
        sample = owned('/alicia_d/accepted_joint_states', JointState, DRIVER)
        if not samples or sample.header.stamp > samples[-1].header.stamp:
            samples.append(sample)
        time.sleep(.08)
    assert len(samples) >= 8 and (samples[-1].header.stamp-samples[0].header.stamp).to_sec() >= .8
    columns = list(zip(*(row.position[:6] for row in samples)))
    assert len(columns) == 6 and max(max(c)-min(c) for c in columns) <= .0025
    return samples[-1]


def driver(master):
    uri = master.lookupNode(DRIVER)
    rpc = xmlrpc.client.ServerProxy(uri)
    ok, _, pid = rpc.getPid(rospy.get_name())
    assert ok == 1 and pid > 1
    return pid, uri, rpc


def recipe_from_pid(pid, saved_binary, startup_file):
    proc = Path('/proc') / str(pid)
    argv = [os.fsdecode(x) for x in (proc/'cmdline').read_bytes().strip(b'\0').split(b'\0')]
    environment = dict(os.fsdecode(x).split('=',1) for x in (proc/'environ').read_bytes().strip(b'\0').split(b'\0'))
    assert argv[0] == str(saved_binary) and len(argv) >= 3 and argv[1] == '__name:=alicia_d_driver_node'
    assert argv[2].startswith('__log:=') and '_joint_speed_deg_s:=10.0' in argv
    return dict(argv=argv, environment=environment, cwd=str((proc/'cwd').resolve(strict=True)),
        executable=str(saved_binary), executable_sha256=sha(saved_binary),
        startup_receipt=str(startup_file), restart_script_sha256=sha(PREVIOUS_LOADER))


def run(args):
    socket.setdefaulttimeout(4.)
    assert subprocess.check_output(
        ['findmnt','-n','-o','FSTYPE,UUID','-T',str(OUTPUT.parent)],text=True
    ).split() == ['ext4','32eb02e3-31f1-42c4-9b1a-6af81f5751e3']
    assert OUTPUT.parent.resolve(strict=True) == OUTPUT.parent
    assert sha(ORIGINAL) == '394343de03762ed0deb5d35c83bd8a65a9343155338203e54f476ef91c127202'
    assert sha(PREVIOUS_LOADER) == '85402f93ad0d69c5c380c6ff2d48a7cc7c0be76840681f8b915c80a6d0d80d68'
    assert sha(CANDIDATE) == args.candidate_sha256
    rospy.init_node('approved_isolated_short_hold_reload', anonymous=True, disable_rosout=True)
    master = rosgraph.Master(rospy.get_name())
    pid, uri, rpc = driver(master)
    epoch = idle_and_confirmed()
    latest = stationary()
    params = rospy.get_param(DRIVER)
    assert params['joint_speed_deg_s'] == 10.0 and params['command_keepalive_rate_hz'] == 10.0
    assert params['software_temperature_monitoring_enabled'] is False and params['temperature_poll_rate_hz'] == 0.
    assert params['auto_torque_on_startup'] is True
    actual = (Path('/proc')/str(pid)/'exe').resolve(strict=True)
    if args.restore:
        assert actual == CANDIDATE and rospy.get_param(FLAG) is True
        recipe = recipe_from_pid(pid, CANDIDATE, OUTPUT/'RESTORE_EXEC.json')
        assert recipe['argv'].count('_allow_isolated_single_hold_trial:=true') == 1
        recipe['argv'].remove('_allow_isolated_single_hold_trial:=true')
        recipe['argv'][0] = str(ORIGINAL)
        recipe['executable'] = str(ORIGINAL)
        recipe['executable_sha256'] = sha(ORIGINAL)
        label = 'restored-driver'
    else:
        assert actual == ORIGINAL and not rospy.has_param(FLAG)
        assert pid == 113356 and epoch == 1795598841087739439
        # Supported pose is the just-verified comparison stance. Reject drift
        # before changing which process owns the serial port.
        expected = (-0.3515625, 19.951171875, -1.142578125, -0.17578125, -1.0546875, -0.263671875)
        import math
        assert max(abs(math.degrees(q)-e) for q,e in zip(latest.position[:6],expected)) < .145
        OUTPUT.mkdir(exist_ok=False)
        recipe = recipe_from_pid(pid, ORIGINAL, OUTPUT/'RESTORE_EXEC.json')
        recipe['argv'][0] = str(CANDIDATE)
        recipe['argv'].append('_allow_isolated_single_hold_trial:=true')
        recipe['executable'] = str(CANDIDATE)
        recipe['executable_sha256'] = args.candidate_sha256
        label = 'candidate-driver'
    work = OUTPUT/label
    work.mkdir(exist_ok=False)
    recipe['argv'][2] = '__log:=' + str(work/'node.log')
    recipe['environment']['ROS_LOG_DIR'] = str(work/'ros')
    recipe['startup_receipt'] = str(work/'EXEC.json')
    private = work/'.private-launch.json'
    save(private, recipe, private=True)
    save(work/'REQUEST.json', dict(prior_pid=pid, prior_epoch_ns=epoch, authorized_startup_requests_enable=True,
        original_exe=str(actual), next_exe=recipe['executable'], next_hash=recipe['executable_sha256']))
    assert driver(master)[:2] == (pid,uri)
    ok, _, _ = rpc.shutdown(rospy.get_name(), 'authorized isolated single-hold diagnostic')
    assert ok == 1, 'driver shutdown was not acknowledged'
    end = time.monotonic()+12
    while Path('/proc',str(pid)).exists() and time.monotonic() < end:
        time.sleep(.05)
    assert not Path('/proc',str(pid)).exists(), 'prior driver did not exit normally'
    if args.restore:
        rospy.delete_param(FLAG)
    launch = ['systemd-run','--user','--unit=j5-single-hold-20261125-'+label,
        '--property=Type=exec','--property=Restart=no',
        '--property=StandardOutput=append:'+str(work/'console.log'),
        '--property=StandardError=append:'+str(work/'console.log'),
        '/usr/bin/python3','-sB',str(PREVIOUS_LOADER),'--exec-original',str(private),sha(private)]
    result = subprocess.run(launch, capture_output=True, text=True, timeout=12)
    save(work/'START_PROCESS.json',dict(exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr))
    result.check_returncode()
    owned('/alicia_d/accepted_joint_states',JointState,DRIVER,timeout=15.)
    current_pid, _, _ = driver(master)
    current_exe = Path('/proc',str(current_pid),'exe').resolve(strict=True)
    assert current_pid != pid and str(current_exe)==recipe['executable'] and sha(current_exe)==recipe['executable_sha256']
    expected_params = dict(params)
    if args.restore:
        expected_params.pop('allow_isolated_single_hold_trial')
    else:
        expected_params['allow_isolated_single_hold_trial'] = True
    assert rospy.get_param(DRIVER) == expected_params
    new_epoch = owned('/alicia_d/control_reference_epoch',Header,DRIVER).stamp.to_nsec()
    assert new_epoch > epoch
    output = dict(pid=current_pid, role=label, epoch_ns=new_epoch,
                  actuation=owned('/alicia_d/actuation_status',String,DRIVER).data,
                  hold_trial_requested=False)
    save(work/'RESULT.json',output)
    print(json.dumps(output),flush=True)


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('run with runtime assertions enabled')
    cli = argparse.ArgumentParser()
    cli.add_argument('--candidate-sha256',required=True)
    cli.add_argument('--restore',action='store_true')
    run(cli.parse_args())
