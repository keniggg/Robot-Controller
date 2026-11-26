import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xmlrpc.client

import rosgraph
import rospy
from std_msgs.msg import Bool, Header, String
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from sensor_msgs.msg import JointState
from actionlib_msgs.msg import GoalStatusArray

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_bytes())
out = Path(plan['out'])
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
store = select('ssd', config_path=work / '.runtime/experiment_storage.json')
assert store.validate(out)['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
sha = lambda path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
assert not (out / 'grasp_dispatch.json').exists()
assert sha(plan['source']) == plan['expected_candidate_sha256']
assert sha(stage / 'run_once.py') == plan['runner_sha256']
reloaded = json.loads((out / 'RELOAD_COMPLETED.json').read_bytes())
before = json.loads((out / 'RELOAD_STARTED.json').read_bytes())
rospy.init_node('approved_fixed_grasp_dispatch', anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())
epoch = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3).stamp.to_nsec()
assert epoch == reloaded['new_epoch_ns']
actuation = rospy.wait_for_message('/alicia_d/actuation_status', String, timeout=3)
assert actuation._connection_header.get('callerid') == '/alicia_d_driver_node'
assert actuation.data.startswith('CONFIRMED:'), 'current measured actuation not confirmed: ' + actuation.data
manual = rospy.wait_for_message('/gui/joint_direct_mode', Bool, timeout=3)
assert manual.data is True and manual._connection_header.get('callerid') == '/alicia_supervisor_gui'
assert rospy.get_param('/gui/joint_direct_mode') is True
task = rospy.wait_for_message('/grasp/state', GraspState, timeout=3)
assert task.active is False and task._connection_header.get('callerid') == '/grasp_task_node'
joint = rospy.wait_for_message('/alicia_d/accepted_joint_states', JointState, timeout=3)
assert joint.header.frame_id == 'sdk_measured'
assert joint._connection_header.get('callerid') == '/alicia_d_driver_node'
assert 0 <= rospy.Time.now().to_nsec() - joint.header.stamp.to_nsec() <= 200_000_000
for topic in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
    s = rospy.wait_for_message(topic, PhysicalReferenceState, timeout=3)
    assert s.phase == 0 and not s.output_gated and s.epoch_ns == epoch
for topic in ('/alicia_controller/follow_joint_trajectory/status', '/hand_controller/follow_joint_trajectory/status'):
    s = rospy.wait_for_message(topic, GoalStatusArray, timeout=3)
    assert not any(g.status in (0, 1, 6, 7) for g in s.status_list)

previous = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T120927.068912Z_0726fc4d8da04e019b6c59ff4658d12d')
assert json.loads((previous / 'recorder_outcome.json').read_bytes())['bag_closed'] is True
inventory = json.loads(Path(plan['deployment_dir'], 'current_runtime_binding.json').read_bytes())
for name, old in inventory['nodes'].items():
    uri = master.lookupNode(name)
    code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    assert code == 1
    expected = {'/alicia_d_driver_node': reloaded['driver']['pid'],
                '/bessica_d_hw_interface': reloaded['hardware']['pid'],
                '/motion_gateway': reloaded['gateway']['pid']}.get(name, old['pid'])
    assert pid == expected, 'runtime node changed before grasp: ' + name
    ticks = (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[19]
    inventory['nodes'][name] = dict(pid=pid, node_uri=uri, start_ticks=ticks)
for key, expected in inventory['parameters'].items():
    assert rospy.get_param(key) == expected
inventory.update(control_epoch_ns=epoch, selection=rospy.get_param('/grasp_mode/selection'),
    source_update_receipt=str(out / 'SOURCE_LANDED.json'), node_reload_receipt=str(out / 'RELOAD_COMPLETED.json'),
    approved_gateway_sha256=sha(plan['source']))
binding = out / 'current_runtime_binding.json'
with binding.open('x') as stream:
    json.dump(inventory, stream, ensure_ascii=False, indent=2)
with (out / 'manual_response_confirmation.json').open('x') as stream:
    json.dump(dict(source='actual user reply plus current native measured confirmation',
        user_reply='已手动调姿、重新对准停稳，人员已离开', epoch_ns=epoch,
        actuation_status=actuation.data, accepted_stamp_ns=joint.header.stamp.to_nsec(),
        manual_owner=manual._connection_header.get('callerid'), observed_unix_ns=time.time_ns()), stream,
        ensure_ascii=False, indent=2)

unit = plan['run_id'].replace('_', '-') + '-grasp-once'
argv = ['systemd-run', '--user', '--unit=' + unit,
    '--property=Type=exec', '--property=Restart=no', '--property=WorkingDirectory=' + str(work),
    '--property=StandardOutput=append:' + str(out / 'grasp_launcher.log'),
    '--property=StandardError=append:' + str(out / 'grasp_launcher.log'),
    '--setenv=ROS_MASTER_URI=http://localhost:11311', '--setenv=PYTHONNOUSERSITE=1',
    '--setenv=OPENBLAS_NUM_THREADS=1', '--setenv=OMP_NUM_THREADS=1',
    '--setenv=GRASP_RESTART_BINDING=' + str(binding), '--setenv=ROS_LOG_DIR=' + str(out / 'grasp_launch_ros'),
    '/bin/bash', '-c', 'source ./devel/setup.bash && exec "$@"', 'grasp-once',
    '/usr/bin/python3', '-sB', '-u', str(work / 'tools/run_recorded_grasp.py'),
    '--storage-backend', 'ssd', '--duration', '600', '--',
    '/usr/bin/python3', '-sB', '-u', str(stage / 'run_once.py')]
with (out / 'grasp_dispatch.json').open('x') as stream:
    json.dump(dict(state='reserved', authorized_attempts=1, unit=unit, argv=argv,
                  binding_sha256=sha(binding), runner_sha256=plan['runner_sha256']), stream,
              ensure_ascii=False, indent=2)
r = subprocess.run(argv, capture_output=True, text=True, timeout=15)
with (out / 'grasp_dispatch_result.json').open('x') as stream:
    json.dump(dict(unit=unit, returncode=r.returncode, stdout=r.stdout, stderr=r.stderr), stream, indent=2)
print(json.dumps(dict(out=str(out), unit=unit, returncode=r.returncode), ensure_ascii=False))
sys.exit(r.returncode)
