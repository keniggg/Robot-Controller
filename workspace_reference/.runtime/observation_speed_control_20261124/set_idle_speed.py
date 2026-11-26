"""Apply one existing, dynamically read trajectory setting to the idle ROS graph."""
import hashlib
import json
from pathlib import Path
import socket
import sys
import time
import xmlrpc.client

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from std_msgs.msg import Bool

stage = Path(__file__).resolve().parent
work = stage.parents[1] / ".worktrees/protocol-v3-upgrade"
sys.path.insert(0, str(work / "tools"))
from experiment_storage import select

store = select("ssd", config_path=work / ".runtime/experiment_storage.json")
destination = store.maintenance_root / "observation_speed_control_20261124"
identity = store.validate(destination)
assert identity["filesystem_uuid"] == "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
assert not destination.exists(), destination
comparison = json.loads((stage / "timing_comparison.json").read_text())
assert comparison["offline_only"] and not comparison["candidate_sent"]
assert comparison["cases"]["0.03"]["caps_rad_s"]["Joint3"] == .03

socket.setdefaulttimeout(3)
rospy.init_node("observation_speed_config_only", anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())
key = "/robot/unknown_pregrasp_timing/joint_velocity_rad_s"
original = .04
reduced = .03
driver = "/alicia_d_driver_node"
hw = "/bessica_d_hw_interface"
gateway = "/motion_gateway"
config_keys = (
    "/robot/unknown_pregrasp_timing",
    "/robot/observation_max_joint_velocity_rad_s",
    "/robot/unknown_observation_timing",
    "/grasp/motion_settle_min_sec",
    "/grasp/motion_settle_timeout_sec",
    "/grasp/motion_settle_position_epsilon_rad",
    "/alicia_d_driver_node/joint_speed_deg_s",
    "/alicia_d_driver_node/command_keepalive_rate_hz",
)


def observe(topic, kind, owner):
    message = rospy.wait_for_message(topic, kind, timeout=3)
    assert message._connection_header.get("callerid") == owner, topic
    return message


def pid(node):
    uri = master.lookupNode(node)
    status, _, value = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    assert status == 1
    return value


def save(name, payload):
    with (destination / name).open("x") as stream:
        json.dump(payload, stream, indent=2, ensure_ascii=False)
        stream.write("\n")


assert rospy.get_param("/gui/joint_direct_mode") is True
assert observe("/gui/joint_direct_mode", Bool, "/alicia_supervisor_gui").data is True
assert not observe("/grasp/state", GraspState, "/grasp_task_node").active
for controller in ("alicia_controller", "hand_controller"):
    message = observe(f"/{controller}/follow_joint_trajectory/status", GoalStatusArray, hw)
    assert not any(goal.status in (0, 1, 6, 7) for goal in message.status_list), controller
for topic, owner in (("/alicia_d/physical_reference_state", driver), (hw + "/physical_reference_state", hw)):
    state = observe(topic, PhysicalReferenceState, owner)
    assert state.phase == 0 and not state.output_gated, owner
nodes = {name: pid(name) for name in (driver, hw, gateway)}
argv = (Path("/proc") / str(nodes[gateway]) / "cmdline").read_bytes().split(b"\0")
wrapper = work / "devel/lib/alicia_flexible_grasp_supervisor/motion_gateway_node.py"
assert str(wrapper).encode() in argv
assert dict(master.getSystemState()[2]).get("/supervisor/plan_and_execute_pose_strict") == [gateway]
before = {param: rospy.get_param(param) for param in config_keys}
profile = before["/robot/unknown_pregrasp_timing"]
assert profile == {"enabled": True, "joint_velocity_rad_s": original}, profile
destination.mkdir()
for file in ("replay_speed.py", "timing_comparison.json", "set_idle_speed.py"):
    with (destination / file).open("xb") as stream:
        stream.write((stage / file).read_bytes())
save("before.json", dict(parameters=before, pids=nodes, target=key,
    captured_ns=time.time_ns(), comparison_sha256=hashlib.sha256(
        (destination / "timing_comparison.json").read_bytes()).hexdigest()))

assert rospy.get_param("/gui/joint_direct_mode") is True
assert rospy.get_param(key) == original
rospy.set_param(key, reduced)
after = {param: rospy.get_param(param) for param in config_keys}
expected = dict(before)
expected["/robot/unknown_pregrasp_timing"] = dict(profile, joint_velocity_rad_s=reduced)
assert after == expected, "speed parameter readback differs from the one-field update"
assert nodes == {name: pid(name) for name in nodes}
save("applied.json", dict(target=key, before=original, verified_readback=rospy.get_param(key),
    scope="runtime unknown pregrasp position trajectory; originally Joint3/4/6 limits",
    parameters=after, pids=nodes, startup_configuration_changed=False,
    grasp_dispatched=False, timestamp_ns=time.time_ns()))
print(json.dumps(dict(parameter=key, prior=original, readback=rospy.get_param(key),
                      record=str(destination), existing_processes=nodes), ensure_ascii=False))
