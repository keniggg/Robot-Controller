"""Verify the restart by observed PIDs after the gateway shutdown reply timed out."""
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import xmlrpc.client

import rosgraph
import rospy
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from controller_manager_msgs.srv import ListControllers
from std_msgs.msg import Bool, Header, String

stage = Path(__file__).resolve().parent
plan = json.loads((stage / "restart_plan.json").read_text())
out = Path(plan["out"])
work = stage.parents[1] / ".worktrees/protocol-v3-upgrade"
sys.path.insert(0, str(work / "tools"))
from experiment_storage import select

select("ssd", config_path=work / ".runtime/experiment_storage.json").validate(out)
started = json.loads((out / "RELOAD_STARTED.json").read_text())
failure = json.loads((out / "RELOAD_FAILED.json").read_text())
assert failure["error"] == "timeout('timed out')", failure["error"]
assert json.loads((out / "loader_result.json").read_text())["exit_code"] == 0
assert (out / "driver/STARTED.json").exists() and (out / "hardware/STARTED.json").exists()
socket.setdefaulttimeout(4)
rospy.init_node("quiesce_verify_original_restart_readonly", anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())


def node(name):
    uri = master.lookupNode(name)
    code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    assert code == 1
    proc = Path("/proc") / str(pid)
    return dict(pid=pid, node_uri=uri, start_ticks=(proc / "stat").read_text().rsplit(")", 1)[1].split()[19])


def passive(topic, kind, owner):
    msg = rospy.wait_for_message(topic, kind, timeout=4)
    assert msg._connection_header.get("callerid") == owner
    return msg


driver = "/alicia_d_driver_node"
hw = "/bessica_d_hw_interface"
gateway = "/motion_gateway"
names = {driver, hw, gateway}
inventory = {name: node(name) for name in plan["expected_nodes"]}
for name, row in inventory.items():
    previous = plan["expected_nodes"][name]
    if name in names:
        assert row["pid"] != previous["pid"] and not (Path("/proc") / str(previous["pid"])).exists()
    else:
        assert row == previous, name
for name, child in ((driver, "driver"), (hw, "hardware")):
    assert json.loads((out / child / "STARTED.json").read_text())["pid"] == inventory[name]["pid"]
assert dict(master.getSystemState()[2]).get("/supervisor/move_contact_pregrasp") == [gateway]
assert passive("/gui/joint_direct_mode", Bool, "/alicia_supervisor_gui").data
assert not passive("/grasp/state", GraspState, "/grasp_task_node").active
assert rospy.get_param("/grasp/unknown_observe_return_max_observations") == 1
assert rospy.get_param("/alicia_d_driver_node/software_temperature_monitoring_enabled") is False
assert rospy.get_param("/alicia_d_driver_node/temperature_poll_rate_hz") == 0.
assert hashlib.sha256(rospy.get_param("/robot_description").encode()).hexdigest() == started["model_sha256"]
assert hashlib.sha256(Path(rospy.get_param("/handeye/calibration_file")).read_bytes()).hexdigest() == started["handeye_sha256"]
epoch = passive("/alicia_d/control_reference_epoch", Header, driver).stamp.to_nsec()
assert epoch > started["old_epoch_ns"]
native_states = {}
for prefix, owner in (("/alicia_d", driver), (hw, hw)):
    msg = passive(prefix + "/physical_reference_state", PhysicalReferenceState, owner)
    assert msg.epoch_ns == epoch and msg.phase == 0 and not msg.output_gated
    native_states[owner] = dict(phase=msg.phase, code=msg.code, stamp_ns=msg.header.stamp.to_nsec())
assert dict(master.getSystemState()[2]).get("/controller_manager/list_controllers") == [hw]
controllers = {row.name: row.state for row in rospy.ServiceProxy(
    "/controller_manager/list_controllers", ListControllers)().controller}
assert controllers.get("alicia_controller") == controllers.get("hand_controller") == "running"

proc = Path("/proc") / str(inventory[gateway]["pid"])
environ = dict(item.split("=", 1) for item in os.fsdecode((proc / "environ").read_bytes()).split("\0")
               if "=" in item)
argv = os.fsdecode((proc / "cmdline").read_bytes()).rstrip("\0").split("\0")
assert argv[:2] == started["old_nodes"][gateway]["argv"][:2]
expected = plan["expected_candidate_sha256"]
commands = (
    "import hashlib,pathlib; from alicia_flexible_grasp.robot import physical_reference_client as m; "
    "p=pathlib.Path(m.__file__).resolve(); "
    "assert 'PHYSICAL_QUIESCE_QUEUE_BARRIER_TIMEOUT' in m.PhysicalReferenceLease.quiesce.__code__.co_consts; "
    "print(p); print(hashlib.sha256(p.read_bytes()).hexdigest())"
)
proof = subprocess.check_output(["/usr/bin/python3", "-B", "-c", commands], env=environ,
                                cwd=proc.joinpath("cwd").resolve(strict=True), text=True, timeout=8)
assert proof.splitlines() == [plan["source"], expected]
actuation = passive("/alicia_d/actuation_status", String, driver).data
receipt = dict(new={n: inventory[n] for n in names}, preserved={n: r for n, r in inventory.items() if n not in names},
               epoch_ns=epoch, old_epoch_ns=started["old_epoch_ns"], native_states=native_states,
               controllers=controllers, resolved_import_sha256=expected, module_path=plan["source"],
               gateway_shutdown_reply_timed_out=True, fresh_gateway_pid_wrapped=True,
               actuation_status=actuation, evidence_observed_unix_ns=time.time_ns(), grasp_dispatched=False)
with (out / "RELOAD_COMPLETED.json").open("x") as file:
    json.dump(receipt, file, indent=2)
    file.write("\n")
print(json.dumps({key: receipt[key] for key in ("new", "epoch_ns", "actuation_status", "resolved_import_sha256")}))
