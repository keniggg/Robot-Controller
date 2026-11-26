"""Install the approved client bytes and reload only the existing gateway."""
import ast
import hashlib
import json
import os
from pathlib import Path
import socket
import stat
import subprocess
import sys
import time
import xmlrpc.client
from xml.etree import ElementTree

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from std_msgs.msg import Bool, Header

stage = Path(__file__).resolve().parent
plan = json.loads((stage / "plan.json").read_text())
work = Path(plan["worktree"])
sys.path.insert(0, str(work / "tools"))
from experiment_storage import select

storage = select("ssd", config_path=work / ".runtime/experiment_storage.json")
out = storage.maintenance_root / plan["run_id"]
disk = storage.validate(out)
gateway = "/motion_gateway"
relative = Path("src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py")
target = work / relative
candidate = Path(plan["candidate"])
wrapper = work / "devel/lib/alicia_flexible_grasp_supervisor/motion_gateway_node.py"
entry = work / "src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py"
before_sha = "b0c75d0477538f66e9d39d3c8a10e169715981b75063d4a91624fe7cd6be3e01"
after_sha = "c36f76ff447b710c5bd166994471f1c360b1365ca35954195266b3d24ab16cc8"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def save(path, value):
    with path.open("x") as file:
        json.dump(value, file, ensure_ascii=False, indent=2)
        file.write("\n")


def git(*args):
    return subprocess.check_output(["git", "--no-optional-locks", *args], cwd=work)


def process(name):
    uri = master.lookupNode(name)
    ok, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    assert ok == 1
    proc = Path("/proc") / str(pid)
    return dict(pid=pid, node_uri=uri,
                start_ticks=(proc / "stat").read_text().rsplit(")", 1)[1].split()[19])


def passive(topic, kind, owner):
    msg = rospy.wait_for_message(topic, kind, timeout=3)
    assert msg._connection_header.get("callerid") == owner, topic
    return msg


assert target.resolve(strict=True) == target
assert candidate.resolve(strict=True) == candidate
old, new = target.read_bytes(), candidate.read_bytes()
assert sha(old) == before_sha and sha(new) == after_sha, "source baseline or candidate changed"
assert all((candidate.parent / (name + ".exit")).read_text().strip() == "0"
           for name in ("offline_tests", "native_admission", "patch_check"))
compile(new, str(target), "exec")
head = git("rev-parse", "HEAD").decode().strip()
assert head == "6c6c9146b78648c36d3ca6935cbb214023e85b56"
relayed_entry = [statement.value.value for statement in ast.parse(wrapper.read_text()).body
                 if isinstance(statement, ast.Assign) and isinstance(statement.targets[0], ast.Name)
                 and statement.targets[0].id == "python_script"]
assert relayed_entry == [str(entry)]
bringup = ElementTree.parse(work / "src/alicia_flexible_grasp_supervisor/launch/bringup.launch")
nodes = [n for n in bringup.getroot().findall("node") if n.get("name") == gateway.lstrip("/")]
assert len(nodes) == 1 and nodes[0].get("respawn") == "true" and nodes[0].get("type") == wrapper.name

socket.setdefaulttimeout(3.)
rospy.init_node("approved_pregrasp_gateway_reload", anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())
prior = json.loads(Path(plan["previous_inventory"]).read_text())["nodes"]
snapshot = {name: process(name) for name in prior}
assert snapshot == prior, "live graph drifted since the last attempt"
before = snapshot[gateway]
proc = Path("/proc") / str(before["pid"])
argv = os.fsdecode((proc / "cmdline").read_bytes()).rstrip("\0").split("\0")
assert argv[:2] == ["/usr/bin/python3", str(wrapper)] and "__name:=motion_gateway" in argv
assert passive("/gui/joint_direct_mode", Bool, "/alicia_supervisor_gui").data is True
assert rospy.get_param("/gui/joint_direct_mode") is True
assert not passive("/grasp/state", GraspState, "/grasp_task_node").active
owner = "/alicia_d_driver_node"
epoch = passive("/alicia_d/control_reference_epoch", Header, owner).stamp.to_nsec()
reference_states = {}
for prefix, node in (("/alicia_d", owner), ("/bessica_d_hw_interface", "/bessica_d_hw_interface")):
    status = passive(prefix + "/physical_reference_state", PhysicalReferenceState, node)
    assert status.epoch_ns == epoch, prefix
    reference_states[prefix] = {
        key: getattr(status, key) for key in (
            "phase", "code", "binding_id", "epoch_ns", "goal_terminal",
            "action_goal_id", "manual_reference", "pending_complete",
            "stationary", "output_gated", "last_command_sequence")
    }
for arm in ("alicia_controller", "hand_controller"):
    state = passive("/" + arm + "/follow_joint_trajectory/status", GoalStatusArray, "/bessica_d_hw_interface")
    assert not any(goal.status in (0, 1, 6, 7) for goal in state.status_list), arm
assert rospy.get_param("/grasp/unknown_observe_return_max_observations") == 1
assert rospy.get_param("/alicia_d_driver_node/software_temperature_monitoring_enabled") is False
grasp_config = rospy.get_param("/grasp")
for item in reference_states.values():
    assert item["phase"] in (0, 6, 7), "a physical reference is active"

out.mkdir(exist_ok=False)
save(stage / "output.json", {"output": str(out)})
mode = stat.S_IMODE(target.stat().st_mode)
backup = out / "physical_reference_client.before.py"
with backup.open("xb") as file:
    file.write(old)
assert sha(backup.read_bytes()) == before_sha
save(out / "authorization_and_baseline.json", dict(instruction=plan["user_instruction"],
    authorized_attempts=1, head=head, before=before, candidate=str(candidate), storage=disk,
    wrapper=str(wrapper), wrapper_sha256=sha(wrapper.read_bytes()), entry=str(entry),
    entry_sha256=sha(entry.read_bytes()), target=str(target), backup=str(backup), mode=mode,
    before_sha256=before_sha, candidate_sha256=after_sha, epoch_ns=epoch))

tracked = git("diff", "--binary", "--", ".", ":(exclude)" + str(relative))
index = git("diff", "--cached", "--binary")
pending = target.with_name("." + target.name + "." + plan["run_id"] + ".pending")
fd = os.open(pending, os.O_CREAT | os.O_EXCL | os.O_WRONLY, mode)
try:
    with os.fdopen(fd, "wb") as stream:
        stream.write(new)
        stream.flush()
        os.fsync(stream.fileno())
    pending.chmod(mode)
    assert sha(pending.read_bytes()) == after_sha and sha(target.read_bytes()) == before_sha
    os.replace(pending, target)
finally:
    if pending.exists():
        pending.unlink()
assert sha(target.read_bytes()) == after_sha
assert git("diff", "--binary", "--", ".", ":(exclude)" + str(relative)) == tracked
assert git("diff", "--cached", "--binary") == index
save(out / "SOURCE_LANDED.json", dict(target=str(target), backup=str(backup),
    before_sha256=before_sha, after_sha256=after_sha, index_unchanged=True,
    unrelated_tracked_diff_unchanged=True))
print("SOURCE_LANDED", after_sha, out, flush=True)

if any(item["phase"] != 0 or item["output_gated"] for item in reference_states.values()):
    old_inventory = json.loads(Path(plan["previous_inventory"]).read_text())
    save(out / "RELOAD_HELD.json", dict(reason="controller endpoints retain an old reference",
        current_epoch_ns=epoch, previous_epoch_ns=old_inventory["control_epoch_ns"],
        manual=True, task_inactive=True, action_goals_active=False, reference_states=reference_states,
        auto_torque_on_startup=rospy.get_param("/alicia_d_driver_node/auto_torque_on_startup"),
        gateway_restarted=False, grasp_dispatched=False))
    print("RELOAD_HELD", {k: v["code"] for k, v in reference_states.items()}, flush=True)
    sys.exit(3)

# The current roslaunch already owns the respawn. Keep its exact wrapper,
# remapping and parameters. Recheck idle immediately before requesting exit.
assert process(gateway) == before
assert rospy.get_param("/gui/joint_direct_mode") is True
assert not passive("/grasp/state", GraspState, "/grasp_task_node").active
save(out / "RELOAD_STARTED.json", dict(before=before, time_ns=time.time_ns()))
try:
    shutdown = xmlrpc.client.ServerProxy(before["node_uri"]).shutdown(
        rospy.get_name(), "approved pregrasp reference module reload")
    save(out / "gateway_shutdown.json", {"response_code": shutdown[0]})
except (OSError, xmlrpc.client.Error) as exc:
    save(out / "gateway_shutdown.json", {"error": repr(exc)})

until = time.monotonic() + 20
while time.monotonic() < until:
    try:
        now = process(gateway)
        if now["pid"] != before["pid"] and not proc.exists():
            break
    except (rosgraph.MasterError, OSError, xmlrpc.client.Error):
        pass
    time.sleep(.1)
else:
    raise RuntimeError("original roslaunch did not register a new gateway")
rospy.wait_for_service("/supervisor/move_contact_pregrasp", timeout=10)
assert dict(master.getSystemState()[2]).get("/supervisor/move_contact_pregrasp") == [gateway]
new_proc = Path("/proc") / str(now["pid"])
new_argv = os.fsdecode((new_proc / "cmdline").read_bytes()).rstrip("\0").split("\0")
assert new_argv[:2] == argv[:2]
assert [arg for arg in new_argv[2:] if not arg.startswith("__log:=")] == [
    arg for arg in argv[2:] if not arg.startswith("__log:=")]

# Check import resolution under the actual new process environment. This
# subprocess imports the module only and creates no ROS node or connection.
environment = dict(part.split("=", 1) for part in
                   os.fsdecode((new_proc / "environ").read_bytes()).split("\0") if "=" in part)
probe = (
    "import hashlib,inspect,pathlib; "
    "from alicia_flexible_grasp.robot import physical_reference_client as m; "
    "p=pathlib.Path(m.__file__).resolve(); "
    "assert 'PHYSICAL_QUIESCE_QUEUE_BARRIER_TIMEOUT' in m.PhysicalReferenceLease.quiesce.__code__.co_consts; "
    "print(p); print(hashlib.sha256(p.read_bytes()).hexdigest())"
)
resolved = subprocess.check_output(["/usr/bin/python3", "-B", "-c", probe], env=environment,
                                   cwd=new_proc.joinpath("cwd").resolve(strict=True), timeout=8, text=True)
assert resolved.splitlines() == [str(target), after_sha]
preserved = {n: state for n, state in snapshot.items() if n != gateway}
assert all(process(n) == state for n, state in preserved.items())
assert rospy.get_param("/grasp") == grasp_config
assert passive("/alicia_d/control_reference_epoch", Header, owner).stamp.to_nsec() == epoch
save(out / "RELOAD_COMPLETED.json", dict(before=before, new={gateway: now}, preserved=preserved,
    module_path=str(target), resolved_import_sha256=after_sha, grasp_config_unchanged=True,
    epoch_ns=epoch, fresh_gateway_pid_wrapped=True))
print("RELOAD_COMPLETED", now["pid"], after_sha, out, flush=True)
