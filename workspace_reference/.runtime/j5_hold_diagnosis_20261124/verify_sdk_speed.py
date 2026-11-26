"""Offline check of a driver-speed-only candidate, with the original launch."""
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import roslaunch.config

stage = Path(__file__).resolve().parent
project = stage.parents[1]
work = project / ".worktrees/protocol-v3-upgrade"
launch = project / ".runtime/full_nodes_resume_20261125t023746928672z/latest_selected_pair.launch"
driver = work / "src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp"
key = "/alicia_d_driver_node/joint_speed_deg_s"


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def values(config):
    return {key: value.value for key, value in config.params.items()}


def node_identities(config):
    return [(n.namespace, n.name, n.package, n.type, n.args, n.respawn, n.required)
            for n in config.nodes]


def codec():
    # Compile the exact function body extracted from the deployed branch;
    # this executable has no ROS, device or serial dependencies.
    body = re.search(r"static uint16_t speed_deg_s_to_hw\(double speed_deg_s\)\n\{.*?\n\}",
                     driver.read_text(), re.DOTALL)
    assert body is not None
    return body.group(0)


baseline = roslaunch.config.load_config_default([str(launch)], 0, assign_machines=False)
before = values(baseline)
assert before[key] == 15.0, before[key]
assert before["/alicia_d_driver_node/command_keepalive_rate_hz"] == 10.
assert before["/alicia_d_driver_node/state_poll_rate_hz"] == 10.
assert before["/alicia_d_driver_node/auto_torque_on_startup"] is True
assert before["/alicia_d_driver_node/max_joint_velocity_rad_s"] == .3
with TemporaryDirectory(prefix="sdk-speed-proof-") as path:
    scratch = Path(path)
    change = ET.Element("launch")
    ET.SubElement(change, "include", file=str(launch))
    ET.SubElement(change, "rosparam", command="load", file=str(stage / "sdk_speed_candidate.yaml"))
    overlay = scratch / "offline_overlay.launch"
    ET.ElementTree(change).write(overlay, encoding="unicode")
    candidate = roslaunch.config.load_config_default([str(overlay)], 0, assign_machines=False)
    assert node_identities(candidate) == node_identities(baseline)
    after = values(candidate)
    assert before.keys() == after.keys()
    assert [name for name in before if before[name] != after[name]] == [key]
    assert after[key] == 10.0
    # Check that the lowering test leaves the driver-side configured physical
    # speed used by the feedback rejection setup at the original value.
    maximum = before["/alicia_d_driver_node/max_joint_velocity_rad_s"]
    assert max(maximum, math.radians(before[key])) == max(maximum, math.radians(after[key]))

    source = scratch / "check_codec.cpp"
    source.write_text("#include <cmath>\n#include <cstdint>\n#include <iostream>\n"
        + codec() + "\nint main(){ std::cout << speed_deg_s_to_hw(15.) << ' '"
        " << speed_deg_s_to_hw(10.) << '\\n'; }\n")
    executable = scratch / "check_codec"
    subprocess.run(["g++", "-std=c++14", str(source), "-o", str(executable)], check=True, timeout=15)
    ticks = [int(value) for value in subprocess.check_output([str(executable)], text=True, timeout=3).split()]
assert ticks == [150, 100], ticks

result = dict(verification_scope="offline roslaunch configuration expansion and compiled SDK speed conversion",
              startup_launch=str(launch), startup_launch_sha256=digest(launch),
              driver_source_sha256=digest(driver), param_count=len(before), node_count=len(baseline.nodes),
              changed_key=key, candidate_sha256=digest(stage / "sdk_speed_candidate.yaml"),
              rollback_sha256=digest(stage / "sdk_speed_baseline.yaml"),
              sdk_before_deg_s_request=before[key], sdk_after_deg_s_request=after[key],
              sdk_speed_ticks_per_sec=ticks,
              sdk_quantized_deg_s=[value * 360. / 4096. for value in ticks],
              planner_runtime_baseline_rad_s=.03,
              full_launch_planner_default_rad_s=before["/robot/unknown_pregrasp_timing/joint_velocity_rad_s"],
              arm_started=False, ros_parameters_sent=False, firmware_vibration_effect_unmeasured=True)
with (stage / "candidate_validation.json").open("x") as stream:
    json.dump(result, stream, indent=2)
    stream.write("\n")
print(json.dumps(result))
