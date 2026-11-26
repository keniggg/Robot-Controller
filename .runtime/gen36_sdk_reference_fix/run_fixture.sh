#!/bin/bash
set -e
source /opt/ros/noetic/setup.bash
w="$PWD/.runtime/gen36_sdk_reference_fix"
source "$w/devel/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 ROS_MASTER_URI=http://127.0.0.1:21873 ROS_IP=127.0.0.1 ROS_HOME=/tmp/private_ros ROS_LOG_DIR=/tmp/private_ros/log
export REPLAY_OUT="$w/fixture_output"
mkdir -p "$ROS_LOG_DIR"
# All processes below share an isolated loopback and /dev with no serial devices.
test ! -e /dev/ttyACM0
test ! -e /dev/alicia_arm
test "$(awk 'NR>2 {print $1}' /proc/net/dev | tr -d ':')" = lo
roscore -p 21873 > "$REPLAY_OUT/master.log" 2>&1 &
masterpid=$!
pids=()
trap 'for pid in "${pids[@]}" "$masterpid"; do kill -TERM "$pid" 2>/dev/null || true; done; wait || true' EXIT
for n in {1..60}; do if rosparam list > /dev/null 2>&1; then break; fi; sleep .1; done
rosparam set /use_sim_time true
"$w/replay_endpoint" driver > "$REPLAY_OUT/driver.log" 2>&1 & pids+=($!)
"$w/replay_endpoint" hardware > "$REPLAY_OUT/hardware.log" 2>&1 & pids+=($!)
/usr/bin/python3 -B "$w/isolated_replay.py" > "$REPLAY_OUT/replay.log" 2>&1
