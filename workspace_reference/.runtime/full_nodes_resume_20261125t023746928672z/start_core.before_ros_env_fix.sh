#!/bin/bash
set -euo pipefail
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://localhost:11311
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
export PYTHONUNBUFFERED=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export GRASP6D_URL=http://172.23.132.97:8000
exec roslaunch --skip-log-check /home/zhuyupei/alicia_wa_full/.runtime/full_nodes_resume_20261125t023746928672z/latest_selected_pair.launch
