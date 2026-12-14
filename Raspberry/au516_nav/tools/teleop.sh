#!/bin/bash
# Pilotage manuel : ssh -t pi@192.168.5.1 bash ~/ros2_ws/src/AU516/au516_nav/tools/teleop.sh
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
eval "$(grep -E '^export (ROS_|RMW_|FASTDDS_)' ~/.bashrc)"
exec python3 "$(dirname "$0")/teleop_kb.py"
