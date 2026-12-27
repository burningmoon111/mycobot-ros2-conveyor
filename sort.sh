#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ../install/setup.bash
export ROS_DOMAIN_ID=49 GZ_PARTITION=mycobot_sort_line
case "${1:-run}" in
server) exec ros2 launch "$PWD/headless.launch.py" world_file:="$PWD/sorting.sdf" use_rviz:=false z:=0.0 ;;
gui) exec env LIBGL_ALWAYS_SOFTWARE=1 gz sim -g --render-engine-gui ogre ;;
run) exec flock -n "$PWD/.sort.lock" python3 -u sort_line.py ;;
*) exit 2 ;;
esac
