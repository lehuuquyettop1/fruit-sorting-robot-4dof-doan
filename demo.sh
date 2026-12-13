#!/usr/bin/env bash
# Chạy trình diễn tự động Đồ án môn học (Gazebo Fortress + YOLOv8n + Định vị 3D RGB-D đơn giản)
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
source /opt/ros/humble/setup.bash
if [ ! -f install/setup.bash ]; then
    colcon build --symlink-install
fi
source install/setup.bash
export ROS_DOMAIN_ID=58
export IGN_PARTITION=fruit_robot_doan
HEADLESS="${HEADLESS:-false}"
VIZ="${VIZ:-true}"
COUNT="${COUNT:-5}"
exec ros2 launch fruit_robot_gazebo_v1 ai_sort.launch.py \
    headless:="$HEADLESS" viz:="$VIZ" count:="$COUNT" "$@"
