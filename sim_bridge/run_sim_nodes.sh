#!/usr/bin/env bash
# Start sim_joystick, sim_lidar, sim_oak and sim_vesc together.
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$(dirname -- "$bridge_dir")/f1tenth_ws/install_sim/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}"
exec ros2 launch f1tenth_sim_sensors sim_sensors.launch.py "$@"
