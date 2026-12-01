#!/usr/bin/env bash
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$(dirname -- "$bridge_dir")/f1tenth_ws/install_sim/local_setup.bash"
exec python3 "$bridge_dir/check_joystick_ros.py"
