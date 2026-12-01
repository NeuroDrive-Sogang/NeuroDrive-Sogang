#!/usr/bin/env bash
# Compare the live simulated topics (ROS_DOMAIN_ID 2) with a recorded bag.
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$(dirname -- "$bridge_dir")/f1tenth_ws/install_sim/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}"
exec python3 "$bridge_dir/compare_with_bag.py" "$@"
