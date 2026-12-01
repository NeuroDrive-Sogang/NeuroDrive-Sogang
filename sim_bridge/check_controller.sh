#!/usr/bin/env bash
# Full-chain check of the 1112 driving release in the simulator, without Unity:
# fake Unity -> receiver.py -> sim nodes -> hybrid_drive confirmed40 -> commands -> Bridge reply.
#   bash sim_bridge/check_controller.sh [seconds] [unity_frame_hz]
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$bridge_dir")"
release="$project_dir/hybrid_drive_confirmed_20261112/variants/confirmed40"
source /opt/ros/humble/setup.bash
source "$project_dir/f1tenth_ws/install_sim/local_setup.bash"
source "$release/ws/install/local_setup.bash"
export AMENT_PREFIX_PATH="$release/ws/install/hybrid_drive_control:${AMENT_PREFIX_PATH:-}"
exec python3 "$bridge_dir/check_controller_ros.py" "${1:-20}" "${2:-60}"
