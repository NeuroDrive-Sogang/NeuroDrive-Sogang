#!/usr/bin/env bash
# Run the 1112 driving release (hybrid_drive 17.8.26 confirmed40, config 4bc206a296f9f0b8:
# safety_supervisor / controller / planner) against the simulated vehicle. It reads /scan
# (40 Hz), /oak/imu/data, /sensors/core and /joy and writes /commands/*. sllidar, joy_node and
# vesc_driver are not started: sim_lidar, sim_joystick and sim_vesc stand in for them.
#   bash sim_bridge/run_controller.sh
# AUTO engages only while buttons 8+9 (Q+E in the Unity Game view) are held and the inputs are fresh.
# The release must be built for this PC first (bash sim_bridge/build_sim.sh).
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$bridge_dir")"
release="$project_dir/hybrid_drive_confirmed_20261112/variants/confirmed40"
source /opt/ros/humble/setup.bash
source "$project_dir/f1tenth_ws/install_sim/local_setup.bash"
source "$release/ws/install/local_setup.bash"
export AMENT_PREFIX_PATH="$release/ws/install/hybrid_drive_control:${AMENT_PREFIX_PATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
(cd "$release" && python3 -s -B verify.py installed >/dev/null)
exec ros2 launch "$bridge_dir/hybrid_confirmed_sim.launch.py" "$@"
