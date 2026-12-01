#!/usr/bin/env bash
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
cd "$(dirname -- "$bridge_dir")/f1tenth_ws"
# Keep copied Jetson build/install outputs separate from this Ubuntu build.
colcon --log-base log_sim build --base-paths src/f1tenth_sim_joystick \
    --build-base build_sim --install-base install_sim --symlink-install
