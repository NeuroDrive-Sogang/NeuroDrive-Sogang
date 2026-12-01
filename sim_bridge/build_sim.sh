#!/usr/bin/env bash
# Build the simulation side on this PC:
#   1. vesc_msgs + f1tenth_sim_joystick + f1tenth_sim_sensors -> f1tenth_ws/build_sim, install_sim
#   2. the 1112 driving release (hybrid_drive_confirmed_20261112/variants/confirmed40) for x86:
#      its own build_native.sh (21 native libraries) and colcon build inside the release's ws/,
#      checked with the release's verify.py (source hashes, native ELF, installed overlay).
# The Jetson copies are not touched. Re-running skips step 2 when the release is already built.
set -eo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
project_dir="$(dirname -- "$bridge_dir")"
cd "$project_dir/f1tenth_ws"
colcon --log-base log_sim build \
    --base-paths src/f1tenth_system/vesc/vesc_msgs src/f1tenth_sim_joystick src/f1tenth_sim_sensors \
    --build-base build_sim --install-base install_sim --symlink-install "$@"

release="$project_dir/hybrid_drive_confirmed_20261112/variants/confirmed40"
source "$project_dir/f1tenth_ws/install_sim/local_setup.bash"
cd "$release"
python3 -s -B verify.py source >/dev/null
if [[ ! -d ws/install/hybrid_drive_control ]]; then
    bash build_native.sh
    python3 -s -B verify.py native >/dev/null
    (cd ws && colcon build --packages-select hybrid_drive_control --symlink-install)
fi
source ws/install/local_setup.bash
export AMENT_PREFIX_PATH="$release/ws/install/hybrid_drive_control:${AMENT_PREFIX_PATH:-}"
python3 -s -B verify.py installed >/dev/null
echo "1112 driving release ready: $release"
