#!/usr/bin/env bash
# Start the EXISTING simulation programs with the clean DDS settings. They are only executed, never modified.
#
#   tools/sim_up.sh receiver   Unity bridge: sim_bridge/run.sh (receiver.py, Socket.IO, no ROS) on port 4566 and
#                              tools/unity_ack_proxy.py on port 4567, the port Unity connects to
#                              (SIM_ACK_PROXY=0: receiver.py directly on 4567, as before)
#   tools/sim_up.sh nodes      sim_joystick / sim_lidar / sim_oak / sim_vesc: sim_bridge/run_sim_nodes.sh
#                              with ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1 and
#                              config:=src/clean_bringup/config/sim_sensors_clean.yaml
#   tools/sim_up.sh sensors    the same without sim_vesc (Unity "Real car model" + clean_sim/unity_vesc)
# Order (sim_bridge/README.md): receiver, nodes, then Unity "Connect". Ctrl+C stops each one.
# Run each in its own terminal. SIM_BRIDGE=<dir> overrides ~/project/F1tenth/sim_bridge.
set -uo pipefail
CLEAN_WS=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)
SIM_BRIDGE=${SIM_BRIDGE:-$HOME/project/F1tenth/sim_bridge}
what=${1:-}
[ $# -gt 0 ] && shift
domain=${CLEAN_DOMAIN_ID:-42}
localhost=${CLEAN_LOCALHOST_ONLY:-1}
base_env=("HOME=$HOME" "PATH=/usr/local/bin:/usr/bin:/bin")
for v in USER LOGNAME TERM LANG; do [ -n "${!v:-}" ] && base_env+=("$v=${!v}"); done

case $what in
  receiver)
    [ -f "$SIM_BRIDGE/run.sh" ] || { echo "ERROR: $SIM_BRIDGE/run.sh not found"; exit 1; }
    if pgrep -f 'receiver\.py' >/dev/null; then
      echo "receiver.py is already running:"; pgrep -af 'receiver\.py'; exit 2
    fi
    port=${SIM_UNITY_PORT:-4567}
    if [ "${SIM_ACK_PROXY:-1}" != 1 ]; then
      echo "[sim_up] receiver: $SIM_BRIDGE/run.sh on port $port (no ROS, no ack proxy)"
      exec env -i "${base_env[@]}" /bin/bash "$SIM_BRIDGE/run.sh" --port "$port" "$@"
    fi
    # Unity connects to $port = tools/unity_ack_proxy.py, which hands everything to receiver.py on $inner.
    # Without it every telemetry message that carries a camera image arrives about 60 ms late (see the proxy).
    inner=$((port - 1))
    echo "[sim_up] receiver: $SIM_BRIDGE/run.sh on port $inner (no ROS), Unity side: unity_ack_proxy on port $port"
    env -i "${base_env[@]}" /bin/bash "$SIM_BRIDGE/run.sh" --port "$inner" "$@" &
    receiver_pid=$!
    env -i "${base_env[@]}" /usr/bin/python3 -u "$CLEAN_WS/tools/unity_ack_proxy.py" "$port" "$inner" &
    proxy_pid=$!
    trap 'kill -INT "$receiver_pid" 2>/dev/null; kill "$proxy_pid" 2>/dev/null; wait' INT TERM EXIT
    wait "$receiver_pid" ;;
  nodes)
    [ -f "$SIM_BRIDGE/run_sim_nodes.sh" ] || { echo "ERROR: $SIM_BRIDGE/run_sim_nodes.sh not found"; exit 1; }
    # The sim nodes own ~/.cache/f1tenth-sim/*.sock: a second set (e.g. the team setup on domain 2) must stop first.
    running=$(pgrep -f 'sim_(lidar|oak|vesc|joystick)( |$)' || true)
    if [ -n "$running" ]; then
      echo "sim nodes are already running - stop them first:"
      for pid in $running; do
        d=$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p')
        echo "  PID $pid ROS_DOMAIN_ID=${d:-?}: $(tr '\0' ' ' < "/proc/$pid/cmdline" | cut -c1-100)"
      done
      exit 2
    fi
    cfg=$CLEAN_WS/src/clean_bringup/config/sim_sensors_clean.yaml
    mkdir -p "$CLEAN_WS/log/ros"
    echo "[sim_up] nodes: ROS_DOMAIN_ID=$domain ROS_LOCALHOST_ONLY=$localhost config:=$cfg"
    exec env -i "${base_env[@]}" "ROS_DOMAIN_ID=$domain" "ROS_LOCALHOST_ONLY=$localhost" \
         RMW_IMPLEMENTATION=rmw_fastrtps_cpp "ROS_LOG_DIR=$CLEAN_WS/log/ros" OPENBLAS_NUM_THREADS=1 \
         /bin/bash "$SIM_BRIDGE/run_sim_nodes.sh" "config:=$cfg" "$@" ;;
  sensors)
    # Like "nodes" but WITHOUT sim_vesc: for the Unity "Real car model", where clean_sim/unity_vesc
    # (./run_clean.sh sim drivers unity_car_model:=true) takes the VESC place.
    running=$(pgrep -f 'sim_(lidar|oak|vesc|joystick)( |$)' || true)
    if [ -n "$running" ]; then echo "sim nodes are already running - stop them first (PID $running)"; exit 2; fi
    cfg=$CLEAN_WS/src/clean_bringup/config/sim_sensors_clean.yaml
    mkdir -p "$CLEAN_WS/log/ros"
    echo "[sim_up] sensors (no sim_vesc): ROS_DOMAIN_ID=$domain ROS_LOCALHOST_ONLY=$localhost"
    pids=()
    trap 'kill -INT "${pids[@]}" 2>/dev/null; wait' INT TERM EXIT
    for script in run_joystick.sh run_lidar.sh run_oak.sh; do
      env -i "${base_env[@]}" "ROS_DOMAIN_ID=$domain" "ROS_LOCALHOST_ONLY=$localhost" \
          RMW_IMPLEMENTATION=rmw_fastrtps_cpp "ROS_LOG_DIR=$CLEAN_WS/log/ros" OPENBLAS_NUM_THREADS=1 \
          /bin/bash "$SIM_BRIDGE/$script" --ros-args --params-file "$cfg" &
      pids+=($!)
    done
    wait ;;
  *)
    sed -n '2,12p' "$0"; exit 1 ;;
esac
