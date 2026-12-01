#!/usr/bin/env bash
# One switch for the simulation: starts everything the Unity car needs, stops everything on Ctrl+C.
#
#   tools/sim_start.sh              Unity "Real Car Model" setup (default):
#                                     receiver + sim sensors (no sim_vesc) + unity_vesc + vesc_bridge, arm:=true
#   tools/sim_start.sh legacy       old setup: receiver + all four sim nodes (sim_vesc) + vesc_bridge
#   tools/sim_start.sh stop         stop whatever an earlier start left running
#   extra words are passed to the drivers launch, e.g.  tools/sim_start.sh arm:=false max_speed_mps:=0.5
#
# Can be run from any folder. Unity itself is not started: open the scene, press Play and Connect.
# With the default setup the F1TENTH Vehicle Controller must have "Real Car Model" ticked
# (with "legacy" it must be unticked) - the two do not mix.
set -uo pipefail
CLEAN_WS=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)
cd "$CLEAN_WS" || exit 1
LOGS=$CLEAN_WS/log/sim_start
PATTERN='receiver\.py|unity_ack_proxy\.py|sim_(lidar|oak|vesc|joystick)( |$)|f1tenth_sim_sensors|lib/clean_sim/unity_vesc|lib/clean_drivers/vesc_bridge|launch clean_bringup drivers'

stop_all() {
  local pids
  pids=$(pgrep -f "$PATTERN" || true)
  [ -z "$pids" ] && return 0
  kill -INT $pids 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    sleep 0.5
    pgrep -f "$PATTERN" >/dev/null || return 0
  done
  kill -TERM $(pgrep -f "$PATTERN") 2>/dev/null
  sleep 1
}

mode=unity
case ${1:-} in
  stop)   stop_all
          # An earlier sim_start.sh stops everything once more when it ends (its EXIT trap). Wait until it has gone,
          # or a simulation started right after this "stop" would lose its receiver to that trap.
          mine=$(ps -o pgid= -p $$ | tr -d ' ')
          for _ in $(seq 1 40); do
            ps -eo pgid=,args= | awk -v mine="$mine" '$1 != mine && /tools\/sim_start\.sh/ {found = 1} END {exit !found}' || break
            sleep 0.25
          done
          pgrep -af "$PATTERN" || echo "[sim_start] everything is stopped"; exit 0 ;;
  legacy) mode=legacy; shift ;;
  -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
esac
args=("$@")
[[ " ${args[*]:-} " == *" arm:="* ]] || args+=(arm:=true)

if pgrep -f "$PATTERN" >/dev/null; then
  echo "[sim_start] simulation processes are already running:"
  pgrep -af "$PATTERN" | cut -c1-110
  echo "[sim_start] stop them first:  tools/sim_start.sh stop"
  exit 2
fi
[ -f install/setup.bash ] || { echo "[sim_start] clean_ws is not built: ./build_clean.sh sim"; exit 1; }
mkdir -p "$LOGS"
trap 'echo; echo "[sim_start] stopping ..."; stop_all; echo "[sim_start] stopped. Logs: $LOGS"' EXIT
trap 'exit 0' INT TERM

echo "[sim_start] 1/3 receiver (Unity bridge, port 4567)        log: $LOGS/receiver.log"
setsid tools/sim_up.sh receiver > "$LOGS/receiver.log" 2>&1 &
sleep 2
if [ "$mode" = unity ]; then
  echo "[sim_start] 2/3 sim sensors: joystick, lidar, oak         log: $LOGS/sensors.log"
  setsid tools/sim_up.sh sensors > "$LOGS/sensors.log" 2>&1 &
  args=(unity_car_model:=true "${args[@]}")
  echo "[sim_start]     Unity: 'Real Car Model' must be ticked on the F1TENTH Vehicle Controller"
else
  echo "[sim_start] 2/3 sim nodes: joystick, lidar, oak, vesc     log: $LOGS/sensors.log"
  setsid tools/sim_up.sh nodes > "$LOGS/sensors.log" 2>&1 &
  echo "[sim_start]     Unity: 'Real Car Model' must NOT be ticked"
fi
sleep 5
if ! pgrep -f 'receiver\.py' >/dev/null; then
  echo "[sim_start] receiver did not start:"; tail -5 "$LOGS/receiver.log"; exit 1
fi
if ! pgrep -f 'sim_(lidar|oak|joystick)( |$)' >/dev/null; then
  echo "[sim_start] sim sensors did not start:"; tail -8 "$LOGS/sensors.log"; exit 1
fi
echo "[sim_start] 3/3 drivers: ${args[*]}"
echo "[sim_start] now in Unity: Play, then Connect (127.0.0.1:4567). Hold Q+E in the Game view = dead-man."
echo "[sim_start] Ctrl+C here stops everything."
./run_clean.sh sim drivers "${args[@]}"
