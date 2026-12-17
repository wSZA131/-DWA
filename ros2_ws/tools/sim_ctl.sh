#!/usr/bin/env bash
# Start/stop the Gazebo simulation in its own process group.
#
#   tools/sim_ctl.sh start <scenario> [params_file] [x y yaw]
#   tools/sim_ctl.sh stop
#   tools/sim_ctl.sh status
#
# Running it in a dedicated session is important: a stale robot_state_publisher
# or odom_tf_broadcaster left over from a previous run corrupts the TF tree of
# the next one (two authorities for the same transform).

set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PIDFILE="/tmp/adaptive_dwa_sim.pid"
LOGFILE="/tmp/adaptive_dwa_sim.log"
DOMAIN="${ROS_DOMAIN_ID:-47}"

start() {
  local world="${1:-open_hall}"
  local params="${2:-}"
  local x="${3:-}"
  local y="${4:-}"
  local yaw="${5:-}"
  stop >/dev/null 2>&1

  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${ROOT}/install/setup.bash"
  export ROS_DOMAIN_ID="${DOMAIN}"

  local args=(world:="${world}" headless:=true rviz:=false)
  [[ -n "${params}" ]] && args+=(params_file:="${params}")
  [[ -n "${x}" ]] && args+=(x:="${x}")
  [[ -n "${y}" ]] && args+=(y:="${y}")
  [[ -n "${yaw}" ]] && args+=(yaw:="${yaw}")

  setsid ros2 launch adaptive_dwa_bringup simulation.launch.py "${args[@]}" \
    > "${LOGFILE}" 2>&1 < /dev/null &
  echo $! > "${PIDFILE}"
  echo "started world=${world} pid=$(cat "${PIDFILE}") log=${LOGFILE} domain=${DOMAIN}"
}

stop() {
  if [[ -f "${PIDFILE}" ]]; then
    local pid
    pid="$(cat "${PIDFILE}")"
    if kill -0 "${pid}" 2>/dev/null; then
      kill -TERM -- "-${pid}" 2>/dev/null
      sleep 2
      kill -KILL -- "-${pid}" 2>/dev/null
    fi
    rm -f "${PIDFILE}"
  fi
  pkill -f "adaptive_dwa_nav/install" 2>/dev/null
  # Kill every generated world, including scenarios added after this script was
  # written (open_hall, narrow_corridor, intersection, dense_obstacles, ...).
  pkill -f "adaptive_dwa_bringup/worlds/.*\.sdf" 2>/dev/null
  pkill -f "robot_state_publisher" 2>/dev/null
  pkill -f "adaptive_dwa_eval" 2>/dev/null
  return 0
}

status() {
  if [[ -f "${PIDFILE}" ]] && kill -0 "$(cat "${PIDFILE}")" 2>/dev/null; then
    echo "running pid=$(cat "${PIDFILE}")"
  else
    echo "stopped"
  fi
}

case "${1:-}" in
  start) shift; start "$@" ;;
  stop) stop ;;
  status) status ;;
  *) echo "usage: $0 {start <scenario> [params] [x y yaw]|stop|status}"; exit 1 ;;
esac
