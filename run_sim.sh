#!/usr/bin/env bash
# ==============================================================================
# run_sim.sh — Unified 4WIS/4WID Swerve LQR Workspace CLI & Control Panel Launcher
#
#   Usage:
#     ./run_sim.sh [OPTIONS] [ROS2_ARGS...]       Launch sim (standby) + open Web UI
#     ./run_sim.sh sim [OPTIONS] [ROS2_ARGS...]   Same as above
#     ./run_sim.sh web [OPTIONS]                  Launch standalone Web UI + open browser
#     ./run_sim.sh build [colcon args...]         Build swerve_lqr_controller (Release)
#     ./run_sim.sh test                           Run all C++ gtests
#     ./run_sim.sh env                            Show ROS 2 domain / discovery settings
#     source ./run_sim.sh                         Export ROS_DOMAIN_ID & discovery range
# ==============================================================================

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

if [[ "${BASH_SOURCE[0]}" != "${0}" ]]; then
  return 0
fi

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}/ros2_ws"

# ------------------------------------------------------------------------------
# ROS 2 Environment Helpers
# ------------------------------------------------------------------------------
find_ros_setup() {
  if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    echo "/opt/ros/${ROS_DISTRO}/setup.bash"
    return 0
  fi
  for distro in lyrical kilted jazzy humble; do
    if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
      echo "/opt/ros/${distro}/setup.bash"
      return 0
    fi
  done
  return 1
}

source_ros_base() {
  local ros_setup
  if ! ros_setup="$(find_ros_setup)"; then
    echo "Error: No ROS 2 setup.bash found under /opt/ros/ (checked lyrical, kilted, jazzy, humble)." >&2
    exit 1
  fi
  # shellcheck disable=SC1090
  source "${ros_setup}"
}

strip_ws_install_path() {
  [[ -z "${1:-}" ]] && return 0
  echo "$1" | tr ':' '\n' | grep -v "^${WS_DIR}/install" | paste -sd ':' - || true
}

source_workspace() {
  source_ros_base
  if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
  fi
}

# ------------------------------------------------------------------------------
# Port & Browser Helpers
# ------------------------------------------------------------------------------
check_or_replace_port() {
  local port="$1"
  local replace="$2"
  command -v ss >/dev/null 2>&1 || return 0

  local lines pids
  lines="$(ss -ltnpH "sport = :${port}" 2>/dev/null || true)"
  [[ -z "${lines}" ]] && return 0

  pids="$(echo "${lines}" | grep -oE 'pid=[0-9]+' | cut -d= -f2 | sort -u || true)"
  if [[ "${replace}" == "true" && -n "${pids}" ]]; then
    local pid cmd
    for pid in ${pids}; do
      cmd="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null || true)"
      if [[ "${cmd}" == *"swerve_web_node"* ]]; then
        echo "[run_sim] Replacing earlier swerve_web_node (PID ${pid}) on port ${port}..."
        kill -INT "${pid}" 2>/dev/null || true
        for _ in $(seq 1 25); do
          kill -0 "${pid}" 2>/dev/null || break
          sleep 0.1
        done
        kill -0 "${pid}" 2>/dev/null && kill -KILL "${pid}" 2>/dev/null || true
      fi
    done
    lines="$(ss -ltnpH "sport = :${port}" 2>/dev/null || true)"
    [[ -z "${lines}" ]] && return 0
  fi

  echo "" >&2
  echo "Error: TCP port ${port} is already in use." >&2
  for pid in ${pids}; do
    local cmd
    cmd="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null || echo '?')"
    echo "  Held by PID ${pid}: ${cmd}" >&2
  done
  echo "  Tip: stop the existing panel with './run_sim.sh --replace' or pick another port with '--port $((port + 1))'." >&2
  exit 1
}

OPEN_PID=""
cleanup() {
  if [[ -n "${OPEN_PID}" ]] && kill -0 "${OPEN_PID}" 2>/dev/null; then
    kill "${OPEN_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

open_browser_when_ready() {
  local url="$1"
  local port="$2"

  if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    echo "[run_sim] Headless session detected — open ${url} manually in your browser."
    return 0
  fi

  local check_url="http://127.0.0.1:${port}/api/state"
  for _ in $(seq 1 60); do
    if command -v curl >/dev/null 2>&1; then
      curl -fsS --max-time 1 "${check_url}" >/dev/null 2>&1 && break
    elif command -v python3 >/dev/null 2>&1; then
      python3 -c "import urllib.request; urllib.request.urlopen('${check_url}', timeout=1)" >/dev/null 2>&1 && break
    else
      sleep 2
      break
    fi
    sleep 0.25
  done

  if command -v xdg-open >/dev/null 2>&1; then
    nohup xdg-open "${url}" >/dev/null 2>&1 &
  elif command -v sensible-browser >/dev/null 2>&1; then
    nohup sensible-browser "${url}" >/dev/null 2>&1 &
  elif command -v google-chrome >/dev/null 2>&1; then
    nohup google-chrome "${url}" >/dev/null 2>&1 &
  elif command -v firefox >/dev/null 2>&1; then
    nohup firefox "${url}" >/dev/null 2>&1 &
  else
    echo "[run_sim] No desktop browser launcher found — open ${url} manually."
    return 0
  fi
  echo "[run_sim] Opened Robot Control Panel -> ${url}"
}

# ------------------------------------------------------------------------------
# Subcommands
# ------------------------------------------------------------------------------
cmd_help() {
  cat <<'EOF'
4WIS/4WID Swerve LQR — Unified Workspace CLI (run_sim.sh)

Usage:
  ./run_sim.sh [OPTIONS] [ROS2_LAUNCH_ARGS...]      Launch simulation (Standby) & auto-open Web UI
  ./run_sim.sh sim [OPTIONS] [ROS2_LAUNCH_ARGS...]  Same as default launch
  ./run_sim.sh web [OPTIONS]                        Launch standalone Web Control Panel
  ./run_sim.sh build [colcon args...]               Build swerve_lqr_controller (Release)
  ./run_sim.sh test                                 Run all 160 C++ gtests
  ./run_sim.sh env                                  Print ROS_DOMAIN_ID & discovery range
  source ./run_sim.sh                               Export ROS 2 environment into current shell

Launch Options:
  --build         Build swerve_lqr_controller before launching
  --replace       Stop an earlier swerve_web_node holding the target port
  --auto-start    Start driving immediately instead of waiting in Standby
  --rviz          Also launch external desktop RViz2 window (Web-RViz is embedded by default)
  --no-rviz       Disable external desktop RViz2 window (default)
  --web-only      Launch standalone Web Control Panel (web_app.launch.py)
  --port PORT     Web UI TCP port (default: 8080)
  --host HOST     Web UI bind IPv4 address (default: 0.0.0.0)
  --no-browser    Do not automatically open the Web UI in the browser
  -h, --help      Show this help message

Examples:
  ./run_sim.sh
  ./run_sim.sh --replace preset:=figure8 heading_mode:=crab run_mode:=loop
  ./run_sim.sh --no-rviz preset:=slalom
  ./run_sim.sh --build --port 8081
  ./run_sim.sh web --port 8080
  ./run_sim.sh test
EOF
}

cmd_build() {
  echo "========================================================================"
  echo "  BUILDING swerve_lqr_controller (Release)"
  echo "========================================================================"
  source_ros_base
  for var_name in CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH; do
    [[ -z "${!var_name:-}" ]] && continue
    export "${var_name}=$(strip_ws_install_path "${!var_name}")"
  done
  (cd "${WS_DIR}" && colcon build --packages-select swerve_lqr_controller --cmake-args -DCMAKE_BUILD_TYPE=Release "$@")
  echo "========================================================================"
  echo "  Build completed successfully!"
  echo "========================================================================"
}

cmd_test() {
  source_workspace
  (cd "${WS_DIR}" && colcon test --packages-select swerve_lqr_controller --event-handlers console_direct+ && colcon test-result --verbose)
}

cmd_env() {
  echo "export ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  echo "export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE}"
}

cmd_launch() {
  local web_only="$1"
  shift

  local web_port="${SWERVE_WEB_PORT:-8080}"
  local web_host="0.0.0.0"
  local use_rviz="false"
  local start_paused="true"
  local auto_open="true"
  local force_build="false"
  local replace_old="false"
  local extra_args=()

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --build)        force_build="true"; shift ;;
      --replace)      replace_old="true"; shift ;;
      --auto-start)   start_paused="false"; shift ;;
      --rviz)         use_rviz="true"; shift ;;
      --no-rviz)      use_rviz="false"; shift ;;
      --web-only)     web_only="true"; shift ;;
      --no-browser)   auto_open="false"; shift ;;
      --port)         [[ $# -ge 2 ]] || { echo "Error: --port requires a value" >&2; exit 1; }; web_port="$2"; shift 2 ;;
      --host)         [[ $# -ge 2 ]] || { echo "Error: --host requires a value" >&2; exit 1; }; web_host="$2"; shift 2 ;;
      -h|--help)      cmd_help; exit 0 ;;
      web_port:=*)    web_port="${1#web_port:=}"; shift ;;
      web_host:=*)    web_host="${1#web_host:=}"; shift ;;
      use_rviz:=*)    use_rviz="${1#use_rviz:=}"; shift ;;
      open_browser:=*) auto_open="${1#open_browser:=}"; shift ;;
      start_paused:=*) start_paused="${1#start_paused:=}"; shift ;;
      *)              extra_args+=("$1"); shift ;;
    esac
  done

  if [[ "${use_rviz}" == "true" && -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    use_rviz="false"
    echo "[run_sim] No graphical display detected -> disabling external desktop RViz2 (Web-RViz remains active)"
  fi

  if [[ "${force_build}" == "true" || ! -f "${WS_DIR}/install/setup.bash" ]]; then
    cmd_build
  fi

  source_workspace
  check_or_replace_port "${web_port}" "${replace_old}"

  local url="http://localhost:${web_port}"
  if [[ "${auto_open}" == "true" ]]; then
    open_browser_when_ready "${url}" "${web_port}" &
    OPEN_PID=$!
  fi

  echo "========================================================================"
  echo "  4WIS/4WID SWERVE LQR — ROBOT CONTROL PANEL"
  echo "  Web UI : ${url}  (ROS_DOMAIN_ID=${ROS_DOMAIN_ID})"
  if [[ "${web_only}" == "true" ]]; then
    echo "  Mode   : Standalone Web Panel (web_app.launch.py)"
  else
    echo "  Mode   : Full Simulation (Web-RViz=enabled, Desktop-RViz2=${use_rviz}, Standby=${start_paused})"
  fi
  echo "========================================================================"

  if [[ "${web_only}" == "true" ]]; then
    ros2 launch swerve_lqr_controller web_app.launch.py \
      "web_host:=${web_host}" \
      "web_port:=${web_port}" \
      "open_browser:=false" \
      "${extra_args[@]}"
  else
    ros2 launch swerve_lqr_controller simulation.launch.py \
      "use_rviz:=${use_rviz}" \
      "use_web:=true" \
      "start_paused:=${start_paused}" \
      "web_host:=${web_host}" \
      "web_port:=${web_port}" \
      "open_browser:=false" \
      "${extra_args[@]}"
  fi
}

# Dispatch subcommands (bare ./run_sim.sh defaults to launching sim + Web UI)
case "${1:-}" in
  build)          shift; cmd_build "$@" ;;
  test)           shift; cmd_test "$@" ;;
  env)            cmd_env ;;
  help|-h|--help) cmd_help ;;
  sim)            shift; cmd_launch "false" "$@" ;;
  web)            shift; cmd_launch "true" "$@" ;;
  *)              cmd_launch "false" "$@" ;;
esac
