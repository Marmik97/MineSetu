#!/usr/bin/env bash
# User visual nav runner (LAPTOP ONLY — never run RViz on the robot SBC).
# Usage: bash tools/watch_nav.sh <world_id> <seed> <controller> [extra nav_test.py args...]
# Set GUI=false for headless verification (skips Gazebo GUI and RViz).
set -euo pipefail

if [[ $# -lt 3 ]]; then
  echo "Usage: bash tools/watch_nav.sh <world_id> <seed> <controller> [extra nav_test.py args...]" >&2
  exit 2
fi

WORLD_ID="$1"
WORLD_SEED="$2"
CONTROLLER="$3"
shift 3

GUI="${GUI:-true}"
GAS="${GAS:-false}"
VIDEO_CAM="${VIDEO_CAM:-false}"
LOOK="${LOOK:-false}"
LOOK_OPEN_TOP="${LOOK_OPEN_TOP:-false}"
GUI_CONFIG="${GUI_CONFIG:-}"
for arg in "$@"; do
  [[ "${arg}" == "--gas" ]] && GAS="true"
done
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

TS="$(date -u +%Y%m%d_%H%M%S)"
RUN_DIR="${WS_DIR}/runs/watch_${WORLD_ID}_s${WORLD_SEED}_${CONTROLLER}_${TS}"
mkdir -p "${RUN_DIR}"

SIM_PGID=""
RVIZ_PGID=""
cleanup() {
  for pg in "${RVIZ_PGID}" "${SIM_PGID}"; do
    if [[ -n "${pg}" ]]; then
      kill -INT "-${pg}" 2>/dev/null || true
      sleep 2
      kill -TERM "-${pg}" 2>/dev/null || true
      sleep 1
      kill -KILL "-${pg}" 2>/dev/null || true
    fi
  done
  python3 "${WS_DIR}/tools/simctl.py" clean >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

setsid ros2 launch rover_bringup full_nav.launch.py \
  world_id:="${WORLD_ID}" world_seed:="${WORLD_SEED}" \
  controller:="${CONTROLLER}" gui:="${GUI}" gas:="${GAS}" \
  video_cam:="${VIDEO_CAM}" look:="${LOOK}" look_open_top:="${LOOK_OPEN_TOP}" \
  gui_config:="${GUI_CONFIG}" \
  gas_csv_path:="${RUN_DIR}/gas_sim.csv" \
  workspace_dir:="${WS_DIR}" >"${RUN_DIR}/sim.log" 2>&1 &
SIM_PGID=$!

if [[ "${GUI}" == "true" ]]; then
  RVIZ_CFG="${WS_DIR}/install/rover_nav/share/rover_nav/rviz/nav.rviz"
  setsid rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true >"${RUN_DIR}/rviz.log" 2>&1 &
  RVIZ_PGID=$!
fi

RC=0
python3 "${WS_DIR}/tools/nav_test.py" \
  --world-id "${WORLD_ID}" \
  --world-seed "${WORLD_SEED}" \
  --controller "${CONTROLLER}" \
  --no-launch \
  --run-dir "${RUN_DIR}" \
  "$@" || RC=$?

if [[ -f "${RUN_DIR}/summary.txt" ]]; then
  echo "=== NAV RESULT SUMMARY ==="
  cat "${RUN_DIR}/summary.txt"
fi
exit "${RC}"
