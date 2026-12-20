#!/usr/bin/env bash
# Launch Gazebo 3D GUI view for a world (optionally with Nav2 + RViz via watch_nav.sh, or --explore).
# Usage: bash tools/view3d.sh <world> [--nav] [--explore] [--seed N] [--gas] [--video] [--look] [--open-top] [extra args...]
# Examples:
#   bash tools/view3d.sh corridor_long
#   bash tools/view3d.sh mine_combined_video --nav --gas
#   bash tools/view3d.sh mine_combined_video --explore --gas --video --look
#   bash tools/view3d.sh mine_combined_video --look --open-top
#   bash tools/view3d.sh loop_s3 --nav
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: bash tools/view3d.sh <world> [--nav] [--explore] [--seed N] [--gas] [--video] [--look] [--open-top] [extra args...]" >&2
  exit 2
fi

RAW_WORLD="$1"
shift

WORLD_ID="${RAW_WORLD}"
WORLD_SEED="1"
if [[ "${RAW_WORLD}" =~ ^(.+)_s([0-9]+)$ ]]; then
  WORLD_ID="${BASH_REMATCH[1]}"
  WORLD_SEED="${BASH_REMATCH[2]}"
fi

WITH_NAV="false"
WITH_EXPLORE="false"
WITH_GAS="false"
WITH_VIDEO="false"
WITH_LOOK="false"
WITH_OPEN_TOP="false"
WITH_HW_PROFILE="false"
CONTROLLER="rpp"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --nav) WITH_NAV="true"; shift ;;
    --explore) WITH_EXPLORE="true"; shift ;;
    --gas) WITH_GAS="true"; shift ;;
    --video) WITH_VIDEO="true"; shift ;;
    --look) WITH_LOOK="true"; shift ;;
    --open-top) WITH_LOOK="true"; WITH_OPEN_TOP="true"; shift ;;
    --hw-profile) WITH_HW_PROFILE="true"; shift ;;
    --seed) WORLD_SEED="$2"; shift 2 ;;
    --controller) CONTROLLER="$2"; shift 2 ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [[ "${WITH_HW_PROFILE}" == "true" ]]; then
  WITH_LOOK="false"
  WITH_OPEN_TOP="false"
  EXTRA_ARGS+=("hw_profile:=true")
fi

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VIDEO_ARGS=()
if [[ "${WITH_VIDEO}" == "true" ]]; then
  VIDEO_ARGS+=("video_cam:=true" "gui_config:=${WS_DIR}/config/gui_video.config")
fi
LOOK_ARGS=()
if [[ "${WITH_LOOK}" == "true" ]]; then
  LOOK_ARGS+=("look:=true")
fi
if [[ "${WITH_OPEN_TOP}" == "true" ]]; then
  LOOK_ARGS+=("look_open_top:=true")
fi

if [[ "${WITH_EXPLORE}" == "true" ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  source "${WS_DIR}/install/setup.bash"
  set -u
  RVIZ_PGID=""
  cleanup_exp() {
    if [[ -n "${RVIZ_PGID}" ]]; then
      kill -INT "-${RVIZ_PGID}" 2>/dev/null || true
    fi
    python3 "${WS_DIR}/tools/simctl.py" clean >/dev/null 2>&1 || true
  }
  trap cleanup_exp EXIT INT TERM
  echo "=== Autonomous Exploration 3D View (${WORLD_ID}_s${WORLD_SEED}, gas=${WITH_GAS}, video=${WITH_VIDEO}, look=${WITH_LOOK}, open_top=${WITH_OPEN_TOP}) ==="
  echo "Finished when terminal logs 'Exploration state: returning -> done' (or: ros2 topic echo /exploration/state)."
  RVIZ_CFG="${WS_DIR}/install/rover_nav/share/rover_nav/rviz/explore.rviz"
  setsid rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true >/dev/null 2>&1 &
  RVIZ_PGID=$!
  ros2 launch rover_bringup full_nav.launch.py \
    world_id:="${WORLD_ID}" \
    world_seed:="${WORLD_SEED}" \
    controller:="${CONTROLLER}" \
    gui:=true \
    gas:="${WITH_GAS}" \
    explore:=true \
    workspace_dir:="${WS_DIR}" \
    "${VIDEO_ARGS[@]}" \
    "${LOOK_ARGS[@]}" \
    "${EXTRA_ARGS[@]}"
  exit 0
fi

if [[ "${WITH_NAV}" == "true" ]]; then
  if [[ "${WITH_GAS}" == "true" ]]; then
    EXTRA_ARGS+=("--gas")
  fi
  if [[ "${WITH_VIDEO}" == "true" ]]; then
    export VIDEO_CAM="true"
    export GUI_CONFIG="${WS_DIR}/config/gui_video.config"
  fi
  if [[ "${WITH_LOOK}" == "true" ]]; then
    export LOOK="true"
  fi
  if [[ "${WITH_OPEN_TOP}" == "true" ]]; then
    export LOOK_OPEN_TOP="true"
  fi
  exec env GUI=true bash "${WS_DIR}/tools/watch_nav.sh" \
    "${WORLD_ID}" "${WORLD_SEED}" "${CONTROLLER}" "${EXTRA_ARGS[@]}"
fi

set +u
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

cleanup() {
  python3 "${WS_DIR}/tools/simctl.py" clean >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

ros2 launch rover_bringup sim.launch.py \
  world_id:="${WORLD_ID}" \
  world_seed:="${WORLD_SEED}" \
  gui:=true \
  gas:="${WITH_GAS}" \
  workspace_dir:="${WS_DIR}" \
  "${VIDEO_ARGS[@]}" \
  "${LOOK_ARGS[@]}" \
  "${EXTRA_ARGS[@]}"
