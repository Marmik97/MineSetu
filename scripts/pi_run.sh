#!/usr/bin/env bash
# Launch the MineSetu hardware ROS 2 stack on Raspberry Pi 5 (native Humble or inside Docker).
# Usage:
#   bash scripts/pi_run.sh                       # driver + EKF + LiDAR + gas screening (motors disarmed)
#   bash scripts/pi_run.sh nav:=true             # + slam_toolbox + Nav2 + cliff guard
#   bash scripts/pi_run.sh nav:=true explore:=true
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-8}"
export ROVER_WS="${ROVER_WS:-${REPO_DIR}}"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${REPO_DIR}/install/setup.bash" ]]; then
  source "${REPO_DIR}/install/setup.bash"
else
  echo "[pi_run] Building hardware packages (marking Gazebo packages COLCON_IGNORE)..."
  touch "${REPO_DIR}/src/sim_gz/COLCON_IGNORE" "${REPO_DIR}/src/rover_worlds/COLCON_IGNORE"
  (cd "${REPO_DIR}" && colcon build --symlink-install)
  source "${REPO_DIR}/install/setup.bash"
fi
set -u

for dev in /dev/rover_motion /dev/rover_sense; do
  if [[ ! -e "${dev}" ]]; then
    echo "[pi_run] WARNING: ${dev} does not exist yet (base_driver will wait and auto-connect when ready)." >&2
  fi
done

echo "[pi_run] Starting rover_hw_bringup/hw.launch.py on ROS_DOMAIN_ID=${ROS_DOMAIN_ID} (motors stay DISARMED until /arm service call)..."
exec ros2 launch rover_hw_bringup hw.launch.py workspace_dir:="${REPO_DIR}" "$@"
