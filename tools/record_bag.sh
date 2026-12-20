#!/usr/bin/env bash
# Record hardware sensor, odometry, SLAM, Nav2, cliff-guard, and gas topics to a timestamped rosbag2.
# Usage: bash tools/record_bag.sh [output_dir]
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TS="$(date -u +%Y%m%d_%H%M%S)"
OUT_DIR="${1:-${WS_DIR}/logs/bag_hw_${TS}}"
mkdir -p "$(dirname "${OUT_DIR}")"

echo "Recording hardware telemetry bag to ${OUT_DIR} (Ctrl-C to stop)..."
exec ros2 bag record -o "${OUT_DIR}" \
  /tf \
  /tf_static \
  /odom \
  /wheel/odom \
  /odom/zero_vel \
  /odom/diagnostics \
  /odometry/filtered \
  /imu/data \
  /imu/bias_ready \
  /imu/gyro_bias \
  /battery \
  /scan_raw \
  /scan \
  /tof/cliff_left \
  /tof/cliff_right \
  /tof/fwd_left \
  /tof/fwd_right \
  /cliff_detected \
  /cliff_distance \
  /cliff_points \
  /cmd_vel_in \
  /cmd_vel_nav \
  /map \
  /plan \
  /exploration/state \
  /exploration/stats \
  /exploration/path \
  /hw/enc_raw \
  /hw/gas_raw \
  /hw/link_metrics \
  /gas/mq4_v \
  /gas/mq7_v \
  /gas/mq136_v \
  /gas/ao03_ma \
  /gas/temp \
  /gas/flags \
  /gas/map/ch4 \
  /gas/map/co \
  /gas/map/h2s \
  /gas/map/o2 \
  /events \
  /diagnostics
