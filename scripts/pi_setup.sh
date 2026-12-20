#!/usr/bin/env bash
# Raspberry Pi 5 (8 GB) host setup script for MineSetu hardware bringup.
# Actions:
#   1. Enables Pi 5 hardware UARTs in /boot/firmware/config.txt.
#   2. Removes kernel serial login console from /boot/firmware/cmdline.txt.
#   3. Installs udev symlink rules for /dev/rover_motion, /dev/rover_sense, and RPLIDAR /dev/ttyUSB0.
#   4. Adds the target user to the dialout group and configures ROS_DOMAIN_ID=8.
#   5. Installs an optional systemd unit (minesetu-rover.service) left DISABLED by default.
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "Run with sudo: sudo bash scripts/pi_setup.sh" >&2
  exit 1
fi

TARGET_USER="${SUDO_USER:-$(logname 2>/dev/null || echo ubuntu)}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

BOOT_CFG="/boot/firmware/config.txt"
BOOT_CMDLINE="/boot/firmware/cmdline.txt"

# 1. Enable Pi 5 UART0 (GPIO 14/15 -> /dev/ttyAMA0) and UART2 (GPIO 4/5 -> /dev/ttyAMA2)
if [[ -f "${BOOT_CFG}" ]]; then
  grep -q "^enable_uart=1" "${BOOT_CFG}" || echo "enable_uart=1" >> "${BOOT_CFG}"
  grep -q "^dtoverlay=uart0-pi5" "${BOOT_CFG}" || echo "dtoverlay=uart0-pi5" >> "${BOOT_CFG}"
  grep -q "^dtoverlay=uart2-pi5" "${BOOT_CFG}" || echo "dtoverlay=uart2-pi5" >> "${BOOT_CFG}"
  echo "[pi_setup] Updated ${BOOT_CFG} with Pi 5 UART overlays."
else
  echo "[pi_setup] Note: ${BOOT_CFG} not found on this machine; skipping boot UART overlay edits."
fi

# 2. Disable Linux serial console on ttyAMA0 / serial0 so UART framing is clean
if [[ -f "${BOOT_CMDLINE}" ]]; then
  cp "${BOOT_CMDLINE}" "${BOOT_CMDLINE}.bak"
  sed -i -E 's/console=(serial0|ttyAMA0|ttyS0),[0-9]+\s*//g' "${BOOT_CMDLINE}"
  systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null || true
  echo "[pi_setup] Disabled serial getty console in ${BOOT_CMDLINE}."
fi

# 3. Install udev rules for /dev/rover_motion and /dev/rover_sense
# Defaults bind Pi 5 on-header UART0 (ttyAMA0) -> rover_motion and UART2 (ttyAMA2) -> rover_sense.
# If connecting ESP32-S3 boards over USB-CDC/CP2102 instead, replace KERNEL matches with ATTRS{serial}=="<BOARD_SERIAL>".
UDEV_FILE="/etc/udev/rules.d/99-minesetu-rover.rules"
cat > "${UDEV_FILE}" <<'EOF'
# Board A (motion: MDDS5 + encoders + BNO085) — assumed Pi 5 UART0 (/dev/ttyAMA0)
SUBSYSTEM=="tty", KERNEL=="ttyAMA0", GROUP="dialout", MODE="0660", SYMLINK+="rover_motion"

# Board B (sensing: gas ADC + MCP9808 + 4x VL53L1X) — assumed Pi 5 UART2 (/dev/ttyAMA2)
SUBSYSTEM=="tty", KERNEL=="ttyAMA2", GROUP="dialout", MODE="0660", SYMLINK+="rover_sense"

# RPLIDAR A1 USB-UART bridge (CP210x 10c4:ea60)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", GROUP="dialout", MODE="0660"
EOF

udevadm control --reload-rules || true
udevadm trigger || true
echo "[pi_setup] Installed udev rules at ${UDEV_FILE}."

# 4. Add user to dialout group and set ROS_DOMAIN_ID=8
usermod -aG dialout "${TARGET_USER}"
ENV_SNIPPET="/etc/profile.d/minesetu_ros.sh"
cat > "${ENV_SNIPPET}" <<'EOF'
export ROS_DOMAIN_ID=8
EOF
chmod 0644 "${ENV_SNIPPET}"
echo "[pi_setup] Added ${TARGET_USER} to dialout and set ROS_DOMAIN_ID=8 in ${ENV_SNIPPET}."

# 5. Optional systemd service (installed DISABLED by default for bench safety)
SERVICE_FILE="/etc/systemd/system/minesetu-rover.service"
cat > "${SERVICE_FILE}" <<EOF
[Unit]
Description=MineSetu Hardware ROS 2 Bringup (disabled by default)
After=network.target

[Service]
Type=simple
User=${TARGET_USER}
Group=dialout
WorkingDirectory=${REPO_DIR}
Environment=ROS_DOMAIN_ID=8
ExecStart=/bin/bash ${REPO_DIR}/scripts/pi_run.sh
Restart=no

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload || true
systemctl disable minesetu-rover.service 2>/dev/null || true
echo "[pi_setup] Installed ${SERVICE_FILE} (disabled by default). Reboot Pi 5 to apply UART overlays."
