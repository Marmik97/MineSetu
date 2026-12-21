#!/usr/bin/env bash
# One-time setup on the Raspberry Pi 5 (Raspberry Pi OS Lite 64-bit). Run from the project folder:
#     bash scripts/setup_pi.sh            then start it by hand
#     bash scripts/setup_pi.sh --boot     also start AND RECORD by itself at every power-on
set -euo pipefail
cd "$(dirname "$0")/.."
REPO="$PWD"
sudo apt-get update
sudo apt-get install -y python3-venv v4l-utils
python3 -m venv .venv
.venv/bin/pip install -e "rover_core[rover]"
sudo usermod -aG dialout,video "$USER"
sudo cp scripts/99-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
[ -s .env ] || cp .env.example .env
if [ "${1:-}" = "--boot" ]; then
  sudo tee /etc/systemd/system/raw-rover.service >/dev/null <<UNIT
[Unit]
Description=RAW rover recorder and dashboard
After=multi-user.target

[Service]
User=$USER
WorkingDirectory=$REPO
ExecStart="$REPO/.venv/bin/python" -m dashboard.server --live --record --missions missions
KillSignal=SIGINT
TimeoutStopSec=40
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
UNIT
  sudo systemctl daemon-reload
  sudo systemctl enable raw-rover
  echo "Recording will start by itself at the next power-on. Undo: sudo systemctl disable --now raw-rover"
fi
echo "Done. Log out and in once (for USB access), then:"
echo "  .venv/bin/python -m dashboard.server --live --missions missions"
