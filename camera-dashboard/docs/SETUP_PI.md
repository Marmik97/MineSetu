# Recording on the Raspberry Pi

The Pi reads the USB camera and the ESP32 directly (no ROS, no Docker) and writes everything to
its SD card. The dashboard runs in the same program.

## Set up once

1. Flash **Raspberry Pi OS Lite 64-bit** with Raspberry Pi Imager 2.0 or newer (1.7.2 wrote empty
   settings on the team's card). Test the card first with `f3probe --destructive`, which erases it:
   the team's 256 GB card was a fake.
2. Pack and copy the project **in PowerShell on the laptop** (the prompt starts with `PS C:\`, not `pi@rawrpi`),
   from the project folder:
   ```powershell
   tar --exclude="./missions" --exclude="./preds*" --exclude="./eval_vis*" --exclude="__pycache__" --exclude="./.env" -czf ..\mine-rover-pi.tar.gz .
   scp ..\mine-rover-pi.tar.gz pi@rawrpi.local:mine-rover.tar.gz
   ```
   Then on the Pi (`ssh pi@rawrpi.local`):
   ```bash
   mkdir -p ~/mine-rover && tar -xzf ~/mine-rover.tar.gz -C ~/mine-rover
   ```
   and the setup:
   ```bash
   cd ~/mine-rover && bash scripts/setup_pi.sh
   ```
   With `--boot` it also starts and records by itself at every power-on.
3. Plug in the USB camera and the ESP32. Log out and in once.
4. Put the real wheel radius, wheel base and encoder ticks in `.env`. The numbers there are guesses,
   and the recorded distance and route depend on them.

## Record

```bash
.venv/bin/python -m dashboard.server --live --missions missions
```
Open `http://rawrpi.local:8080` and click **New mission**, then **Start recording**. Add `--record` to
start recording at once. Stop on the dashboard, or with Ctrl+C: both close the files properly. The
dashboard has no login, so use it only on the rover's own Wi-Fi.

Each run is one folder in `missions/`:

| File | What is in it |
|---|---|
| `video.mkv` | Camera video, 1280x800, 15 frames a second |
| `video_frames.csv` | Exact time of every video frame |
| `sensors.csv` | Every reading from the ESP32 (2 a second): gas, temperature, humidity, dust, heading, encoder ticks, position, faults |
| `system.csv` | The Pi, every 2 s: CPU temperature, load, speed, memory, free space, fan, supply voltage, low voltage / throttling, video frames lost |
| `path.csv`, `env.csv`, `detections/`, `map.*` | What the dashboard shows: route, gas along the route, crack photos, the ground driven over |

* Every CSV starts with `timestamp` (date and time) and `t` (the same moment in seconds), from one clock,
  so rows of different files match. An empty cell means "no reading", never zero.
* **Power cut:** the files stay readable; expect to lose the last few seconds.
* **Card almost full** (under `MIN_FREE_GB`): the video stops, the CSV files go on, the dashboard says so.
* **Wrong date:** without a clock battery or internet the Pi starts with an old date. Times inside a
  run still match each other. If the Pi learned the right time during the run, `mission.json` has
  `clock_correction_s`: add it to every time.

## Get the data and make the 3D map

The card's main partition is ext4, which Windows cannot open. Copy over Wi-Fi, on the laptop:
```bash
scp -r pi@rawrpi.local:~/mine-rover/missions/<run> missions/
```
Then start the dashboard on the laptop, open the mission and click **Make 3D map**. The result is a new
mission with walls, cracks in place and the gas readings along the route. The recording is kept.

## If something is missing

| Problem | Check |
|---|---|
| No camera picture | `v4l2-ctl --list-devices`, then `CAMERA_SOURCE` in `.env` (0, 1 or `/dev/video2`). Ribbon-cable (CSI) cameras are not supported, only USB |
| No sensor readings | `ls -l /dev/esp32 /dev/ttyUSB* /dev/ttyACM*`, then `ESP32_PORT` in `.env` |
| `video_dropped` keeps rising | The card or CPU is too slow: lower `CAMERA_FPS`, or set `CRACK_EVERY_S=0` |
| `undervoltage` is 1 | Power supply or cable too weak: the Pi 5 needs 5 V, 5 A |

The service's messages: `journalctl -u raw-rover -e`. Bench history: `docs/team_notes/`.
