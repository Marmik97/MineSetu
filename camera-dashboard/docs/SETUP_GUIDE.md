# Setup guide — zero to running (for anyone doing this the first time)

Follow this top to bottom, in order. Don't skip a step because it looks obvious -- the steps are
numbered so you can tell Marmik/the team exactly where you're stuck ("I'm on step 7").

If a command fails twice in a row, **stop and paste the exact error** to the team chat instead of
guessing a fix. Most ESP32/Pi bring-up problems are one wrong pin number or one missed `sudo`, and
guessing usually wastes more time than asking.

---

## 0. What you need before you start

**Hardware**
- Raspberry Pi 5, 8 GB RAM, with a 32 GB+ microSD card
- A good 5 V / 5 A power supply for the Pi (the Pi 5 browns out on a weak supply much more
  easily than the Pi 4 did -- don't reuse an old Pi 3/4 charger)
- A laptop with an SD card reader (or USB adapter)
- ESP32 Dev Module board, micro-USB cable
- The sensors: MQ-4, MQ-7, AO-03 (O₂), MQ-136 (H₂S), MCP9808 (temperature), BNO085 (IMU)
- Motor drivers (Cytron MDD10A-style or BTS7960), the drive motors, wheel encoders
- Camera (Waveshare OV9781 or whatever the camera-duty bring-up settles on), with its own light
- Jumper wires, a breadboard or perfboard for the sensor wiring, a multimeter
- A physical E-stop switch wired in series with the motor power line (not just a software one)

**On your laptop before you touch the Pi**
- [Raspberry Pi Imager](https://www.raspberrypi.com/software/) installed
- An SSH client -- Windows 10/11 and Mac/Linux all have `ssh` built into their terminal already,
  you don't need to install PuTTY unless you want to
- The Arduino IDE (2.x) with ESP32 board support added (Tools -> Board -> Boards Manager, search
  "esp32", install the Espressif package), or `arduino-cli` if you prefer the command line
- This repo, downloaded or `git clone`d onto your laptop

---

## 1. Flash Raspberry Pi OS Lite (no laptop-Pi cable needed)

1. Put the microSD card in your laptop's reader.
2. Open Raspberry Pi Imager.
3. **Choose Device** -> Raspberry Pi 5.
4. **Choose OS** -> Raspberry Pi OS (other) -> **Raspberry Pi OS Lite (64-bit)**. Not the full
   desktop version -- we never need a screen on this Pi, Lite boots faster and uses less RAM.
5. **Choose Storage** -> pick your SD card. Double-check it's the SD card and not your laptop's
   own drive before continuing -- the imager will erase whatever you pick.
6. Click the gear icon / "Edit Settings" (in recent Imager versions this pops up automatically
   after you click Next) and set, **before writing**:
   - Hostname: something like `rawrpi` (so you can reach it as `rawrpi.local`)
   - Enable SSH -> **Use password authentication** (simplest for a first setup)
   - Username and password -- write these down, you'll need them every time you SSH in
   - Configure Wi-Fi: your network's SSID and password, and the right country code
   - Locale/timezone -- doesn't matter much, pick your own
7. Save, then **Write**. This takes a few minutes and verifies the write afterwards -- let it
   finish, don't eject early.
8. Put the SD card in the Pi, connect power. First boot takes 1-2 minutes (it's resizing the
   filesystem and applying your settings) -- the Pi may reboot once by itself during this. Give
   it genuinely 2 full minutes before assuming it's failed.

---

## 2. First SSH connection

On your laptop, open a terminal and run (replace with the hostname you set above):

```bash
ssh pi-username@rawrpi.local
```

- If you get "Could not resolve hostname", your router doesn't support `.local` names. Instead,
  find the Pi's IP address from your router's admin page (look for the hostname you set) and use
  `ssh pi-username@<that-ip-address>` instead.
- First connection asks you to confirm the host key -- type `yes`.
- Enter the password you set in the Imager.

You're now a shell on the Pi itself. Everything from here on runs **on the Pi**, inside this SSH
session, unless a step says "on your laptop".

Quick sanity check:
```bash
cat /etc/os-release       # should say Raspberry Pi OS, Debian 13 (trixie)
free -h                   # should show ~8 GB total memory
vcgencmd measure_temp     # idle temperature -- note this now, compare later under load
```
If settings such as Wi-Fi or the hostname were ignored, double check you
flashed with **Raspberry Pi Imager 2.0 or newer** -- 1.7.2 is known to silently write empty
`user-data`/`network-config` for this combination (see `docs/SETUP_PI.md`).

---

## 3. Get the code onto the Pi

Easiest: `git clone` it directly on the Pi (if the repo is on GitHub/GitLab and the Pi has
internet via Wi-Fi):
```bash
git clone <the repo URL> ~/mine-rover
cd ~/mine-rover
```

If it's not in git yet, copy it from your laptop instead (run this on your **laptop**, not the Pi):
```bash
scp -r /path/to/mine-rover pi-username@rawrpi.local:~/mine-rover
```

---

## 4. Install the recorder

On the **Pi**:
```bash
cd ~/mine-rover && bash scripts/setup_pi.sh
```
It installs Python packages into `.venv`, gives the ESP32 the fixed name `/dev/esp32` and creates `.env`.
Log out and in once afterwards. Add `--boot` later, once everything works, to record at every power-on.

---

## 5. Flash the ESP32 firmware

Do this from your **laptop**, with the Arduino IDE:

1. Plug the ESP32 into your laptop by USB.
2. Open `firmware/esp32_base/esp32_base.ino` in the Arduino IDE.
3. Tools -> Board -> pick "ESP32 Dev Module" (under the esp32 boards package).
4. Tools -> Port -> pick the port that appeared when you plugged in the ESP32 (on Windows it's a
   `COMx`, on Mac/Linux something like `/dev/cu.usbserial-...` or `/dev/ttyUSB0`).
5. Install the one library this sketch needs: Sketch -> Include Library -> Manage Libraries ->
   search "DHT sensor library" (by Adafruit) -> Install.
   **Note:** this firmware file currently still assumes the old sensor set (MQ-4/MQ-7/analog
   O2/PMS5003/DHT22/magnetometer) and has not yet been rewritten for the real sensors
   (MQ-4, MQ-7, AO-03, MQ-136, MCP9808, BNO085) -- see the open item at the bottom of this guide
   before you wire the new sensors in and expect the firmware to read them correctly.
6. Click Upload. Watch the bottom pane -- "Connecting..." dots that never finish usually mean you
   need to hold the ESP32's BOOT button while it says "Connecting", or pick a slower upload speed
   under Tools.
7. Once uploaded, open Tools -> Serial Monitor at 115200 baud. You should see `H,...` heartbeat
   lines appear about once a second -- that confirms the firmware is alive before you wire
   anything else to it.

---

## 6. Wire everything up

Follow `docs/WIRING.md` pin-for-pin. In short, in this order (power off between each change):

1. Motors + encoders first. Power the motor driver from the battery, **not** from the ESP32/Pi.
2. Confirm **one common ground** between the battery, both motor drivers, the Pi, the ESP32, and
   every sensor board. A missing ground link here is the single most common cause of "nothing
   works" on a first build -- check it with a multimeter (continuity beep) before powering on.
3. Gas/O2/H2S sensors onto their ADC pins (see the table -- they need their dividers/amplifiers
   wired as noted, don't connect a 5 V sensor output straight into an ESP32 ADC pin).
4. MCP9808 and BNO085 onto the shared I2C bus (pins 21/22).
5. The physical E-stop switch, in series with the motor power line -- test that flipping it
   actually cuts motor power with the battery connected and the ESP32 unplugged, before you ever
   trust the software E-stop.
6. The camera onto one of the Pi's USB ports.

For this bench firmware, plug the ESP32 into the Pi over USB for now. **Note:** the team's real
design (D17) puts the sensor MCU and the motor/safety MCU on separate boards talking to the Pi
over UART. That split isn't built yet, so USB is the working stopgap, not the final wiring.

Power everything on, plug the ESP32 into the Pi over USB, and check from the Pi:
```bash
ls -l /dev/ttyUSB* /dev/ttyACM*     # the ESP32 should show up as one of these
```
If nothing shows up, try a different USB cable first (a lot of micro-USB cables are charge-only,
no data lines) before suspecting the board itself.

---

## 7. Configure and calibrate

1. On the Pi, edit `.env`: `WHEEL_RADIUS_M`, `WHEEL_BASE_M`, `TICKS_PER_REV` and `CAMERA_HFOV_DEG`. They are
   guesses until you measure the rover. The wheel radius and ticks are also in the firmware: keep them equal.
2. The crack model is already in `models/`, copied with the project.
3. Calibrate in this order -- don't skip ahead, each step assumes the one before it is already
   good:
   - **Encoders**: push the rover 2 m in a straight line by hand, check the distance on
     the live page while recording reads about 2 m. If not, correct `WHEEL_RADIUS_M` or `TICKS_PER_REV`.
   - **Wheel base**: spin the rover in place 5 full turns by hand, adjust `WHEEL_BASE_M`
     until the rover's heading on the live map matches.
   - **Gas sensors**: burn in MQ-4/MQ-7/MQ-136 for 24 hours powered on before trusting any
     reading, then record R0 in clean air per `docs/WIRING.md`'s notes and the sensor datasheets.
   - **Camera**: measure the height of the lens above the floor and note it. The 3D map needs it.

---

## 8. First run

```bash
cd ~/mine-rover
.venv/bin/python -m dashboard.server --live --missions missions
```
Open `http://rawrpi.local:8080`. With the tracks **off the ground**, check the camera picture, the gas readings,
then the drive pad and **STOP**. Then click **New mission**, **Start recording**. `docs/SETUP_PI.md` lists the
files this writes and how to copy them to a laptop.

To stop cleanly: **Stop recording**, then Ctrl+C in the terminal, then flip the physical E-stop before touching the rover.

---

## Troubleshooting the first boot

| Symptom | Likely cause |
|---|---|
| Can't SSH in at all | Wrong password, or Wi-Fi details were wrong in the Imager -- re-flash with **Imager 2.0+** rather than fighting an older version (see step 2) |
| `f3probe` rejects your SD card | Buy from a different seller -- a card reporting more capacity than it has ("limbo"/fake) will corrupt data under load, don't try to "make it work" |
| ESP32 doesn't show up as `/dev/ttyUSB*` | Bad USB cable (no data lines), or a driver issue on first plug-in -- try `dmesg \| tail` right after plugging in |
| Two CP2102 USB-serial adapters both show the same `/dev/serial/by-id` name | Known collision risk (same adapter serial `"0001"`) -- use `/dev/serial/by-path/...` or add a udev rule instead of guessing which is which |
| One motor side runs backwards | Flip `L_INVERT`/`R_INVERT` in the firmware, don't rewire the motor leads |
| Gas readings are wild/negative | Sensors need their 24 h burn-in before any reading means anything, and the gas sensor hardware itself has not been checked on the bench yet -- don't trust a number from untracked wiring |
| Pi reboots under load | Weak power supply -- the Pi 5 needs a genuine 5 V/5 A supply, not a phone charger or an old Pi 4 PSU |

## Open items (not yet done, don't assume these work)

- **Firmware sensor code is still the old sensor set.** `firmware/esp32_base/esp32_base.ino`
  reads MQ-4/MQ-7/analog-O2/PMS5003/DHT22/magnetometer, not the real MQ-4/MQ-7/AO-03/MQ-136/
  MCP9808/BNO085 list. It needs rewriting (new I2C drivers for MCP9808 and BNO085, new ADC pins
  for the 4th gas channel) before the dashboard's gas readings mean anything on real hardware.
- **Two-MCU safety split isn't built yet (D17).** The real decision: **ESP32-S3 for sensors**,
  a separate **Shrike-Fi board for motors/ToF/safety**, both talking to the Pi over **UART, not
  USB**. Right now `esp32_base.ino` does motors and sensors on one board, and nothing on the rover
  stops it before an obstacle.
- **Arm-mounted camera close-up workflow isn't wired up.** The current code assumes a
  forward-facing camera; the "drive past -> stop -> arm close-up -> measure
  -> resume" flow for the real camera position is still a design item, not code yet (D19: gimbal
  dropped, the arm itself does the inspection motion).
- **Camera part number mismatch, unresolved.** An earlier camera-duty doc says Waveshare OV9781;
  `docs/team_notes/sensors.yaml` specs an OV9782. Confirm which is actually in hand before more
  get ordered -- this is a real discrepancy between two docs, not something I've resolved for you.
