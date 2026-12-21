# Raspberry Pi 5 Setup Log

All measured entries below were user-pasted on 12 Dec 2026. No passwords or Wi-Fi credentials are stored here.

1. **System & Access (MEASURED)**:
   - Board: Raspberry Pi 5, RAM 7.9 GiB, `aarch64`.
   - OS: Debian 13.8 (trixie), kernel `6.18.65+rpt-rpi-2712`.
   - Hostname: `rawrpi`, user: `pi`, SSH password login (bench only; to be replaced by SSH keys before leaving the bench).

2. **SD Card Verification (MEASURED)**:
   - Card 1 (256 GB label): `f3probe --destructive` reported counterfeit `"limbo"`, usable 58.22 GB of 250 GB announced. **REJECTED**.
   - Card 2 (32 GB): `f3probe --destructive` passed. **In use**.

3. **OS Flashing (MEASURED)**:
   - Raspberry Pi Imager 1.7.2 (Ubuntu package) lacked the Pi 5 device list and wrote empty `user-data` and `network-config`.
   - Raspberry Pi Imager 2.0.12 AppImage (run with `sudo`) worked and populated cloud-init files properly.

4. **System Updates, Locales & EEPROM (MEASURED)**:
   - `apt update && apt full-upgrade`: nothing to upgrade.
   - Locale warnings resolved by installing `locales-all`.
   - `rpi-eeprom-update -a` staged update; after reboot bootloader date = 2 Dec 2026 (previously 21 Jan 2026).

5. **Docker & ROS 2 Image (MEASURED)**:
   - Installed Debian package `docker.io`; added user `pi` to group `docker`.
   - `docker run hello-world` succeeded (`arm64v8`).
   - Pulled `ros:humble-ros-base` (723 MB).
   - Root partition: 29 G total, 20% used.

6. **ROS 2 Local & Laptop Link Tests (MEASURED)**:
   - Talker/listener inside the `ros:humble-ros-base` container on the Pi: OK (exit code 124 = expected timeout).
   - Pi container publishing on `ROS_DOMAIN_ID=8`, laptop (ROS 2 Humble) echoed the topic over the phone hotspot: OK.

7. **Thermals & Power Health (MEASURED)**:
   - Idle temperature: 50.5 C then 47.7 C WITHOUT cooler.
   - `vcgencmd get_throttled` = `0x0`.

8. **Pending**:
   - Active Cooler
   - RTC battery (ML2020)
   - `chrony` time sync
   - 5 V / 5 A robot power path
   - SSH keys (replace password login)
   - SD card image backup

9. **Chrony Installation & Config (MEASURED, 12 Dec 2026)**:
   - Installed `chrony 4.6.1` (`systemd-timesyncd` removed).
   - Shipped config lines kept: `pool 2.debian.pool.ntp.org iburst`, `rtcsync`, `makestep 1 3`, `driftfile`, `leapseclist`.
   - Install warning: `/var/log/chrony` missing (harmless unless chrony logging is enabled).

10. **Initial Chrony Tracking (MEASURED, 12 Dec 2026)**:
    - Right after install: tracking offset ~33 ms, skew `1000000 ppm` (just started; re-check later — UNVERIFIED that it settles).
    - Selected source: `ntp2.ggsrv.de`; root delay `0.38 s` over phone hotspot.

11. **Power-Cycle & RTC Test (MEASURED, 12 Dec 2026)**:
    - Shutdown, 30 s without power, no RTC battery fitted.
    - Boot logs stamped `17:40:31`; `chrony` reported `"System clock wrong by 684.6 s"` at `17:40:44` and stepped the clock at that moment (11 s after boot); real time then showed `17:52`.
    - Conclusion: no-battery cold boot starts from a STALE time (UNVERIFIED whether the stale time came from a saved file or the RTC).
    - `/dev/rtc0` = `rpi-rtc` exists. `hwclock` command is not installed (read via `/sys/class/rtc/rtc0/`).

12. **RPLIDAR A1 USB Check on Pi (MEASURED, 12 Dec 2026)**:
    - Adapter: CP2102 (`10c4:ea60`), driver `cp210x`, device `/dev/ttyUSB0`, group `dialout`.
    - Persistent path: `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`.
    - Plugged into USB port on bus 3 (blue USB 3 port).
    - Motor spins on plug-in; `vcgencmd get_throttled` = `0x0` while spinning.

13. **USB Serial Collision Risk Note (UNVERIFIED mitigation)**:
    - CP2102 serial string is `"0001"`; a second CP2102 adapter (e.g. servo bus) may produce the same `by-id` name.
    - Mitigation: map by USB port path (`/dev/serial/by-path/...`) or udev rule (UNVERIFIED).
