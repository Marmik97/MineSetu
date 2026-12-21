# Hardware Decisions (DECISIONS_HW)

- **HD1**: Hardware work lives in git worktree `~/rover_ws_hw` on branch `hw` (Option A); touches only `hw_bridge/`, `firmware/`, `docs/hardware/`, `config/hw/`, `docker/`.
- **HD2**: Host OS: Raspberry Pi OS Lite 64-bit (Debian 13 trixie). ROS 2 runs only inside Docker.
- **HD3**: ROS 2 Humble arm64 in Docker (`ros:humble-ros-base`); host Docker from Debian package `docker.io` for bench work (revisit before the robot).
- **HD4**: `ROS_DOMAIN_ID`: sim = `7`, hardware = `8`.
- **HD5**: Flash only with Raspberry Pi Imager >= 2.0 (v1.7.2 silently ignored customisation on the trixie cloud-init image). Always check bootfs `user-data`/`network-config` before first boot.
- **HD6**: Every SD card is tested with `f3probe --destructive` before use. A 256 GB card was counterfeit and is rejected.
- **HD7**: Clock gate. The autonomy launch runs `chronyc waitsync <N> 0.1` with a TIMEOUT (config value, default 60 s, in `config/hw/` later) before starting ROS. On success, `clock_status=ntp`. On timeout it CONTINUES (no network underground; it must never block the rover) with `clock_status=rtc` if the RTC held a plausible time (battery fitted), else `unsynced`. `manifest.json` and `/events` record `clock_status` and the boot time. Script is built in H9.
- **HD8**: RTC battery (Panasonic ML2020 holder+cell) is RECOMMENDED, not compulsory. Without it, absolute log timestamps are wrong after offline boots; time within a run stays consistent (monotonic clock). Every run also gets a run counter so order is never ambiguous.
- **HD9**: `chrony` replaces `systemd-timesyncd` on the Pi. Config kept as shipped (`makestep 1 3`, `rtcsync`): the clock may step only during the first 3 updates after boot, then slews. Nothing in ROS may start before that window ends (see HD7).
