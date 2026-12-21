# Hardware State (STATE_HW)

- **Worktree**: `~/rover_ws_hw` on branch `hw`
- **Base commit**: `a60f97aefbdb2b627f960b5119666af07ec570a8` (from `main`)
- **Current phase**: H1 mostly done (H1.0 worktree/docs/scripts + H1.1 chrony, RTC & lidar USB findings)
- **Next**: H2.1 (RPLIDAR in Docker, `/scan` test)

## VERIFIED (measured)

All entries below were measured on the bench and user-pasted on 12 Dec 2026 (see `SETUP_LOG_PI.md`).

| Item | Measured Value | Status |
|---|---|---|
| Compute board | Raspberry Pi 5, 7.9 GiB RAM, `aarch64` | VERIFIED |
| Host OS / kernel | Debian 13.8 trixie, `6.18.65+rpt-rpi-2712` | VERIFIED |
| Hostname / user | `rawrpi` / `pi` (SSH password login, bench only) | VERIFIED |
| Bootloader EEPROM | Updated 21 Jan 2026 -> 2 Dec 2026 | VERIFIED |
| SD card (Card 2, 32 GB) | `f3probe --destructive` passed; root 29 G, 20% used | VERIFIED |
| SD card (Card 1, 256 GB) | `f3probe` counterfeit "limbo" (58.22 GB / 250 GB) | REJECTED |
| ROS container | `docker.io`, `hello-world` (`arm64v8`), `ros:humble-ros-base` (723 MB); local talker/listener OK (exit 124) | VERIFIED |
| Laptop link on domain 8 | Pi container (`ROS_DOMAIN_ID=8`) -> laptop Humble over hotspot OK | VERIFIED |
| `chrony` time sync | `chrony 4.6.1` installed (`systemd-timesyncd` removed); `makestep 1 3`, `rtcsync`; cold-boot step +684.6 s in 11 s; `/dev/rtc0` = `rpi-rtc` | VERIFIED |
| Lidar enumerates on Pi | RPLIDAR A1 CP2102 (`10c4:ea60`, `cp210x`), `/dev/ttyUSB0`, bus 3, group `dialout`, motor spins, `get_throttled=0x0` | VERIFIED |
| Thermals & throttle | Idle 50.5 C -> 47.7 C without cooler; `get_throttled=0x0` | VERIFIED |

## UNVERIFIED / pending

- Active Cooler (not yet installed)
- ML2020 RTC battery (recommended per HD8, not yet fitted)
- 5 V / 5 A robot power path
- SSH keys (replace password login before leaving the bench)
- SD card image backup
- Re-check `chronyc` skew (initial 1000000 ppm right after install; UNVERIFIED that it settles)
- H2.1 written, bench pending (RPLIDAR A1 Docker image & `/scan_raw` scripts ready; awaiting Pi bench run)
- Clock gate script (H9, per HD7)
- CP2102 USB port-path / udev mapping (serial `"0001"` collision risk with a second CP2102)
- Remaining rover hardware specs in `INVENTORY.md`

## Open items

- Fill remaining `UNKNOWN` entries in `docs/hardware/INVENTORY.md` during H0.
- Complete H2.1: RPLIDAR A1 bring-up inside Docker on `ROS_DOMAIN_ID=8` (`/scan` test).
- Re-check `chronyc tracking` skew after warm-up.
- Implement clock gate launch script in H9 (HD7).
- Replace SSH password login with SSH keys before leaving the bench.
- Revisit `docker.io` vs Docker CE before moving from bench to robot (HD3).
