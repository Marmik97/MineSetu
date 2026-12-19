#!/usr/bin/env python3
"""Safe simulation process-group controller (setsid + trap cleanup + pgrep verification + summary writer)."""

import argparse
import atexit
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Iterator, TextIO

STRAY_PATTERNS = (
    "ign gazebo",
    "ruby.*ign",
    "async_slam_toolbox",
    "ekf_node",
    "parameter_bridge",
    "scan_mask_node",
    "robot_state_publisher",
    "odom_to_tf",
    "cmd_vel_relay",
    "sensor_cov_adapter",
    "tof_adapter",
    "gt_pose_relay",
    "component_container",
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "lifecycle_manager",
    "rviz2",
)

_ACTIVE_PROCS: list[subprocess.Popen] = []
_SIGNALS_INSTALLED = False


def stop_process_group(proc: subprocess.Popen) -> None:
    """Terminate an entire process group (SIGINT -> SIGTERM -> SIGKILL)."""
    if proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return
    for sig, wait_s in ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                return
            time.sleep(0.1)


def _cleanup_all() -> None:
    for proc in list(_ACTIVE_PROCS):
        stop_process_group(proc)
        if proc in _ACTIVE_PROCS:
            _ACTIVE_PROCS.remove(proc)


def _signal_handler(signum: int, _frame: object) -> None:
    _cleanup_all()
    sys.exit(128 + signum)


def _install_traps() -> None:
    global _SIGNALS_INSTALLED
    if _SIGNALS_INSTALLED:
        return
    atexit.register(_cleanup_all)
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    _SIGNALS_INSTALLED = True


@contextmanager
def managed_sim(cmd: list[str], log_path: Path) -> Iterator[subprocess.Popen]:
    """Start cmd in its own process group (setsid) and kill the entire group on exit/error/signal."""
    _install_traps()
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh: TextIO = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        cmd,
        stdout=log_fh,
        stderr=subprocess.STDOUT,
        start_new_session=True,
   )
    _ACTIVE_PROCS.append(proc)
    try:
        yield proc
    finally:
        stop_process_group(proc)
        if proc in _ACTIVE_PROCS:
            _ACTIVE_PROCS.remove(proc)
        log_fh.close()


def find_stray_procs(ignore_substrings: tuple[str, ...] = ("pgrep", "simctl.py", "nav_test.py", "test_odom_yaw_spin.py", "nav_test.py")) -> list[str]:
    """Return any lingering sim/ROS processes matching STRAY_PATTERNS."""
    my_pid = str(os.getpid())
    seen: set[str] = set()
    stray: list[str] = []
    for pat in STRAY_PATTERNS:
        res = subprocess.run(["pgrep", "-af", pat], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        for line in res.stdout.splitlines():
            line = line.strip()
            if not line or line.startswith(f"{my_pid} "):
                continue
            if any(ig in line for ig in ignore_substrings):
                continue
            if line not in seen:
                seen.add(line)
                stray.append(line)
    return stray


def ensure_clean(wait_s: float = 1.0) -> list[str]:
    """Wait briefly, force-kill any leftover ign/ekf/slam procs if present, and return remaining strays."""
    time.sleep(wait_s)
    stray = find_stray_procs()
    if stray:
        for pat in ("ign gazebo", "async_slam_toolbox", "ekf_node", "parameter_bridge", "component_container", "rviz2"):
            subprocess.run(["pkill", "-9", "-f", pat], stderr=subprocess.DEVNULL)
        time.sleep(0.5)
        stray = find_stray_procs()
    return stray


def write_summary(path: Path, lines: list[str], max_lines: int = 40) -> None:
    """Write a concise run summary (<= 40 lines)."""
    trimmed = [ln.rstrip("\n") for ln in lines[:max_lines]]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(trimmed) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Check or clean stray simulation processes.")
    parser.add_argument("action", choices=("check", "clean"))
    args = parser.parse_args()
    stray = ensure_clean(0.1) if args.action == "clean" else find_stray_procs()
    if stray:
        for line in stray:
            print(line)
        return 1
    print("simctl: clean (0 stray processes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
