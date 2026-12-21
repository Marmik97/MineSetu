"""Writes one run to the Raspberry Pi's SD card. No ROS: plain files in a mission folder.

    video.mkv          camera, as filmed
    video_frames.csv   the exact time of every video frame
    sensors.csv        every reading from the ESP32
    system.csv         the Pi itself: temperature, load, memory, free space, power
    ... plus the usual mission files (path.csv, env.csv, detections, map), see mission.py

Every CSV starts with `timestamp` (local date and time) and `t` (seconds, Unix time), so
rows from different files can be matched. MKV, because a video cut off by a power loss
still plays up to the last few seconds; an unfinished MP4 does not open at all.
"""
from __future__ import annotations

import csv
import math
import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from .frontiers import GridInfo
from .mission import MissionWriter

VIDEO, FRAMES, SENSORS, SYSTEM = "video.mkv", "video_frames.csv", "sensors.csv", "system.csv"
SENSOR_FIELDS = ["ch4_pct", "co_ppm", "o2_pct", "h2s_ppm", "temp_c", "hum_pct", "pm25", "pm10",
                 "heading_deg", "ticks_left", "ticks_right", "x", "y", "yaw",
                 "estop_active", "motor_fault", "sensor_fault", "low_battery"]
SYSTEM_FIELDS = ["cpu_temp_c", "cpu_pct", "cpu_mhz", "ram_pct", "disk_free_gb", "fan_rpm", "supply_v",
                 "undervoltage", "throttled", "throttled_hex", "video_frames", "video_dropped"]


def stamp(t: float) -> str:
    return datetime.fromtimestamp(t).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def _sh(*cmd) -> str:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def clock_synced():
    """True / False from the system clock service, None where that cannot be asked."""
    return {"yes": True, "no": False}.get(_sh("timedatectl", "show", "-p", "NTPSynchronized", "--value"))


def system_stats(folder) -> dict:
    """Health of the computer. Anything this machine cannot measure is None, never a made-up 0."""
    import psutil
    s = dict.fromkeys(SYSTEM_FIELDS)
    try:
        s["cpu_temp_c"] = round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000, 1)
    except (OSError, ValueError):
        pass
    for f in Path("/sys/class/hwmon").glob("*/fan1_input"):
        try:
            s["fan_rpm"] = int(f.read_text())
        except (OSError, ValueError):
            pass
    s["cpu_pct"], s["ram_pct"] = psutil.cpu_percent(), psutil.virtual_memory().percent
    freq = psutil.cpu_freq()
    s["cpu_mhz"] = round(freq.current) if freq else None
    s["disk_free_gb"] = round(shutil.disk_usage(folder).free / 1e9, 2)
    if shutil.which("vcgencmd"):
        try:
            bits = int(_sh("vcgencmd", "get_throttled").split("=")[1], 16)
            s.update(undervoltage=bits & 1, throttled=bits >> 2 & 1, throttled_hex=hex(bits))
        except (IndexError, ValueError):
            pass
        try:                                                      # Pi 5: "EXT5V_V volt(24)=5.11V"
            s["supply_v"] = round(float(_sh("vcgencmd", "pmic_read_adc", "EXT5V_V").split("=")[1].rstrip("V")), 2)
        except (IndexError, ValueError):
            pass
    return s


class DrivenMap:
    """Without a range sensor the rover only knows the ground it drove over: that is marked
    open, everything else stays "not seen". Walls come later, from the video."""

    def __init__(self, radius=0.3, res=0.1, half=20.0):
        n = int(2 * half / res)
        self.radius, self.info = radius, GridInfo(res, -half, -half, n, n)
        self.grid = np.full((n, n), -1, np.int8)

    def add(self, x: float, y: float):
        i = self.info
        k = int(math.ceil(self.radius / i.resolution))
        while True:
            c, r = int((x - i.origin_x) / i.resolution), int((y - i.origin_y) / i.resolution)
            if k < c < i.width - k - 1 and k < r < i.height - k - 1:
                break
            if max(i.width, i.height) > 4000:                     # 400 m: the odometry is broken
                return
            p = i.width // 2
            self.grid = np.pad(self.grid, p, constant_values=-1)
            i = self.info = GridInfo(i.resolution, i.origin_x - p * i.resolution, i.origin_y - p * i.resolution,
                                     i.width + 2 * p, i.height + 2 * p)
        yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
        self.grid[r - k:r + k + 1, c - k:c + k + 1][(yy ** 2 + xx ** 2) <= k * k] = 0


class Recording:
    """One run. Every method may be called from any thread; `mono` is time.monotonic() at the
    moment of the measurement. One clock for all files, immune to the Pi correcting its date."""

    def __init__(self, root, name: str, fps: float, meta: dict, min_free_gb: float = 1.0):
        self.wall0, self.mono0 = time.time(), time.monotonic()
        self.fps, self.min_free_gb = fps, min_free_gb
        self.mw = MissionWriter(root, name, {
            "robot": "rover", "started": self.wall0,
            "recording": {"video": VIDEO, "fps": fps, "clock_synced": clock_synced(), "problem": None, **meta}})
        self.dir = self.mw.dir
        self.info = self.mw.meta["recording"]
        self.map = DrivenMap()
        self.distance = 0.0
        self.lock = threading.Lock()
        self.closed = False
        self.frames = self.dropped = 0
        self.last_pose = None
        self._files = {}
        self._csv = {n: self._open(n, f) for n, f in
                     ((FRAMES, ["frame"]), (SENSORS, SENSOR_FIELDS), (SYSTEM, SYSTEM_FIELDS))}
        self._q = queue.Queue(maxsize=int(fps * 3) + 1)           # rides out a slow SD card for 3 s
        self._video = threading.Thread(target=self._write_video, daemon=True)
        self._video.start()

    def _open(self, name, fields):
        f = self._files[name] = open(self.dir / name, "w", newline="", buffering=1)
        w = csv.writer(f)
        w.writerow(["timestamp", "t", *fields])
        return w

    def time_of(self, mono: float) -> float:
        return self.wall0 + mono - self.mono0

    def _row(self, name, mono, values):
        t = self.time_of(mono)
        self._csv[name].writerow([stamp(t), f"{t:.3f}", *("" if v is None else int(v) if isinstance(v, bool) else v
                                                          for v in values)])

    # ---------------------------------------------------------------- camera
    def frame(self, mono: float, img: np.ndarray):
        if self.closed or self.info["problem"]:
            return
        try:
            self._q.put_nowait((mono, img))
        except queue.Full:
            self.dropped += 1

    def _write_video(self):
        vw = size = None
        while True:
            item = self._q.get()
            if item is None:
                break
            mono, img = item
            if vw is None:
                size = (img.shape[1], img.shape[0])
                vw = cv2.VideoWriter(str(self.dir / VIDEO), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, size)
                if not vw.isOpened():
                    self.info["problem"] = "the video file could not be created"
                    break
            if (img.shape[1], img.shape[0]) != size:              # camera came back in another mode
                img = cv2.resize(img, size)
            vw.write(img)
            self._row(FRAMES, mono, [self.frames])
            self.frames += 1
        if vw is not None:
            vw.release()

    # ---------------------------------------------------------------- sensors
    def sensors(self, mono: float, reading: dict, pose, extra: dict):
        with self.lock:
            if self.closed:
                return
            row = {**reading, **extra, "x": round(pose[0], 3), "y": round(pose[1], 3), "yaw": round(pose[2], 4)}
            self._row(SENSORS, mono, [row.get(k) for k in SENSOR_FIELDS])
            self.mw.log_env(self.time_of(mono), pose[0], pose[1], {k: v for k, v in reading.items() if v is not None})

    def pose(self, mono: float, pose):
        with self.lock:
            if self.closed:
                return
            if self.last_pose:
                self.distance += math.dist(self.last_pose[:2], pose[:2])
            self.last_pose = pose
            self.mw.log_pose(self.time_of(mono), *pose)
            self.map.add(*pose[:2])

    def system(self, mono: float, stats: dict):
        with self.lock:
            if self.closed:
                return
            self._row(SYSTEM, mono, [{**stats, "video_frames": self.frames, "video_dropped": self.dropped}.get(k)
                                     for k in SYSTEM_FIELDS])
            if stats["disk_free_gb"] < self.min_free_gb and not self.info["problem"]:
                self.info["problem"] = "the SD card is almost full, so the video stopped; the sensor files continue"
        if hasattr(os, "sync"):
            os.sync()                                             # so a power loss costs seconds, not minutes

    def crack(self, mono: float, img, overlay, record: dict):
        with self.lock:
            if not self.closed:
                self.mw.add_detection(img, overlay, {"t": self.time_of(mono), **record})

    # ---------------------------------------------------------------- end
    def stop(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
        self._q.put(None) if self._video.is_alive() else None
        self._video.join(timeout=20)
        for f in self._files.values():
            f.close()
        self.info.update(frames=self.frames, frames_dropped=self.dropped, clock_synced_at_end=clock_synced(),
                         # add this to every time in the folder if the date was wrong at the start
                         clock_correction_s=round(time.time() - self.time_of(time.monotonic()), 3))
        if self.last_pose:
            self.mw.save_map(self.map.grid, self.map.info)
        self.mw.finish({"distance_m": round(self.distance, 1)})
        if hasattr(os, "sync"):
            os.sync()
