"""Replays a recorded mission as if it were live.

    python3 -m dashboard.server --replay missions/<mission_id>

Useful for demos and pitch videos when the rover is not around, and for
working on the dashboard from a laptop. Same interface as rover_bridge.RoverBridge.
"""
import base64
import math
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from rover_core.mission import MissionReader
from rover_core.safety import assess


class ReplayBridge:
    def __init__(self, mission_dir, speed=4.0):
        r = MissionReader(mission_dir)
        self.dir = Path(mission_dir)
        self.full, self.info = r.map()
        if self.full is None:
            raise SystemExit("replay: mission has no map.npy")
        self.path = [(p["t"], p["x"], p["y"], p["yaw"]) for p in r.path()]
        self.env_rows = r.env()
        self.dets_all = r.detections()
        self.speed = speed
        self.lock = threading.Lock()
        self.grid = np.full_like(self.full, -1)
        self.map_version = 0
        self.pose = None
        self.trail = deque(maxlen=4000)
        self.scan_pts = []
        self.env = None
        self.env_hist = deque(maxlen=600)
        self.explore, self.mission, self.rover = {}, {}, {"simulate": True, "esp32_alive": True}
        self.camera_jpg = None
        self.camera_t = 0.0
        self.detections = deque(maxlen=50)
        self.paused = False
        self.estop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _reveal(self, x, y, radius=6.0):
        res = self.info.resolution
        r, c = int((y - self.info.origin_y) / res), int((x - self.info.origin_x) / res)
        k = int(radius / res)
        r0, r1, c0, c1 = max(0, r - k), r + k, max(0, c - k), c + k
        yy, xx = np.ogrid[r0:min(r1, self.full.shape[0]), c0:min(c1, self.full.shape[1])]
        disk = (yy - r) ** 2 + (xx - c) ** 2 <= k * k
        sub_full = self.full[r0:r1, c0:c1]
        sub = self.grid[r0:r1, c0:c1]
        sub[disk] = sub_full[disk]

    def _run(self):
        while True:
            self.trail.clear()
            self.grid[:] = -1
            t0 = self.path[0][0] if self.path else 0
            start = time.time()
            ei = di = 0
            home = self.path[0][1:3] if self.path else (0, 0)
            for i, (t, x, y, yaw) in enumerate(self.path):
                while self.paused or self.estop:
                    time.sleep(0.2)
                    start += 0.2
                delay = (t - t0) / self.speed - (time.time() - start)
                if delay > 0:
                    time.sleep(min(delay, 1.0))
                self.pose = (x, y, yaw)
                self.trail.append((round(x, 2), round(y, 2)))
                with self.lock:
                    self._reveal(x, y)
                    if i % 3 == 0:
                        self.map_version += 1
                self.scan_pts = self._fake_scan(x, y)
                while ei < len(self.env_rows) and self.env_rows[ei]["t"] <= t:
                    e = self.env_rows[ei]
                    ei += 1
                    d = {k: e.get(k) for k in ("ch4_pct", "co_ppm", "o2_pct", "pm25", "pm10", "temp_c", "hum_pct")}
                    d["t"] = time.time()
                    d["levels"] = assess({k: v for k, v in d.items() if isinstance(v, float)})
                    self.env = d
                    self.env_hist.append(d)
                while di < len(self.dets_all) and self.dets_all[di]["t"] <= t:
                    d = dict(self.dets_all[di])
                    di += 1
                    p = self.dir / "detections" / f"{d['id']}_overlay.jpg"
                    if p.exists():
                        raw = p.read_bytes()
                        d["overlay_jpg_b64"] = base64.b64encode(raw).decode()
                        self.camera_jpg = raw
                        self.camera_t = time.time()
                    d["t"] = time.time()
                    self.detections.appendleft(d)
                known = int((self.grid >= 0).sum())
                self.explore = {"state": "exploring" if i < len(self.path) - 1 else "done", "pose": self.pose,
                                "home": list(home), "elapsed_s": (t - t0),
                                "map": {"explored_m2": round(known * self.info.resolution ** 2, 1)}}
                self.mission = {"active": True, "detections": len(self.detections)}
            time.sleep(5)

    def _fake_scan(self, x, y):
        res, g = self.info.resolution, self.full
        pts = []
        for a in np.linspace(-math.pi, math.pi, 180, endpoint=False):
            for d in np.arange(0.1, 8.0, res):
                px, py = x + d * math.cos(a), y + d * math.sin(a)
                r, c = int((py - self.info.origin_y) / res), int((px - self.info.origin_x) / res)
                if not (0 <= r < g.shape[0] and 0 <= c < g.shape[1]):
                    break
                if g[r, c] >= 50:
                    pts.append([round(px, 2), round(py, 2)])
                    break
        return pts

    def command(self, action, arg=""):
        if action == "estop":
            self.estop = True
        elif action == "estop_release":
            self.estop = False
        elif action == "pause":
            self.paused = True
        elif action in ("resume", "explore_start"):
            self.paused = False
        self.rover["estop"] = self.estop
        return True

    def teleop(self, v, w):
        self.rover["cmd_source"] = "teleop" if (v or w) else "idle"

    def snapshot(self):
        return {
            "t": time.time(), "pose": self.pose, "trail": list(self.trail)[-1500:], "scan": self.scan_pts,
            "env": self.env, "env_hist": list(self.env_hist)[-240:], "explore": self.explore,
            "mission": self.mission, "rover": self.rover, "map_version": self.map_version,
            "map_info": self.info.__dict__, "camera_age": None,
            "detections": [{k: v for k, v in d.items() if k != "overlay_jpg_b64"} for d in list(self.detections)[:20]],
        }


def start(mission_dir, speed=4.0):
    return ReplayBridge(mission_dir, speed)
