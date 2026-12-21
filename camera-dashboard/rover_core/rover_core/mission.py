"""Mission folder: everything the rover records on one run, kept on the SD card /
USB stick so engineers can review it after the rover is recovered.

missions/<YYYYmmdd_HHMMSS>_<name>/
    mission.json          metadata, start/end time, robot config, summary
    path.csv              t, x, y, yaw           (map frame, ~2 Hz)
    env.csv               t, x, y, ch4_pct, co_ppm, o2_pct, h2s_ppm, temp_c, level
    detections.jsonl      one JSON object per crack detection
    detections/           <id>.jpg (raw) and <id>_overlay.jpg
    map.pgm + map.yaml    final map (grey image + its scale)
    map.npy + map_info.json  exact grid for analysis
    video.mkv, sensors.csv, system.csv ...  recorded on the Pi, see recorder.py
    plans/<name>/         one pre-blast plan SHEET -- a mine is usually
        plan.yaml           surveyed on more than one sheet (one per level,
        <image>              section or revision); each sheet gets its own
        comparison.json      plan.yaml (resolution, start_px, start_yaw_deg,
        comparison.png       image filename, relative to this folder) and,
                             once compared, its own cached comparison.json
                             / comparison.png (see rover_core.mapdiff.compare
                             and rover_core.debrief). A mission written before
                             multi-sheet support kept a single plan.yaml/image
                             at the mission root -- list_plans() still finds
                             that, as a sheet named "default".
"""
from __future__ import annotations

import csv
import json
import threading
import time
from dataclasses import asdict
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from .frontiers import GridInfo, OCC_THRESH, UNKNOWN
from .safety import assess

ENV_FIELDS = ["ch4_pct", "co_ppm", "o2_pct", "h2s_ppm", "temp_c"]


def grid_to_image(grid: np.ndarray) -> np.ndarray:
    """Map grid (row 0 = bottom) -> grey image (row 0 = top) like map_saver."""
    img = np.full(grid.shape, 205, np.uint8)
    img[(grid >= 0) & (grid < OCC_THRESH)] = 254
    img[grid >= OCC_THRESH] = 0
    return np.flipud(img)


def image_to_grid(img: np.ndarray) -> np.ndarray:
    img = np.flipud(img)
    g = np.full(img.shape, UNKNOWN, np.int8)
    g[img >= 250] = 0
    g[img <= 50] = 100
    return g


class MissionWriter:
    def __init__(self, root: str, name: str = "mission", meta: Optional[dict] = None):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in name)
        self.dir, n = Path(root) / f"{stamp}_{safe}", 1
        while self.dir.exists():        # a Pi without a clock battery can start twice at the "same" time
            n += 1
            self.dir = Path(root) / f"{stamp}_{safe}_{n}"
        (self.dir / "detections").mkdir(parents=True)
        self._lock = threading.Lock()
        self.meta = {"name": name, "started": time.time(), "ended": None, **(meta or {})}
        self._path = open(self.dir / "path.csv", "w", newline="")
        self._pathw = csv.writer(self._path)
        self._pathw.writerow(["t", "x", "y", "yaw"])
        self._env = open(self.dir / "env.csv", "w", newline="")
        self._envw = csv.writer(self._env)
        self._envw.writerow(["t", "x", "y", *ENV_FIELDS, "level"])
        self._det = open(self.dir / "detections.jsonl", "a")
        self.n_det = 0
        self.max_level = "ok"
        self._write_meta()

    def _write_meta(self):
        with open(self.dir / "mission.json", "w") as f:
            json.dump(self.meta, f, indent=2)

    def log_pose(self, t, x, y, yaw):
        with self._lock:
            self._pathw.writerow([f"{t:.3f}", f"{x:.3f}", f"{y:.3f}", f"{yaw:.4f}"])
            self._path.flush()

    def log_env(self, t, x, y, reading: dict):
        lvl = assess(reading)["overall"]
        order = {"ok": 0, "warn": 1, "danger": 2}
        if order[lvl] > order[self.max_level]:
            self.max_level = lvl
        with self._lock:
            self._envw.writerow([f"{t:.3f}", f"{x:.3f}", f"{y:.3f}",
                                 *[reading.get(k, "") for k in ENV_FIELDS], lvl])
            self._env.flush()
        return lvl

    def add_detection(self, image_bgr, overlay_bgr, record: dict) -> str:
        with self._lock:
            self.n_det += 1
            did = f"det_{self.n_det:05d}"
            cv2.imwrite(str(self.dir / "detections" / f"{did}.jpg"), image_bgr,
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            if overlay_bgr is not None:
                cv2.imwrite(str(self.dir / "detections" / f"{did}_overlay.jpg"), overlay_bgr,
                            [cv2.IMWRITE_JPEG_QUALITY, 85])
            rec = {"id": did, **record}
            self._det.write(json.dumps(rec) + "\n")
            self._det.flush()
        return did

    def save_map(self, grid: np.ndarray, info: GridInfo):
        with self._lock:
            save_map(self.dir, grid, info)

    def finish(self, summary: Optional[dict] = None):
        self.meta["ended"] = time.time()
        self.meta["summary"] = {"detections": self.n_det, "worst_env_level": self.max_level,
                                **(summary or {})}
        self._write_meta()
        for f in (self._path, self._env, self._det):
            f.close()


def save_map(directory, grid: np.ndarray, info: GridInfo, stem: str = "map"):
    d = Path(directory)
    cv2.imwrite(str(d / f"{stem}.pgm"), grid_to_image(grid))
    np.save(d / f"{stem}.npy", grid.astype(np.int8))
    with open(d / f"{stem}_info.json", "w") as f:
        json.dump(asdict(info), f)
    with open(d / f"{stem}.yaml", "w") as f:
        f.write(f"image: {stem}.pgm\nmode: trinary\nresolution: {info.resolution}\n"
                f"origin: [{info.origin_x}, {info.origin_y}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n")


def list_plans(mission_dir) -> list:
    """Pre-blast plan sheets stored with this mission: [(name, directory), ...],
    each directory holding that sheet's plan.yaml (+ image, + cached
    comparison.json/.png once compared). Falls back to a single mission-root
    plan.yaml/image (pre-multi-sheet missions), named "default"."""
    d = Path(mission_dir)
    multi = d / "plans"
    if multi.exists():
        return sorted((p.name, p) for p in multi.iterdir() if (p / "plan.yaml").exists())
    if (d / "plan.yaml").exists():
        return [("default", d)]
    return []


def plan_dir(mission_dir, name: str, create: bool = False):
    """Directory for plan sheet `name`. Never "default" (that's the legacy,
    mission-root location) -- new sheets always go under plans/<name>/."""
    d = Path(mission_dir) / "plans" / "".join(c if c.isalnum() or c in "-_ " else "_" for c in name)
    if create:
        d.mkdir(parents=True, exist_ok=True)
    return d


class MissionReader:
    def __init__(self, path):
        self.dir = Path(path)
        with open(self.dir / "mission.json") as f:
            self.meta = json.load(f)

    @staticmethod
    def list(root):
        root = Path(root)
        if not root.exists():
            return []
        return sorted([p for p in root.iterdir() if (p / "mission.json").exists()], reverse=True)

    def path(self):
        return _read_csv(self.dir / "path.csv")

    def env(self):
        return _read_csv(self.dir / "env.csv")

    def system(self):
        return _read_csv(self.dir / "system.csv")

    def detections(self):
        p = self.dir / "detections.jsonl"
        if not p.exists():
            return []
        return [json.loads(l) for l in p.read_text().splitlines() if l.strip()]

    def map(self):
        npy = self.dir / "map.npy"
        if not npy.exists():
            return None, None
        with open(self.dir / "map_info.json") as f:
            info = GridInfo(**json.load(f))
        return np.load(npy), info


def _read_csv(p):
    if not Path(p).exists():
        return []
    with open(p) as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        o = {}
        for k, v in r.items():
            try:
                o[k] = float(v)
            except (TypeError, ValueError):
                o[k] = v
        out.append(o)
    return out
