#!/usr/bin/env python3
"""Make the robot shown in the 3D viewer from a CAD-exported URDF.

    python scripts/urdf_to_robot.py            # robot_model/tankt.urdf -> dashboard/static/robot.json

The URDF only names its STL files, it does not contain them. But every part has a
mass, a centre and an inertia matrix, and those fix the box (or cylinder) with the
same size, place and tilt. So position and proportions are real; surface detail is not.

Viewer frame: x forward, y up, z right, origin on the floor under the robot's middle.
The CAD frame is x sideways, y up, z forward (LIDAR and camera end).
"""
import argparse
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
CAD_TO_VIEW = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)
ROUND = re.compile(r"wheel|sproket|bearing|screw|bolt|washer|nut|lens|motor", re.I)
COLORS = [(r"rplidar|lens", "#15181c"), (r"capacitor|resistor|mcp9808|msop", "#2f7d4f"),
          (r"motor|encoder", "#8d939c"), (r"sproket", "#d08770"), (r"wheel", "#d8a13a"),
          (r"isu|mirror|mount", "#c9772f"), (r"side_plate|back_plate|duct", "#5b7fa6"),
          (r"screw|bolt|washer|nut|bearing", "#aab0b8")]


def quaternion(R):
    """Rotation matrix -> [x, y, z, w]."""
    k = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0],
                  [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    return np.linalg.eigh(k)[1][:, -1]


def part(link):
    """-> (name, cylinder?, centre, size, axes) or None. Size order matches the axes' columns."""
    name, i = link.get("name"), link.find("inertial")
    if i is None or "torsion_spring" in name.lower():       # thin coils: no useful equivalent box
        return None
    m = float(i.find("mass").get("value"))
    c = np.array(i.find("origin").get("xyz").split(), float)
    g = {k: float(v) for k, v in i.find("inertia").attrib.items()}
    w, V = np.linalg.eigh(np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]],
                                    [g["ixz"], g["iyz"], g["izz"]]]) / m)
    gaps = [abs(w[1] - w[2]), abs(w[0] - w[2]), abs(w[0] - w[1])]
    a = int(np.argmin(gaps))                                 # the odd one out is a cylinder's axis
    cyl = bool(ROUND.search(name)) and gaps[a] < 0.1 * w[2]
    cyl = bool(cyl)
    if cyl:
        o = [(a + 1) % 3, a, (a + 2) % 3]                    # three.js cylinders stand along y
        d = 2 * np.sqrt(2 * w[a])
        h = np.sqrt(max(12 * ((w[o[0]] + w[o[2]]) / 2 - w[a] / 2), 1e-8))
        size, V = np.array([d, h, d]), V[:, o]
    else:
        size = np.sqrt(np.maximum(6 * (w.sum() - 2 * w), 1e-8))
    if np.linalg.det(V) < 0:
        V = V * [1, 1, -1]
    return name, cyl, c, size, V


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=str(ROOT / "robot_model" / "tankt.urdf"))
    ap.add_argument("--out", default=str(ROOT / "dashboard" / "static" / "robot.json"))
    a = ap.parse_args()
    parts = [p for p in map(part, ET.parse(a.urdf).getroot().findall("link")) if p]
    C = np.array([p[2] for p in parts]) @ CAD_TO_VIEW.T
    half = np.array([np.abs(CAD_TO_VIEW @ p[4]) @ p[3] / 2 for p in parts])
    lo, hi = (C - half).min(0), (C + half).max(0)
    C -= [(lo[0] + hi[0]) / 2, lo[1], (lo[2] + hi[2]) / 2]
    out = []
    for (name, cyl, _, size, V), c in zip(parts, C):
        if size.max() < 0.006:
            continue                                         # chip-sized parts are invisible here
        color = next((col for pat, col in COLORS if re.search(pat, name, re.I)), None)
        if color is None:                                    # unnamed parts: track links outside, frame inside
            color = "#24282e" if abs(c[2]) > 0.215 else "#9aa3ad"
        out.append({"cyl": cyl, "p": c.round(4).tolist(), "s": size.round(4).tolist(),
                    "q": quaternion(CAD_TO_VIEW @ V).round(4).tolist(), "c": color})
    Path(a.out).write_text(json.dumps({"name": Path(a.urdf).stem, "size_m": (hi - lo).round(3).tolist(), "parts": out},
                                      separators=(",", ":")))
    print(f"{len(out)} parts, length x height x width = {(hi - lo).round(3).tolist()} m -> {a.out}")


if __name__ == "__main__":
    main()
