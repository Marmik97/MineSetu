#!/usr/bin/env python3
"""Render a walk through a synthetic L-shaped tunnel whose true size is known, so
scripts/video_to_mission.py can be tried and checked without real footage.

    python scripts/make_sample_video.py --out sample_tunnel.mp4

Tunnel: 3.0 m wide, 2.4 m high. Camera: 66 deg HFOV, 1.2 m above the floor.
"""
import argparse
import math
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

HFOV, CAM_H, ROOF = 66.0, 1.2, 2.4
# outline of the open floor area (metres), start of the walk is (0, 0) facing +x
OUTLINE = np.array([[-1.5, -1.5], [10, -1.5], [10, 11], [7, 11], [7, 1.5], [-1.5, 1.5]], float)


def true_path(n):
    """n camera poses (x, y, yaw): straight, a 2 m radius left bend, straight."""
    a, arc, b = 6.5, math.pi, 5.0
    out = []
    for s in np.linspace(0, a + arc + b, n):
        if s < a:
            out.append((s, 0.0, 0.0))
        elif s < a + arc:
            th = (s - a) / 2.0
            out.append((a + 2 * math.sin(th), 2 - 2 * math.cos(th), th))
        else:
            out.append((8.5, 2 + s - a - arc, math.pi / 2))
    return np.array(out)


def _texture(seed):
    rng = np.random.default_rng(seed)
    tex = np.zeros((1024, 1024), np.float32)
    for cells, amp in ((16, 6), (64, 8), (200, 10), (512, 8)):
        tex += cv2.resize(rng.normal(0, 1, (cells, cells)).astype(np.float32), (1024, 1024),
                          interpolation=cv2.INTER_CUBIC) * amp
    return np.clip(tex + 140, 10, 245)


# (wall index in OUTLINE, metres along that wall, height, seed): painted 25-45 mm wide cracks
CRACKS = [(1, 1.5, 1.2, 1), (2, 1.5, 1.2, 2)]


def crack_positions():
    """True (x, y) of each painted crack."""
    out = []
    for i, along, _, _ in CRACKS:
        p, q = OUTLINE[i], OUTLINE[(i + 1) % len(OUTLINE)]
        out.append(p + (q - p) / np.hypot(*(q - p)) * along)
    return np.array(out)


def _crack_mask(tu, tv, seed):
    """Dark jagged line, about 1.2 m long, centred on (0, 0) of wall coordinates."""
    rng = np.random.default_rng(seed)
    v = np.linspace(-0.6, 0.6, 13)
    u = np.cumsum(rng.normal(0, 0.06, 13))
    u -= u.mean()
    width = np.interp(tv, v, rng.uniform(0.025, 0.045, 13))
    return (np.abs(tv) < 0.6) & (np.abs(tu - np.interp(tv, v, u)) < width / 2)


TEXTURES = [_texture(s) for s in range(len(OUTLINE) + 2)]


def render(x, y, yaw, w=640, h=360):
    f = (w / 2) / math.tan(math.radians(HFOV) / 2)
    u, v = np.meshgrid((np.arange(w) + 0.5 - w / 2) / f, (np.arange(h) + 0.5 - h / 2) / f)
    dx, dy, dz = math.cos(yaw) + u * math.sin(yaw), math.sin(yaw) - u * math.cos(yaw), -v
    best = np.full((h, w), np.inf)
    tu, tv, which = np.zeros((h, w)), np.zeros((h, w)), np.zeros((h, w), int)
    with np.errstate(divide="ignore", invalid="ignore"):
        for i, (p, q) in enumerate(zip(OUTLINE, np.roll(OUTLINE, -1, axis=0))):
            e = q - p
            den = dx * e[1] - dy * e[0]
            s = ((p[0] - x) * e[1] - (p[1] - y) * e[0]) / den
            a = ((p[0] - x) * dy - (p[1] - y) * dx) / den
            hit = (s > 1e-6) & (a >= 0) & (a <= 1) & (s < best)
            best[hit], which[hit] = s[hit], i
            tu[hit], tv[hit] = (a * np.hypot(*e))[hit], (CAM_H + s * dz)[hit]
        for i, z in ((len(OUTLINE), 0.0), (len(OUTLINE) + 1, ROOF)):
            s = (z - CAM_H) / dz
            hit = (s > 1e-6) & (s < best)
            best[hit], which[hit] = s[hit], i
            tu[hit], tv[hit] = (x + s * dx)[hit], (y + s * dy)[hit]
    img = np.zeros((h, w), np.float32)
    for i, tex in enumerate(TEXTURES):                  # 5 mm per texel
        m = which == i
        smp = cv2.remap(tex, (tu * 200 % 1024).astype(np.float32), (tv * 200 % 1024).astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        img[m] = smp[m]
    for wall, along, height, seed in CRACKS:
        img[(which == wall) & _crack_mask(tu - along, tv - height, seed)] = 8
    img *= 1.0 / (1.0 + 0.004 * best ** 2)              # lamp falls off with distance
    g = np.clip(img, 0, 255)
    return np.dstack([g * 0.82, g * 0.92, g]).astype(np.uint8)


def frames(n=330, w=640, h=360):
    with ThreadPoolExecutor(8) as ex:
        yield from ex.map(lambda p: render(*p, w, h), true_path(n))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="sample_tunnel.mp4")
    ap.add_argument("--frames", type=int, default=330)
    ap.add_argument("--fps", type=float, default=15.0)
    a = ap.parse_args()
    vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (640, 360))
    if not vw.isOpened():
        raise SystemExit(f"cannot write {a.out}")
    for img in frames(a.frames):
        vw.write(img)
    vw.release()
    p = true_path(a.frames)
    print(f"{a.out}: {a.frames} frames, true path length "
          f"{np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum():.2f} m, camera height {CAM_H} m, hfov {HFOV}")


if __name__ == "__main__":
    main()
