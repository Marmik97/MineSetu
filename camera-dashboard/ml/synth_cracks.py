#!/usr/bin/env python3
"""Synthetic underground rock-face crack images + YOLO-seg labels.

Public crack datasets are mostly roads and concrete walls in daylight. A mine
looks different: dark, one headlamp, dust haze, wet patches, rough rock,
drill-hole marks, shotcrete. This generator paints branching cracks on
procedural rock textures with those effects, so the model sees "mine-like"
images during training. Mix it with real labelled images (never train on
synthetic alone).

    python3 ml/synth_cracks.py --out ml/datasets/synth --n 1500
"""
import argparse
import math
import os

import cv2
import numpy as np

from labels import mask_to_yolo_polygons, write_label


def fbm(rng, h, w, octaves=5, base=3):
    """Fractal value noise in roughly [-1, 1]."""
    out = np.zeros((h, w), np.float32)
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        gy = base * 2 ** o
        gx = max(2, int(gy * w / h))
        n = rng.normal(0, 1, (gy + 1, gx + 1)).astype(np.float32)
        out += amp * cv2.resize(n, (w, h), interpolation=cv2.INTER_CUBIC)
        tot += amp
        amp *= 0.5
    return out / tot


def rock(rng, h, w):
    kind = rng.choice(["rock", "rock", "shotcrete", "coal", "sandstone"])
    base = fbm(rng, h, w)
    if kind == "rock":
        g = 110 + 35 * base + rng.normal(0, 6, (h, w))
        tint = rng.uniform(0.85, 1.15, 3)
    elif kind == "shotcrete":
        g = 150 + 15 * base + rng.normal(0, 10, (h, w))
        tint = np.array([1.0, 1.0, 1.0]) * rng.uniform(0.9, 1.05)
    elif kind == "coal":
        g = 45 + 20 * base + rng.normal(0, 5, (h, w))
        # cleat / bedding lines
        for _ in range(rng.integers(3, 8)):
            y = rng.integers(0, h)
            cv2.line(g, (0, y), (w, y + rng.integers(-40, 40)), float(rng.uniform(55, 75)), int(rng.integers(1, 3)))
        tint = np.array([1.0, 1.0, 1.05])
    else:
        g = 140 + 25 * base + rng.normal(0, 5, (h, w))
        tint = np.array([0.8, 0.95, 1.15])     # BGR: warm sandstone
    # strata / joints that are NOT cracks (hard negatives)
    for _ in range(rng.integers(0, 3)):
        y0 = rng.integers(0, h)
        cv2.line(g, (0, y0), (w, y0 + rng.integers(-60, 60)), float(np.mean(g) - rng.uniform(10, 20)),
                 int(rng.integers(6, 18)), cv2.LINE_AA)
    # drill-hole half barrels (dark vertical streaks, also negatives)
    for _ in range(rng.integers(0, 3)):
        x0 = rng.integers(20, w - 20)
        cv2.line(g, (x0, rng.integers(0, h // 3)), (x0 + rng.integers(-15, 15), rng.integers(2 * h // 3, h)),
                 float(np.mean(g) - 25), int(rng.integers(10, 18)), cv2.LINE_AA)
    g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), rng.uniform(0.6, 1.4))
    img = np.dstack([g * tint[0], g * tint[1], g * tint[2]])
    return img


def crack_path(rng, h, w):
    """Random walk with momentum; returns list of points."""
    x, y = rng.uniform(0, w), rng.uniform(0, h)
    side = rng.integers(4)
    if side == 0:
        x = 0
    elif side == 1:
        x = w - 1
    elif side == 2:
        y = 0
    else:
        y = h - 1
    ang = math.atan2(h / 2 - y, w / 2 - x) + rng.normal(0, 0.5)
    pts = [(x, y)]
    length = rng.uniform(0.4, 1.4) * max(h, w)
    step = rng.uniform(6, 14)
    ang0 = ang
    for _ in range(int(length / step)):
        ang += rng.normal(0, 0.25) + 0.15 * math.atan2(math.sin(ang0 - ang), math.cos(ang0 - ang))
        x += step * math.cos(ang)
        y += step * math.sin(ang)
        if not (-20 < x < w + 20 and -20 < y < h + 20):
            break
        pts.append((x, y))
    return np.array(pts, np.float32)


def paint_cracks(rng, img, mask):
    h, w = mask.shape
    n = rng.integers(1, 4)
    for _ in range(n):
        pts = crack_path(rng, h, w)
        if len(pts) < 4:
            continue
        wmax = rng.uniform(1.5, 9)
        # vary width along the crack: thick in the middle, tapering
        for i in range(len(pts) - 1):
            t = i / max(1, len(pts) - 2)
            wi = max(1, int(round(wmax * (0.35 + 0.65 * math.sin(math.pi * t)) * rng.uniform(0.8, 1.2))))
            p0, p1 = tuple(int(v) for v in pts[i]), tuple(int(v) for v in pts[i + 1])
            cv2.line(mask, p0, p1, 1, wi, cv2.LINE_8)
        # branches
        for _ in range(rng.integers(0, 4)):
            j = rng.integers(1, len(pts) - 1)
            bx, by = pts[j]
            ang = rng.uniform(0, 2 * math.pi)
            for _ in range(rng.integers(4, 15)):
                ang += rng.normal(0, 0.4)
                nx, ny = bx + 8 * math.cos(ang), by + 8 * math.sin(ang)
                cv2.line(mask, (int(bx), int(by)), (int(nx), int(ny)), 1, max(1, int(wmax * 0.4)))
                bx, by = nx, ny
    # darken crack interior with a soft shadow edge
    m = mask.astype(np.float32)
    shadow = cv2.GaussianBlur(m, (0, 0), 1.5)
    depth = rng.uniform(0.15, 0.45)
    img *= (1 - (1 - depth) * np.clip(m + 0.5 * shadow, 0, 1))[..., None]
    return img


def mine_lighting(rng, img):
    h, w = img.shape[:2]
    # headlamp spot
    cx, cy = rng.uniform(0.2, 0.8) * w, rng.uniform(0.2, 0.8) * h
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    r = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2) / max(h, w)
    spot = np.clip(1.25 - rng.uniform(1.0, 2.2) * r, 0.12, 1.3)
    img *= spot[..., None] * rng.uniform(0.35, 1.0)
    # wet sheen highlights
    if rng.random() < 0.3:
        sheen = np.clip(fbm(rng, h, w, 2, base=2) * 1.5 - 0.6, 0, 1)
        img += 60 * cv2.GaussianBlur(sheen, (0, 0), 15)[..., None]
    # dust haze
    if rng.random() < 0.5:
        haze = rng.uniform(0.05, 0.35)
        img = img * (1 - haze) + 150 * haze
    # sensor noise + motion blur + JPEG
    img += rng.normal(0, rng.uniform(2, 9), img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    if rng.random() < 0.3:
        k = int(rng.integers(3, 9))
        ker = np.zeros((k, k), np.float32)
        ker[k // 2, :] = 1.0 / k
        ker = cv2.warpAffine(ker, cv2.getRotationMatrix2D((k / 2, k / 2), rng.uniform(0, 180), 1), (k, k))
        img = cv2.filter2D(img, -1, ker / max(ker.sum(), 1e-6))
    q = int(rng.integers(55, 95))
    img = cv2.imdecode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)
    return img


def make(rng, h=480, w=640, p_negative=0.15):
    img = rock(rng, h, w)
    mask = np.zeros((h, w), np.uint8)
    if rng.random() > p_negative:
        img = paint_cracks(rng, img, mask)
    return mine_lighting(rng, img), mask


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="ml/datasets/synth")
    ap.add_argument("--n", type=int, default=1500)
    ap.add_argument("--val", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-masks", action="store_true", help="also save PNG masks (for evaluation)")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    for split in ("train", "val"):
        os.makedirs(os.path.join(a.out, "images", split), exist_ok=True)
        os.makedirs(os.path.join(a.out, "labels", split), exist_ok=True)
        if a.save_masks:
            os.makedirs(os.path.join(a.out, "masks", split), exist_ok=True)
    for i in range(a.n):
        split = "val" if i < int(a.n * a.val) else "train"
        img, mask = make(rng)
        name = f"synth_{i:05d}"
        cv2.imwrite(os.path.join(a.out, "images", split, name + ".jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        write_label(os.path.join(a.out, "labels", split, name + ".txt"), mask_to_yolo_polygons(mask))
        if a.save_masks:
            cv2.imwrite(os.path.join(a.out, "masks", split, name + ".png"), mask * 255)
    print(f"wrote {a.n} images to {a.out}")


if __name__ == "__main__":
    main()
