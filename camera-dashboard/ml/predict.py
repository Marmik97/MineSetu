#!/usr/bin/env python3
"""Run the crack model on images / a video / a folder and save overlays + a CSV
of crack measurements. Good for checking a model on footage from a site visit.

    python3 ml/predict.py --model models/crack_seg.onnx --source site_video.mp4 --out preds
    python3 ml/predict.py --model models/crack_seg.onnx --source photos/ --range 1.5 --hfov 66
"""
import argparse
import csv
import glob
import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "rover_core"))
from rover_core.crack_metrics import measure, mm_per_px                         # noqa: E402
from rover_core.env import load_env                                            # noqa: E402
from rover_core.segmenter import ClassicalCrackDetector, CrackSegmenter, draw   # noqa: E402

load_env(HERE)


def frames(src, every):
    if os.path.isdir(src):
        for f in sorted(glob.glob(os.path.join(src, "*"))):
            img = cv2.imread(f)
            if img is not None:
                yield os.path.basename(f), img
        return
    cap = cv2.VideoCapture(src)
    i = 0
    while True:
        ok, img = cap.read()
        if not ok:
            break
        if i % every == 0:
            yield f"frame_{i:06d}", img
        i += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.getenv("CRACK_MODEL", ""), help="ONNX model; empty = OpenCV classical")
    ap.add_argument("--source", required=True)
    ap.add_argument("--out", default=os.getenv("PREDICT_OUT_DIR", "preds"))
    ap.add_argument("--conf", type=float, default=float(os.getenv("CRACK_CONF", "0.35")))
    ap.add_argument("--range", type=float, default=float(os.getenv("CAMERA_RANGE_M", "0.0")),
                    help="camera-to-wall distance (m) for mm scale")
    ap.add_argument("--hfov", type=float, default=float(os.getenv("CAMERA_HFOV_DEG", "66.0")))
    ap.add_argument("--every", type=int, default=int(os.getenv("PREDICT_EVERY_N", "10")),
                    help="video: use every Nth frame")
    a = ap.parse_args()
    det = CrackSegmenter(a.model, conf=a.conf) if a.model else ClassicalCrackDetector()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "cracks.csv"), "w", newline="") as fcsv:
        w = csv.writer(fcsv)
        w.writerow(["frame", "idx", "score", "length_px", "max_width_px", "length_mm", "max_width_mm", "severity"])
        for name, img in frames(a.source, a.every):
            dets = det(img)
            scale = mm_per_px(a.range, a.hfov, img.shape[1]) if a.range else None
            ms = [measure(d.mask, scale) for d in dets]
            for i, (d, m) in enumerate(zip(dets, ms)):
                w.writerow([name, i, f"{d.score:.3f}", f"{m.length_px:.0f}", f"{m.max_width_px:.1f}",
                            m.length_mm and f"{m.length_mm:.0f}", m.max_width_mm and f"{m.max_width_mm:.1f}",
                            m.severity])
            cv2.imwrite(os.path.join(a.out, os.path.splitext(name)[0] + ".jpg"), draw(img, dets, ms))
            print(f"{name}: {len(dets)} crack(s)")


if __name__ == "__main__":
    main()
