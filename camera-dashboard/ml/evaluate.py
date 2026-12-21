#!/usr/bin/env python3
"""Evaluate the exported ONNX model exactly as the rover runs it.

Uses rover_core.segmenter.CrackSegmenter (onnxruntime, no PyTorch), so this
also checks that the Pi-side decoding matches what you trained. Reports
pixel-level precision / recall / F1 / IoU, image-level hit rate and latency,
and the OpenCV classical detector as a baseline.

    python3 ml/evaluate.py --model models/crack_seg.onnx --data ml/datasets/combined/data.yaml
    python3 ml/evaluate.py --model models/crack_seg.onnx --images my_val/images --save-dir eval_vis
"""
import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "rover_core"))
from rover_core.env import load_env                                            # noqa: E402
from rover_core.segmenter import ClassicalCrackDetector, CrackSegmenter, draw   # noqa: E402
from labels import read_label_mask                                              # noqa: E402

load_env(HERE)

IMG_EXT = (".jpg", ".jpeg", ".png", ".bmp")


def images_from(a):
    if a.images:
        d = a.images
    else:
        y = yaml.safe_load(open(a.data))
        d = os.path.join(y["path"], y["val"])
    return sorted(p for p in glob.glob(os.path.join(d, "*")) if p.lower().endswith(IMG_EXT))


def gt_mask(img_path, h, w):
    parts = img_path.split(os.sep)
    i = len(parts) - 1 - parts[::-1].index("images")
    parts[i] = "labels"
    return read_label_mask(os.path.splitext(os.sep.join(parts))[0] + ".txt", h, w)


def score(det, files, tol_px, save_dir=None, tag=""):
    tp = fp = fn = 0
    hits = n_pos = false_alarm = n_neg = 0
    times = []
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * tol_px + 1,) * 2) if tol_px else None
    for i, f in enumerate(files):
        img = cv2.imread(f)
        h, w = img.shape[:2]
        gt = gt_mask(f, h, w) > 0
        t0 = time.time()
        dets = det(img)
        times.append(time.time() - t0)
        pred = np.zeros((h, w), bool)
        for d in dets:
            pred |= d.mask > 0
        # crack labels are a few px wide; allow `tol_px` slack at the boundary
        if k is not None:
            gt_d = cv2.dilate(gt.astype(np.uint8), k) > 0
            pr_d = cv2.dilate(pred.astype(np.uint8), k) > 0
            tp_i = int((pred & gt_d).sum())
            fp_i = int((pred & ~gt_d).sum())
            fn_i = int((gt & ~pr_d).sum())
        else:
            tp_i, fp_i, fn_i = int((pred & gt).sum()), int((pred & ~gt).sum()), int((gt & ~pred).sum())
        tp, fp, fn = tp + tp_i, fp + fp_i, fn + fn_i
        if gt.any():
            n_pos += 1
            hits += int((pred & cv2.dilate(gt.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)).any())
        else:
            n_neg += 1
            false_alarm += int(pred.any())
        if save_dir and i < 40:
            ov = draw(img, dets)
            g = img.copy()
            g[gt] = (0, 255, 0)
            cv2.imwrite(os.path.join(save_dir, f"{tag}{i:03d}.jpg"), np.hstack([g, ov]))
    p = tp / max(tp + fp, 1)
    r = tp / max(tp + fn, 1)
    return {"pixel_precision": round(p, 3), "pixel_recall": round(r, 3),
            "pixel_f1": round(2 * p * r / max(p + r, 1e-9), 3),
            "pixel_iou": round(tp / max(tp + fp + fn, 1), 3),
            "image_hit_rate": round(hits / max(n_pos, 1), 3),
            "false_alarm_rate_on_clean": round(false_alarm / n_neg, 3) if n_neg else None,
            "images": len(files), "ms_per_image": round(1000 * float(np.mean(times)), 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.getenv("CRACK_MODEL", ""), required=not bool(os.getenv("CRACK_MODEL")))
    ap.add_argument("--data")
    ap.add_argument("--images")
    ap.add_argument("--conf", type=float, default=float(os.getenv("CRACK_CONF", "0.35")))
    ap.add_argument("--tol", type=int, default=int(os.getenv("EVAL_TOL_PX", "2")), help="boundary tolerance in pixels")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--threads", type=int, default=int(os.getenv("EVAL_THREADS", "4")))
    ap.add_argument("--save-dir")
    ap.add_argument("--no-baseline", action="store_true")
    ap.add_argument("--filter", default="", help="only images whose name contains this")
    a = ap.parse_args()
    files = [f for f in images_from(a) if a.filter in os.path.basename(f)]
    if a.limit:
        files = files[:a.limit]
    if a.save_dir:
        os.makedirs(a.save_dir, exist_ok=True)
    res = {"model": score(CrackSegmenter(a.model, conf=a.conf, threads=a.threads), files, a.tol, a.save_dir, "model_")}
    if not a.no_baseline:
        res["opencv_classical"] = score(ClassicalCrackDetector(), files, a.tol)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
