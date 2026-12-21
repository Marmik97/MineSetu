#!/usr/bin/env python3
"""Run live crack segmentation on a webcam feed using the ONNX model (or OpenCV fallback).

    python ml/webcam_predict.py
    python ml/webcam_predict.py --model models/crack_seg.onnx --camera 0 --conf 0.35 --range 1.5
"""
import argparse
import os
import sys
import time

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "rover_core"))
from rover_core.crack_metrics import measure, mm_per_px                         # noqa: E402
from rover_core.env import load_env                                            # noqa: E402
from rover_core.segmenter import ClassicalCrackDetector, CrackSegmenter, draw   # noqa: E402

load_env(HERE)
DEFAULT_MODEL = os.path.join(HERE, "..", "models", "crack_seg.onnx")


def parse_args():
    default_model = os.getenv("CRACK_MODEL", DEFAULT_MODEL if os.path.exists(DEFAULT_MODEL) else "")
    ap = argparse.ArgumentParser(description="Live webcam crack detection")
    ap.add_argument("--model", default=default_model,
                    help="ONNX model path; empty = OpenCV classical fallback")
    ap.add_argument("--camera", type=int, default=int(os.getenv("WEBCAM_INDEX", "0")),
                    help="Webcam device index (default: 0)")
    ap.add_argument("--conf", type=float, default=float(os.getenv("CRACK_CONF", "0.35")),
                    help="Confidence threshold")
    ap.add_argument("--range", type=float, default=float(os.getenv("CAMERA_RANGE_M", "0.0")),
                    help="Camera-to-wall distance (m) for mm scale")
    ap.add_argument("--hfov", type=float, default=float(os.getenv("CAMERA_HFOV_DEG", "66.0")),
                    help="Horizontal field of view (deg)")
    ap.add_argument("--save-dir", default=os.getenv("WEBCAM_SAVE_DIR", ""),
                    help="Optional folder to save snapshots when pressing 's'")
    return ap.parse_args()


def main():
    a = parse_args()
    det = CrackSegmenter(a.model, conf=a.conf) if a.model else ClassicalCrackDetector()

    cap = cv2.VideoCapture(a.camera)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open webcam index {a.camera}")

    if a.save_dir:
        os.makedirs(a.save_dir, exist_ok=True)

    window = "Crack Detection (q: quit, s: save)"
    print(f"Starting webcam crack detection (camera={a.camera}, model={a.model or 'classical'}). Press 'q' or Esc to quit.")

    snap_idx = 0
    try:
        while True:
            t0 = time.time()
            ok, frame = cap.read()
            if not ok:
                break

            dets = det(frame)
            scale = mm_per_px(a.range, a.hfov, frame.shape[1]) if a.range else None
            ms = [measure(d.mask, scale) for d in dets]
            vis = draw(frame, dets, ms)

            fps = 1.0 / max(time.time() - t0, 1e-6)
            cv2.putText(vis, f"Cracks: {len(dets)} | FPS: {fps:.1f}", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.imshow(window, vis)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):  # 'q' or Esc
                break
            if key == ord("s"):
                out_dir = a.save_dir or "preds_webcam"
                os.makedirs(out_dir, exist_ok=True)
                out_path = os.path.join(out_dir, f"snap_{snap_idx:04d}.jpg")
                cv2.imwrite(out_path, vis)
                print(f"Saved {out_path} ({len(dets)} crack(s))")
                snap_idx += 1
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
