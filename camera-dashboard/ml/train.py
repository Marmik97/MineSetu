#!/usr/bin/env python3
"""Train the custom crack segmentation model and export it for the Pi.

    # GPU (Colab / Kaggle / lab PC) - recommended
    python3 ml/train.py --data ml/datasets/combined/data.yaml --epochs 120 --imgsz 640 --batch 16

    # Fine-tune the previous model on new mine images
    python3 ml/train.py --data ml/datasets/combined/data.yaml --model ml/runs/crack_seg/weights/best.pt --epochs 40

Exports ONNX at --export-imgsz (416 by default: ~2-3 inferences/s on a Pi 4)
to models/crack_seg.onnx, plus models/model_card.json with the metrics.
"""
import argparse
import json
import os
import shutil
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--model", default="yolov8n-seg.pt", help="start weights (n = fastest on the Pi)")
    ap.add_argument("--epochs", type=int, default=120)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="", help="'' auto, 'cpu', '0' for first GPU")
    ap.add_argument("--time", type=float, default=None, help="max training hours (overrides epochs)")
    ap.add_argument("--fraction", type=float, default=1.0, help="use only part of the train set")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--name", default="crack_seg")
    ap.add_argument("--project", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs"))
    ap.add_argument("--export-imgsz", type=int, default=416)
    ap.add_argument("--models-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models"))
    ap.add_argument("--patience", type=int, default=30)
    a = ap.parse_args()

    from ultralytics import YOLO

    model = YOLO(a.model)
    t0 = time.time()
    model.train(
        data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=a.device or None,
        time=a.time, fraction=a.fraction, workers=a.workers, project=a.project, name=a.name,
        exist_ok=True, patience=a.patience, seed=0, plots=True,
        # Augmentation tuned for cracks in dark, unevenly lit mine images:
        hsv_h=0.01, hsv_s=0.4, hsv_v=0.6,    # strong brightness changes (headlamp, shadows)
        degrees=20.0, translate=0.1, scale=0.35, shear=2.0, perspective=0.0005,
        flipud=0.5, fliplr=0.5,              # cracks have no "up"
        mosaic=1.0, mixup=0.05, copy_paste=0.0, close_mosaic=10,
        overlap_mask=True, mask_ratio=4,
    )
    run_dir = os.path.join(a.project, a.name)
    best = os.path.join(run_dir, "weights", "best.pt")
    print(f"training done in {(time.time() - t0) / 60:.1f} min -> {best}")

    final = YOLO(best)
    metrics = final.val(data=a.data, imgsz=a.imgsz, split="val", plots=False)
    card = {
        "trained": time.strftime("%Y-%m-%d %H:%M"),
        "start_weights": a.model, "data": a.data, "train_imgsz": a.imgsz,
        "export_imgsz": a.export_imgsz, "epochs_requested": a.epochs, "time_limit_h": a.time,
        "box_map50": float(metrics.box.map50), "box_map50_95": float(metrics.box.map),
        "mask_map50": float(metrics.seg.map50), "mask_map50_95": float(metrics.seg.map),
        "mask_precision": float(metrics.seg.mp), "mask_recall": float(metrics.seg.mr),
        "names": final.names,
    }
    onnx = final.export(format="onnx", imgsz=a.export_imgsz, opset=12, simplify=True, dynamic=False)
    os.makedirs(a.models_dir, exist_ok=True)
    dst = os.path.join(a.models_dir, "crack_seg.onnx")
    shutil.copy2(onnx, dst)
    shutil.copy2(best, os.path.join(a.models_dir, "crack_seg.pt"))
    with open(os.path.join(a.models_dir, "model_card.json"), "w") as f:
        json.dump(card, f, indent=2)
    print(json.dumps(card, indent=2))
    print(f"\nDeploy: copy {dst} to the Pi as ~/models/crack_seg.onnx")


if __name__ == "__main__":
    main()
