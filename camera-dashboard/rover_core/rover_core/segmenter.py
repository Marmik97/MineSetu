"""Crack segmentation at runtime.

CrackSegmenter      runs your custom-trained YOLOv8-seg model exported to ONNX,
                    using onnxruntime only (no PyTorch / ultralytics on the Pi).
ClassicalCrackDetector  OpenCV-only fallback (black-hat + thresholding + shape
                    filtering). Use it before the model is trained, and to
                    pre-label images so annotation goes faster.

Both return a list of Detection with a full-resolution binary mask.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import cv2
import numpy as np


@dataclass
class Detection:
    cls: int
    label: str
    score: float
    box: Sequence[float]          # x1, y1, x2, y2 in image pixels
    mask: np.ndarray = field(repr=False)   # uint8 HxW, 0/1


def enhance_low_light(bgr: np.ndarray, clip: float = 2.5, tiles: int = 8) -> np.ndarray:
    """CLAHE on the L channel: helps a lot under headlamp-style lighting."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    l = cv2.createCLAHE(clipLimit=clip, tileGridSize=(tiles, tiles)).apply(l)
    return cv2.cvtColor(cv2.merge([l, a, b]), cv2.COLOR_LAB2BGR)


def letterbox(img: np.ndarray, size: int, color=114):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = (size - nh) // 2, (size - nw) // 2
    out = np.full((size, size, 3), color, np.uint8)
    out[top:top + nh, left:left + nw] = resized
    return out, r, (left, top)


def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def nms(boxes: np.ndarray, scores: np.ndarray, iou: float) -> List[int]:
    if len(boxes) == 0:
        return []
    xywh = np.column_stack([boxes[:, 0], boxes[:, 1], boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]])
    idx = cv2.dnn.NMSBoxes(xywh.tolist(), scores.tolist(), 0.0, iou)
    return [int(i) for i in np.array(idx).reshape(-1)]


class CrackSegmenter:
    def __init__(self, onnx_path: str, conf: float = 0.35, iou: float = 0.5,
                 imgsz: Optional[int] = None, names: Optional[List[str]] = None,
                 threads: int = 4, enhance: bool = True):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        self.sess = ort.InferenceSession(onnx_path, so, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        # A static ONNX input size always wins: feeding another size would fail.
        self.imgsz = inp.shape[2] if isinstance(inp.shape[2], int) else (imgsz or 640)
        meta = self.sess.get_modelmeta().custom_metadata_map
        if names is None and "names" in meta:
            try:   # ultralytics stores names as a python dict literal
                import ast
                d = ast.literal_eval(meta["names"])
                names = [d[k] for k in sorted(d)]
            except Exception:
                names = None
        self.names = names or ["crack"]
        self.conf, self.iou, self.enhance = conf, iou, enhance

    def __call__(self, bgr: np.ndarray) -> List[Detection]:
        h0, w0 = bgr.shape[:2]
        src = enhance_low_light(bgr) if self.enhance else bgr
        lb, r, (padx, pady) = letterbox(src, self.imgsz)
        x = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        outs = self.sess.run(None, {self.input_name: x})
        return self.postprocess(outs, (h0, w0), r, (padx, pady))

    def postprocess(self, outs, orig_hw, r, pad) -> List[Detection]:
        pred, protos = outs[0][0], outs[1][0]          # (4+nc+nm, N), (nm, mh, mw)
        nm = protos.shape[0]
        nc = pred.shape[0] - 4 - nm
        pred = pred.T                                    # (N, 4+nc+nm)
        cls_scores = pred[:, 4:4 + nc]
        cls_ids = cls_scores.argmax(1)
        scores = cls_scores[np.arange(len(pred)), cls_ids]
        keep = scores > self.conf
        if not keep.any():
            return []
        pred, scores, cls_ids = pred[keep], scores[keep], cls_ids[keep]
        cx, cy, w, h = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        boxes = np.column_stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2])
        idx = nms(boxes, scores, self.iou)
        if not idx:
            return []
        boxes, scores, cls_ids, coefs = boxes[idx], scores[idx], cls_ids[idx], pred[idx, 4 + nc:]

        mh, mw = protos.shape[1:]
        masks = _sigmoid(coefs @ protos.reshape(nm, -1)).reshape(-1, mh, mw)
        s = self.imgsz
        h0, w0 = orig_hw
        padx, pady = pad
        dets = []
        for b, sc, c, m in zip(boxes, scores, cls_ids, masks):
            m = cv2.resize(m, (s, s), interpolation=cv2.INTER_LINEAR)
            x1, y1, x2, y2 = np.clip(b, 0, s).astype(int)
            crop = np.zeros_like(m)
            crop[y1:y2, x1:x2] = m[y1:y2, x1:x2]
            # undo letterbox
            nh, nw = int(round(h0 * r)), int(round(w0 * r))
            crop = crop[pady:pady + nh, padx:padx + nw]
            full = cv2.resize(crop, (w0, h0), interpolation=cv2.INTER_LINEAR) > 0.5
            if not full.any():
                continue
            ob = [(b[0] - padx) / r, (b[1] - pady) / r, (b[2] - padx) / r, (b[3] - pady) / r]
            ob = [float(np.clip(ob[0], 0, w0)), float(np.clip(ob[1], 0, h0)),
                  float(np.clip(ob[2], 0, w0)), float(np.clip(ob[3], 0, h0))]
            label = self.names[int(c)] if int(c) < len(self.names) else str(int(c))
            dets.append(Detection(int(c), label, float(sc), ob, full.astype(np.uint8)))
        return dets


class ClassicalCrackDetector:
    """OpenCV-only crack finder: cracks are thin, dark and elongated."""

    def __init__(self, kernel: int = 15, thresh: int = 0, min_length_px: int = 80,
                 min_elongation: float = 6.0, percentile: float = 97.0, enhance: bool = True):
        self.kernel, self.thresh, self.percentile = kernel, thresh, percentile
        self.min_length_px, self.min_elongation, self.enhance = min_length_px, min_elongation, enhance

    def __call__(self, bgr: np.ndarray) -> List[Detection]:
        src = enhance_low_light(bgr) if self.enhance else bgr
        g = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
        g = cv2.bilateralFilter(g, 7, 40, 7)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.kernel, self.kernel))
        bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, k)       # dark thin structures
        if self.thresh > 0:
            t = self.thresh
        else:
            # Otsu alone fires on rock texture; also demand the top few % of
            # black-hat response so only clearly dark, thin features survive.
            otsu, _ = cv2.threshold(bh, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            t = max(otsu, float(np.percentile(bh, self.percentile)), 12.0)
        _, bw = cv2.threshold(bh, t, 255, cv2.THRESH_BINARY)
        bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        n, lab, stats, _ = cv2.connectedComponentsWithStats(bw, connectivity=8)
        dets = []
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            pts = np.column_stack(np.nonzero(lab == i)).astype(np.float32)
            if len(pts) < 10:
                continue
            (_, _), (a, b), _ = cv2.minAreaRect(pts)
            long_side, short_side = max(a, b), max(1.0, min(a, b))
            # elongation by bounding rect; also by area/length for curvy cracks
            thinness = (long_side ** 2) / max(area, 1)
            if long_side < self.min_length_px:
                continue
            if long_side / short_side < self.min_elongation and thinness < self.min_elongation:
                continue
            m = (lab == i).astype(np.uint8)
            score = float(min(1.0, thinness / 20.0))
            dets.append(Detection(0, "crack", score, [float(x), float(y), float(x + w), float(y + h)], m))
        return dets


def draw(bgr: np.ndarray, dets: List[Detection], metrics: Optional[list] = None) -> np.ndarray:
    out = bgr.copy()
    colors = {"minor": (0, 220, 255), "moderate": (0, 140, 255), "severe": (0, 0, 255)}
    for i, d in enumerate(dets):
        sev = metrics[i].severity if metrics else "moderate"
        col = colors.get(sev, (255, 0, 255))
        layer = out.copy()
        layer[d.mask > 0] = col
        out = cv2.addWeighted(layer, 0.55, out, 0.45, 0)
        x1, y1, x2, y2 = map(int, d.box)
        cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
        txt = f"{d.label} {d.score:.2f}"
        if metrics:
            m = metrics[i]
            txt += f" | {m.max_width_mm:.1f}mm" if m.max_width_mm else f" | {m.max_width_px:.0f}px"
        cv2.putText(out, txt, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
    return out


def detections_to_json(dets: List[Detection]) -> str:
    return json.dumps([{"cls": d.cls, "label": d.label, "score": d.score, "box": list(d.box)} for d in dets])
