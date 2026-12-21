"""Mask <-> YOLO segmentation label conversion.

YOLO-seg label line:  <class> x1 y1 x2 y2 ... (normalised 0..1 polygon)
Cracks are thin, so polygons are traced from a slightly dilated mask and
simplified with a small epsilon; very thin cracks would otherwise collapse.
"""
import cv2
import numpy as np


def _pieces(m, max_fill=1.4, min_side=24):
    """Split a component until its outer polygon does not swallow big holes.
    YOLO polygons cannot have holes, so a crack that loops back would
    otherwise be labelled as a filled blob."""
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    out = []
    for c in contours:
        area_mask = int(cv2.countNonZero(cv2.drawContours(np.zeros_like(m), [c], -1, 1, -1) & m))
        filled = cv2.contourArea(c) + len(c) / 2.0
        x, y, w, h = cv2.boundingRect(c)
        if filled <= max_fill * max(area_mask, 1) or max(w, h) < min_side:
            out.append(c)
            continue
        sub = np.zeros_like(m)
        cv2.drawContours(sub, [c], -1, 1, -1)
        sub &= m
        if w >= h:
            cut = x + w // 2
            parts = [sub.copy(), sub.copy()]
            parts[0][:, cut:] = 0
            parts[1][:, :cut] = 0
        else:
            cut = y + h // 2
            parts = [sub.copy(), sub.copy()]
            parts[0][cut:, :] = 0
            parts[1][:cut, :] = 0
        for p in parts:
            if p.any():
                out.extend(_pieces(p, max_fill, min_side))
    return out


def mask_to_yolo_polygons(mask, cls=0, min_area=12, eps_px=1.0, dilate_px=1):
    h, w = mask.shape[:2]
    m = (mask > 0).astype(np.uint8)
    if dilate_px:
        m = cv2.dilate(m, np.ones((2 * dilate_px + 1,) * 2, np.uint8))
    out = []
    for c in _pieces(m):
        if cv2.contourArea(c) < min_area:
            continue
        c = cv2.approxPolyDP(c, eps_px, True).reshape(-1, 2)
        if len(c) < 3:
            continue
        pts = np.column_stack([c[:, 0] / w, c[:, 1] / h]).clip(0, 1)
        out.append((cls, pts))
    return out


def write_label(path, polys):
    with open(path, "w") as f:
        for cls, pts in polys:
            f.write(str(cls) + " " + " ".join(f"{v:.5f}" for v in pts.reshape(-1)) + "\n")


def read_label_mask(path, h, w):
    """Rasterise a YOLO-seg label file back to a mask (for evaluation)."""
    mask = np.zeros((h, w), np.uint8)
    try:
        lines = open(path).read().splitlines()
    except FileNotFoundError:
        return mask
    for ln in lines:
        v = ln.split()
        if len(v) < 7:
            continue
        pts = (np.array(v[1:], np.float32).reshape(-1, 2) * [w, h]).astype(np.int32)
        cv2.fillPoly(mask, [pts], 1)
    return mask
