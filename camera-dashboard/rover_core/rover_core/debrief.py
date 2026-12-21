"""Post-mission debrief: turn one mission folder into a trustworthy, offline report.

Communication with the rover is one-way (it goes in, it comes back, you pull the
SD card) so this is the "someone has to decide what happened" layer. Everything
here reads only what `mission.MissionWriter` already recorded -- no
network -- so it runs the same way on a sim recording, a bench test or a real
run, and the same code path produces the live dashboard's report and the
stand-alone `scripts/make_debrief.py` CLI output.

Layout this module assembles (see docs/DATA_SCHEMA.md for the full schema):
    manifest   : {file: sha256} for every file the mission wrote -- so the
                 report can say the data on this card is untampered.
    map        : map stats (area, resolution) + the pre/post comparison
                 if a plan was given (reuses mapdiff.compare).
    trajectory : distance travelled, duration, average speed.
    findings   : one entry per crack detection, grouped into severity bins,
                 each carrying its own thumbnail path (not embedded -- the
                 HTML renderer embeds; JSON stays small and re-usable).
    hazards    : gas/temp excursions pulled from env.csv (the thing we do
                 have real sensor data for). Pits, rubble piles and slip
                 events are NOT in this report -- nothing on the rover
                 today detects them, so a row claiming "0 hazards found"
                 would be misleading rather than reassuring. See
                 `hazards.detected_categories` / `hazards.not_available`.
    gas_heatmap: a small interpolated PNG, explicitly labelled an
                 "uncalibrated screening flag", never a calibrated mg/m3 map.
    health     : the Pi's temperature, load, power and free space from
                 system.csv; `available` is false when that was not recorded.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
from pathlib import Path
from typing import Dict, List, Optional

import cv2
import numpy as np

from .crack_metrics import SEVERITY_MM, SEVERITY_PX
from .mapdiff import PlanSpec, compare
from .mission import MissionReader, grid_to_image, list_plans
from .safety import DEFAULT_LIMITS, GAS_CHANNELS, level as safety_level

SCHEMA_VERSION = "1.3"

# Internal severity -> an ISRM-style discontinuity-aperture label. This is OUR
# bucketing (crack_metrics.SEVERITY_MM thresholds), dressed in ISRM's naming
# convention for readability by a mining audience -- it is NOT a certified
# ISRM (1978) joint/crack classification. Confirm the thresholds and the
# label wording with your mentor / mine safety officer before this goes in
# front of a regulator.
ISRM_LABELS = {
    "minor": "ISRM-like: tight / hairline (< 1 mm)",
    "moderate": "ISRM-like: open (1-5 mm)",
    "severe": "ISRM-like: wide / very open (> 5 mm)",
    "unknown": "unclassified",
}


# --------------------------------------------------------------------------- #
# Ingest
# --------------------------------------------------------------------------- #

def hash_manifest(mission_dir: Path) -> dict:
    """SHA-256 of every file in the mission folder, relative path -> hex digest."""
    mission_dir = Path(mission_dir)
    out = {}
    for p in sorted(mission_dir.rglob("*")):
        if p.is_file():
            h = hashlib.sha256()
            with open(p, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    h.update(chunk)
            out[str(p.relative_to(mission_dir))] = h.hexdigest()
    return out


# --------------------------------------------------------------------------- #
# Trajectory / map
# --------------------------------------------------------------------------- #

def _trajectory_stats(path_rows: list) -> dict:
    if len(path_rows) < 2:
        return {"distance_m": 0.0, "duration_s": 0.0, "avg_speed_mps": 0.0,
                "points": len(path_rows)}
    dist = 0.0
    for a, b in zip(path_rows, path_rows[1:]):
        dist += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    duration = max(path_rows[-1]["t"] - path_rows[0]["t"], 1e-6)
    return {"distance_m": round(dist, 1), "duration_s": round(duration, 1),
            "avg_speed_mps": round(dist / duration, 3), "points": len(path_rows)}


def _map_stats(grid, info) -> dict:
    if grid is None:
        return {"available": False}
    free = int((grid == 0).sum())
    occ = int((grid >= 65).sum())
    return {"available": True, "resolution_m": info.resolution,
            "width_cells": info.width, "height_cells": info.height,
            "explored_area_m2": round((free + occ) * info.resolution ** 2, 1),
            "occupied_area_m2": round(occ * info.resolution ** 2, 1)}


def _compare_one(grid, info, sheet_dir: Path) -> Optional[dict]:
    """Re-run (or reuse) the comparison for one plan sheet directory."""
    cmp_json = sheet_dir / "comparison.json"
    if cmp_json.exists():
        return json.loads(cmp_json.read_text())
    plan_meta = sheet_dir / "plan.yaml"
    if grid is None or not plan_meta.exists():
        return None
    import yaml
    spec_d = yaml.safe_load(plan_meta.read_text())
    if "resolution" not in spec_d or "start_px" not in spec_d or "image" not in spec_d:
        return None
    plan_img = cv2.imread(str(sheet_dir / spec_d["image"]), cv2.IMREAD_GRAYSCALE)
    if plan_img is None:
        return None
    spec = PlanSpec(float(spec_d["resolution"]), tuple(map(float, spec_d["start_px"])),
                     float(spec_d.get("start_yaw_deg", 0.0)))
    rep, overlay, _ = compare(plan_img, spec, grid, info)
    cv2.imwrite(str(sheet_dir / "comparison.png"), overlay)
    d = json.loads(json.dumps(rep.as_dict(), default=float))
    d["name"] = sheet_dir.name if sheet_dir.parent.name == "plans" else "default"
    (sheet_dir / "comparison.json").write_text(json.dumps(d, indent=2))
    return d


def _plan_comparisons(grid, info, mission_dir: Path, plan_path: Optional[str]) -> dict:
    """One comparison per pre-blast plan sheet stored with this mission -- a
    mine is usually surveyed on more than one sheet (per level or section),
    so this is a dict keyed by sheet name, not a single result. `plan_path`
    is only used as a last resort (e.g. a CLI --plan default) when the
    mission has no stored sheets of its own at all."""
    sheets = list_plans(mission_dir)
    if not sheets and plan_path and grid is not None:
        plan_img = cv2.imread(str(plan_path), cv2.IMREAD_GRAYSCALE)
        if plan_img is not None:
            import yaml
            spec_d = yaml.safe_load(Path(plan_path).with_name("plan.yaml").read_text()) \
                if Path(plan_path).with_name("plan.yaml").exists() else None
            if spec_d and "resolution" in spec_d and "start_px" in spec_d:
                spec = PlanSpec(float(spec_d["resolution"]), tuple(map(float, spec_d["start_px"])),
                                float(spec_d.get("start_yaw_deg", 0.0)))
                rep, _, _ = compare(plan_img, spec, grid, info)
                d = json.loads(json.dumps(rep.as_dict(), default=float))
                d["name"] = "default"
                return {"default": d}
        return {}
    out = {}
    for name, sheet_dir in sheets:
        d = _compare_one(grid, info, sheet_dir)
        if d is not None:
            out[name] = d
    return out


# --------------------------------------------------------------------------- #
# Findings (cracks)
# --------------------------------------------------------------------------- #

def _flatten_detections(detections: list) -> list:
    """Older missions have one record per crack (flat `metrics`). The rover, the
    video mapper and the desk simulator write one record per frame with a nested
    `cracks: [...]` list (each already carrying its own `metrics`) -- accept
    both so this module works against real runs and demo/sim runs alike."""
    out = []
    for d in detections:
        if "cracks" in d and "metrics" not in d:
            for i, c in enumerate(d["cracks"]):
                # label is distinct per crack, but the thumbnail is the one
                # photo taken for that whole frame -- shared across cracks in it.
                label = f"{d.get('id', 'det')}#{i}" if len(d["cracks"]) > 1 else d.get("id")
                rec = {"t": d.get("t"), **c, "id": label, "image_id": d.get("id")}
                out.append(rec)
        else:
            out.append(d)
    return out


def _findings(detections: list) -> dict:
    items = []
    for d in _flatten_detections(detections):
        m = d.get("metrics", {})
        sev = m.get("severity", "unknown")
        width = m.get("max_width_mm") if m.get("max_width_mm") is not None else m.get("max_width_px")
        in_mm = m.get("max_width_mm") is not None
        items.append({
            "id": d.get("id"),
            "severity": sev,
            "isrm_like": ISRM_LABELS.get(sev, ISRM_LABELS["unknown"]),
            "width": round(width, 2) if width is not None else None,
            "width_unit": "mm" if in_mm else "px (distance to the wall unknown -- not scaled)",
            "length": round(m.get("length_mm") or m.get("length_px") or 0.0, 1),
            "confidence": d.get("score"),
            "world_xy": d.get("world_xy"),
            "t": d.get("t"),
            "image": f"detections/{d.get('image_id', d.get('id'))}.jpg" if d.get("id") else None,
            "overlay": f"detections/{d.get('image_id', d.get('id'))}_overlay.jpg" if d.get("id") else None,
        })
    order = {"severe": 0, "moderate": 1, "minor": 2, "unknown": 3}
    items.sort(key=lambda r: (order.get(r["severity"], 9), -(r["confidence"] or 0)))
    counts = {"minor": 0, "moderate": 0, "severe": 0, "unknown": 0}
    for it in items:
        counts[it["severity"] if it["severity"] in counts else "unknown"] += 1

    # One inspection photo can hold several distinct crack detections (the
    # detector found more than one contour in frame) -- group by photo so a
    # reviewing engineer sees "1 photo, 3 cracks" rather than 3 near-identical
    # rows at the same location. `items` above stays flat (unchanged) for
    # findings.csv and anyone else consuming it crack-by-crack.
    photos: Dict[str, dict] = {}
    photo_order: List[str] = []
    for it in items:
        key = it["image"] or it["id"]
        if key not in photos:
            photos[key] = {"image": it["image"], "overlay": it["overlay"], "world_xy": it["world_xy"],
                          "worst_severity": it["severity"], "cracks": []}
            photo_order.append(key)
        p = photos[key]
        if order.get(it["severity"], 9) < order.get(p["worst_severity"], 9):
            p["worst_severity"] = it["severity"]
        p["cracks"].append({"id": it["id"], "severity": it["severity"], "width": it["width"],
                            "width_unit": it["width_unit"], "length": it["length"], "confidence": it["confidence"]})
    photo_list = [photos[k] for k in photo_order]
    photo_list.sort(key=lambda p: order.get(p["worst_severity"], 9))

    return {"count": len(items), "by_severity": counts, "items": items, "photos": photo_list,
            "severity_thresholds_mm": SEVERITY_MM, "severity_thresholds_px": SEVERITY_PX}


# --------------------------------------------------------------------------- #
# Hazards (only what we can actually measure today)
# --------------------------------------------------------------------------- #

def _hazards(env_rows: list, gap_s: float = 15.0) -> dict:
    """Collapse consecutive warn/danger samples into episodes (start, end,
    duration, peak reading per key) instead of dumping one row per ~0.5s
    sample -- a run can log hundreds of samples through one gas pocket, and
    a report with hundreds of near-identical rows helps nobody."""
    order = {"ok": 0, "warn": 1, "danger": 2}
    worst = "ok"
    episodes = []
    cur = None
    for row in env_rows:
        lvl = row.get("level", "ok")
        if order.get(lvl, 0) > order[worst]:
            worst = lvl
        bad = {k: row.get(k) for k in DEFAULT_LIMITS
               if row.get(k) not in (None, "") and
               safety_level(k, float(row[k])) in ("warn", "danger")}
        t = row.get("t")
        if bad:
            if cur and t is not None and cur["_last_t"] is not None and t - cur["_last_t"] <= gap_s:
                cur["end_t"] = t
                cur["_last_t"] = t
                if order.get(lvl, 0) > order[cur["level"]]:
                    cur["level"] = lvl
                for k, v in bad.items():
                    hi = order.get(safety_level(k, float(v)), 0)
                    if hi >= cur["peaks"].get(k, (None, -1))[1]:
                        cur["peaks"][k] = (v, hi)
            else:
                cur = {"start_t": t, "end_t": t, "_last_t": t, "level": lvl,
                       "x": row.get("x"), "y": row.get("y"),
                       "peaks": {k: (v, order.get(safety_level(k, float(v)), 0)) for k, v in bad.items()}}
                episodes.append(cur)
        else:
            cur = None
    out_episodes = [{"start_t": e["start_t"], "end_t": e["end_t"],
                      "duration_s": round((e["end_t"] or e["start_t"]) - e["start_t"], 1),
                      "level": e["level"], "x": e["x"], "y": e["y"],
                      "peak_readings": {k: v for k, (v, _) in e["peaks"].items()}}
                     for e in episodes]
    return {
        # no samples is not the same as safe air -- never report it as "ok"
        "worst_level": worst if env_rows else "not recorded",
        "gas_temp_episodes": out_episodes,
        "detected_categories": ["gas", "temperature"] if env_rows else [],
        "not_available": {
            "pits": "no depth/drop sensor on board yet",
            "rubble_debris": "classified visually as a crack/texture only, not a distinct hazard class",
            "slip_events": "no IMU-based slip detector wired up yet",
        },
    }


# --------------------------------------------------------------------------- #
# Gas / temperature heatmap (screening only)
# --------------------------------------------------------------------------- #

def _gas_heatmap(env_rows: list, grid, info, key: str = "ch4_pct") -> Optional[tuple]:
    """Cheap IDW-ish screening heatmap (legacy smooth overlay): splat each
    sample onto the grid, blur. Inverts normalized scale when direction == 'low'
    (e.g. o2_pct) so worse readings always map to hotter colors."""
    if grid is None or not env_rows:
        return None
    h, w = grid.shape
    acc = np.zeros((h, w), np.float32)
    wgt = np.zeros((h, w), np.float32)
    for row in env_rows:
        v = row.get(key)
        if v in (None, ""):
            continue
        cx, cy = info.world_to_cell(row["x"], row["y"])
        if 0 <= cy < h and 0 <= cx < w:
            acc[cy, cx] += float(v)
            wgt[cy, cx] += 1.0
    if wgt.sum() == 0:
        return None
    with np.errstate(invalid="ignore"):
        splat = np.where(wgt > 0, acc / np.maximum(wgt, 1e-6), 0).astype(np.float32)
    mask = (wgt > 0).astype(np.uint8)
    k = max(3, (min(h, w) // 40) | 1)
    splat = cv2.dilate(splat, np.ones((k, k), np.uint8))
    splat = cv2.GaussianBlur(splat, (k * 2 + 1, k * 2 + 1), 0)
    mask = cv2.dilate(mask, np.ones((k, k), np.uint8))
    mask = cv2.GaussianBlur(mask, (k * 2 + 1, k * 2 + 1), 0)
    valid = mask > 0.05
    lo = float(splat[valid].min()) if valid.any() else 0.0
    hi = float(splat[valid].max()) if valid.any() else float(splat.max())
    norm = np.zeros_like(splat)
    if hi > lo:
        norm = np.clip((splat - lo) / (hi - lo), 0, 1)
    direction = DEFAULT_LIMITS.get(key, (None, None, "high"))[2]
    cmap_norm = (1.0 - norm) if direction == "low" else norm
    heat = cv2.applyColorMap((cmap_norm * 255).astype(np.uint8), cv2.COLORMAP_INFERNO)
    heat[~valid] = 0
    alpha = np.clip(mask, 0, 1) * 0.65
    return heat, alpha, lo, hi


def _render_binned_heatmap_png(grid, info, hmeta: dict) -> np.ndarray:
    """Render a self-contained, matplotlib-style 2D binned heatmap PNG for a
    single sensor channel: map cropped to explored bounds, 0.25 m cells colored
    by value/severity, title, colorbar with warn/danger ticks, and screening note."""
    base_gray = grid_to_image(grid)
    gh, gw = base_gray.shape
    known_y, known_x = np.where(np.flipud(grid) != -1)
    if len(known_x):
        pad = 24
        x0, x1 = max(0, int(known_x.min()) - pad), min(gw, int(known_x.max()) + pad)
        y0, y1 = max(0, int(known_y.min()) - pad), min(gh, int(known_y.max()) + pad)
    else:
        x0, x1, y0, y1 = 0, gw, 0, gh

    crop_g = base_gray[y0:y1, x0:x1]
    canvas = np.full(crop_g.shape + (3,), (18, 16, 16), np.uint8)       # unknown
    canvas[crop_g >= 250] = (65, 58, 58)                               # free floor
    canvas[crop_g <= 50] = (234, 232, 232)                              # occupied wall

    cell_m = float(hmeta.get("cell_m", 0.25))
    ox, oy = float(hmeta["origin_x"]), float(hmeta["origin_y"])
    lo, hi = float(hmeta["range"][0]), float(hmeta["range"][1])
    span = max(hi - lo, 1e-6)
    direction = hmeta.get("direction", "high")
    th = hmeta.get("thresholds") or {}
    warn_v, danger_v = th.get("warn"), th.get("danger")

    lut = cv2.applyColorMap(np.linspace(80, 255, 256).astype(np.uint8).reshape(256, 1), cv2.COLORMAP_INFERNO).reshape(256, 3)
    sev_bgr = {"warn": (107, 214, 243), "danger": (123, 123, 255)}     # #f3d66b / #ff7b7b

    overlay = canvas.copy()
    for cx, cy, val, lvl in hmeta.get("cells", []):
        wx0 = ox + cx * cell_m
        wy0 = oy + cy * cell_m
        wx1 = wx0 + cell_m
        wy1 = wy0 + cell_m
        px0 = int(round((wx0 - info.origin_x) / info.resolution)) - x0
        px1 = int(round((wx1 - info.origin_x) / info.resolution)) - x0
        py0 = (gh - 1 - int(round((wy1 - info.origin_y) / info.resolution))) - y0
        py1 = (gh - 1 - int(round((wy0 - info.origin_y) / info.resolution))) - y0
        px0, px1 = max(0, min(px0, px1)), min(canvas.shape[1] - 1, max(px0, px1))
        py0, py1 = max(0, min(py0, py1)), min(canvas.shape[0] - 1, max(py0, py1))
        if px1 < px0 or py1 < py0:
            continue
        if lvl in sev_bgr:
            color = tuple(int(c) for c in sev_bgr[lvl])
        else:
            t = max(0.0, min(1.0, (float(val) - lo) / span))
            idx = int(round((1.0 - t if direction == "low" else t) * 255))
            color = tuple(int(c) for c in lut[idx])
        cv2.rectangle(overlay, (px0, py0), (px1, py1), color, -1)
    canvas = cv2.addWeighted(overlay, 0.80, canvas, 0.20, 0)

    ch, cw = canvas.shape[:2]
    target_w = 720
    scale = min(3.0, max(0.5, target_w / max(cw, 1)))
    canvas = cv2.resize(canvas, (max(320, int(cw * scale)), max(220, int(ch * scale))),
                        interpolation=cv2.INTER_NEAREST)
    mh, mw = canvas.shape[:2]

    top_h, bot_h, right_w, pad_l = 52, 34, 130, 16
    fig = np.full((mh + top_h + bot_h, mw + right_w + pad_l, 3), (19, 17, 17), np.uint8)
    fig[top_h:top_h + mh, pad_l:pad_l + mw] = canvas
    cv2.rectangle(fig, (pad_l, top_h), (pad_l + mw - 1, top_h + mh - 1), (82, 74, 74), 1)

    font = cv2.FONT_HERSHEY_SIMPLEX
    title = f"{hmeta['label']} ({hmeta['sensor']}) - {cell_m:.2f} m binned"
    sub = f"range: {lo:.3g} to {hi:.3g} {hmeta['unit']}" + (" (lower = worse)" if direction == "low" else "")
    cv2.putText(fig, title, (pad_l, 24), font, 0.58, (244, 242, 242), 1, cv2.LINE_AA)
    cv2.putText(fig, sub, (pad_l, 43), font, 0.42, (175, 166, 166), 1, cv2.LINE_AA)

    cb_x, cb_w = pad_l + mw + 18, 20
    cb_y, cb_h = top_h + 12, max(80, mh - 74)
    grad = np.linspace(255, 0, cb_h, dtype=np.uint8).reshape(cb_h, 1)
    cb_img = lut[np.repeat(grad, cb_w, axis=1)]        # the same colours as the cells
    fig[cb_y:cb_y + cb_h, cb_x:cb_x + cb_w] = cb_img
    cv2.rectangle(fig, (cb_x, cb_y), (cb_x + cb_w - 1, cb_y + cb_h - 1), (82, 74, 74), 1)

    top_lbl = f"{lo:.3g}" if direction == "low" else f"{hi:.3g}"
    bot_lbl = f"{hi:.3g}" if direction == "low" else f"{lo:.3g}"
    unit = hmeta["unit"]
    cv2.putText(fig, f"{top_lbl} {unit}", (cb_x + cb_w + 6, cb_y + 10), font, 0.38, (244, 242, 242), 1, cv2.LINE_AA)
    cv2.putText(fig, f"{bot_lbl} {unit}", (cb_x + cb_w + 6, cb_y + cb_h), font, 0.38, (244, 242, 242), 1, cv2.LINE_AA)
    if warn_v is not None and danger_v is not None:
        ly = cb_y + cb_h + 22
        cv2.putText(fig, "thresholds:", (cb_x, ly), font, 0.34, (175, 166, 166), 1, cv2.LINE_AA)
        cv2.putText(fig, f"warn {warn_v}", (cb_x, ly + 15), font, 0.36, sev_bgr["warn"], 1, cv2.LINE_AA)
        cv2.putText(fig, f"danger {danger_v}", (cb_x, ly + 30), font, 0.36, sev_bgr["danger"], 1, cv2.LINE_AA)

    footer = "uncalibrated screening flag -- not a certified concentration map"
    cv2.putText(fig, footer, (pad_l, top_h + mh + 22), font, 0.38, (175, 166, 166), 1, cv2.LINE_AA)
    return fig


# --------------------------------------------------------------------------- #
# System health (only what was recorded -- do not fabricate)
# --------------------------------------------------------------------------- #

def _health(rows: list) -> dict:
    """Summary of system.csv, which the rover's Pi writes while it records."""
    if not rows:
        return {"available": False, "reason": "the computer's temperature, load and power were not recorded on this run"}

    def col(k):
        return [r[k] for r in rows if isinstance(r.get(k), float)]

    def pick(k, f):
        v = col(k)
        return round(f(v), 2) if v else None

    return {
        "available": True, "samples": len(rows),
        "max_cpu_temp_c": pick("cpu_temp_c", max), "max_cpu_pct": pick("cpu_pct", max), "max_ram_pct": pick("ram_pct", max),
        "min_disk_free_gb": pick("disk_free_gb", min), "min_supply_v": pick("supply_v", min),
        "undervoltage_samples": int(sum(col("undervoltage"))) if col("undervoltage") else None,
        "throttled_samples": int(sum(col("throttled"))) if col("throttled") else None,
        "video_frames_dropped": pick("video_dropped", max),
    }


# --------------------------------------------------------------------------- #
# Top-level entry point
# --------------------------------------------------------------------------- #

def _binned_gas_grid(env_rows: list, grid, info, key: str, cell_m: float = 0.25) -> dict:
    """Bin (x, y, <key>) samples onto `cell_m` spatial cells for 3D/2D UI layers."""
    meta = GAS_CHANNELS[key]
    lim = DEFAULT_LIMITS.get(key)
    warn_v, danger_v, direction = lim if lim else (None, None, "high")
    pts = []
    for row in env_rows:
        v = row.get(key)
        x, y = row.get("x"), row.get("y")
        if v in (None, "") or x in (None, "") or y in (None, ""):
            continue
        pts.append((float(x), float(y), float(v)))

    if not pts:
        return {
            "available": False,
            "key": key,
            "label": meta["label"],
            "unit": meta["unit"],
            "sensor": meta["sensor"],
            "direction": direction,
            "thresholds": {"warn": warn_v, "danger": danger_v} if lim else None,
            "reason": f"no {key} samples recorded in env.csv",
        }

    if grid is not None and info is not None:
        ox, oy = float(info.origin_x), float(info.origin_y)
        w = max(1, int(math.ceil(info.width * info.resolution / cell_m)))
        h = max(1, int(math.ceil(info.height * info.resolution / cell_m)))
    else:
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ox, oy = min(xs) - cell_m, min(ys) - cell_m
        w = max(1, int(math.ceil((max(xs) - ox + cell_m) / cell_m)))
        h = max(1, int(math.ceil((max(ys) - oy + cell_m) / cell_m)))

    bins: Dict[tuple, List[float]] = {}
    for x, y, v in pts:
        cx = int(math.floor((x - ox) / cell_m))
        cy = int(math.floor((y - oy) / cell_m))
        if 0 <= cx < w and 0 <= cy < h:
            bins.setdefault((cx, cy), []).append(v)

    cells = []
    vals = []
    for (cx, cy), bvals in sorted(bins.items()):
        agg = min(bvals) if direction == "low" else max(bvals)
        lvl = safety_level(key, agg)
        cells.append([cx, cy, round(agg, 3), lvl])
        vals.append(agg)

    lo, hi = (min(vals), max(vals)) if vals else (0.0, 0.0)
    return {
        "available": True,
        "key": key,
        "label": meta["label"],
        "unit": meta["unit"],
        "sensor": meta["sensor"],
        "direction": direction,
        "thresholds": {"warn": warn_v, "danger": danger_v} if lim else None,
        "cell_m": cell_m,
        "origin_x": round(ox, 4),
        "origin_y": round(oy, 4),
        "width": w,
        "height": h,
        "range": [round(lo, 3), round(hi, 3)],
        "screening_note": "uncalibrated screening flag, not calibrated mg/m3",
        "cells": cells,
    }


def _all_gas_heatmaps(env_rows: list, grid, info, cell_m: float = 0.25) -> dict:
    return {k: _binned_gas_grid(env_rows, grid, info, k, cell_m=cell_m) for k in GAS_CHANNELS}


def _playback(path_rows: list, env_rows: list, finding_items: list) -> dict:
    """Reconstruct a unified relative-time timeline for post-mission 3D playback."""
    ts = [float(r["t"]) for r in path_rows if r.get("t") not in (None, "")]
    ts += [float(r["t"]) for r in env_rows if r.get("t") not in (None, "")]
    ts += [float(it["t"]) for it in finding_items if it.get("t") not in (None, "")]
    if not path_rows or not ts:
        return {
            "available": False,
            "reason": "no timestamped pose trajectory recorded in path.csv",
        }

    t0, t1 = min(ts), max(ts)
    poses = sorted(
        [
            [round(float(r["t"]) - t0, 3), round(float(r["x"]), 3),
             round(float(r["y"]), 3), round(float(r.get("yaw", 0.0)), 4)]
            for r in path_rows if r.get("t") not in (None, "")
        ],
        key=lambda p: p[0],
    )
    env_samples = []
    for r in env_rows:
        if r.get("t") in (None, ""):
            continue
        readings = {}
        levels = {}
        for k in GAS_CHANNELS:
            v = r.get(k)
            if v not in (None, ""):
                fv = float(v)
                readings[k] = round(fv, 3)
                levels[k] = safety_level(k, fv)
        env_samples.append({
            "dt": round(float(r["t"]) - t0, 3),
            "x": round(float(r.get("x", 0.0)), 3),
            "y": round(float(r.get("y", 0.0)), 3),
            "level": r.get("level", "ok"),
            "readings": readings,
            "levels": levels,
        })
    env_samples.sort(key=lambda e: e["dt"])
    finding_events = []
    for it in finding_items:
        dt = round(float(it["t"]) - t0, 3) if it.get("t") not in (None, "") else 0.0
        finding_events.append({
            "id": it["id"],
            "dt": dt,
            "severity": it["severity"],
            "world_xy": it["world_xy"],
        })
    finding_events.sort(key=lambda e: e["dt"])

    return {
        "available": True,
        "t_start": round(t0, 3),
        "t_end": round(t1, 3),
        "duration_s": round(max(t1 - t0, 0.0), 3),
        "pose_samples": poses,
        "env_samples": env_samples,
        "finding_events": finding_events,
    }


def build_report(mission_dir, plan_path: Optional[str] = None) -> dict:
    mission_dir = Path(mission_dir)
    r = MissionReader(mission_dir)
    grid, info = r.map()
    path_rows, env_rows, detections = r.path(), r.env(), r.detections()
    findings = _findings(detections)
    hazards = _hazards(env_rows)
    hazards["heatmaps"] = _all_gas_heatmaps(env_rows, grid, info)
    hazards["simulated"] = bool(r.meta.get("env_simulated"))
    if hazards["simulated"]:        # made-up demo readings (scripts/add_simulated_gas.py) say nothing about the air
        hazards["worst_level"], hazards["detected_categories"] = "simulated", []
        for hm in hazards["heatmaps"].values():
            if hm["available"]:
                hm["screening_note"] = "SIMULATED demo data, not measured"

    report = {
        "schema_version": SCHEMA_VERSION,
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "mission": r.meta,
        "manifest_sha256": hash_manifest(mission_dir),
        "trajectory": _trajectory_stats(path_rows),
        "map": _map_stats(grid, info),
        "comparisons": _plan_comparisons(grid, info, mission_dir, plan_path),
        "findings": findings,
        "hazards": hazards,
        "playback": _playback(path_rows, env_rows, findings["items"]),
        "health": _health(r.system()),
    }
    return report


def write_report_bundle(mission_dir, plan_path: Optional[str] = None) -> dict:
    """Writes report.json, findings.csv and (if a map exists) per-gas heatmap PNGs
    into the mission folder, and returns the report dict."""
    mission_dir = Path(mission_dir)
    report = build_report(mission_dir, plan_path)

    import csv
    with open(mission_dir / "findings.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["id", "severity", "isrm_like", "width", "width_unit", "length",
                    "confidence", "world_x", "world_y"])
        for it in report["findings"]["items"]:
            xy = it["world_xy"] or [None, None]
            w.writerow([it["id"], it["severity"], it["isrm_like"], it["width"],
                        it["width_unit"], it["length"], it["confidence"], xy[0], xy[1]])

    r = MissionReader(mission_dir)
    grid, info = r.map()
    env_rows = r.env()
    if grid is not None:
        base = cv2.cvtColor(grid_to_image(grid), cv2.COLOR_GRAY2BGR)
        for key, hmeta in report["hazards"].get("heatmaps", {}).items():
            if not hmeta.get("available"):
                continue
            binned_png = _render_binned_heatmap_png(grid, info, hmeta)
            fname = f"gas_heatmap_{key}.png"
            cv2.imwrite(str(mission_dir / fname), binned_png)
            hmeta["file"] = fname
            if key == "ch4_pct":
                heat = _gas_heatmap(env_rows, grid, info, key=key)
                if heat is not None:
                    color, alpha, lo, hi = heat
                    a = alpha[..., None]
                    out = (base.astype(np.float32) * (1 - a) + color.astype(np.float32) * a).astype(np.uint8)
                    cv2.imwrite(str(mission_dir / "gas_heatmap.png"), out)
                    report["hazards"]["heatmap"] = {
                        "file": "gas_heatmap.png",
                        "key": "ch4_pct",
                        "range": [round(lo, 3), round(hi, 3)],
                        "label": "uncalibrated screening flag, not mg/m3",
                    }
    (mission_dir / "report.json").write_text(json.dumps(report, indent=2, default=str))
    return report
