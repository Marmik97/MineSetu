#!/usr/bin/env python3
"""Turn a video from ONE moving camera into a mission folder: 3D voxel map, 2D map,
camera route and crack findings, ready for the dashboard and its 3D viewer.

    python scripts/video_to_mission.py --source walk.mp4 --camera-height 1.3
    python scripts/video_to_mission.py --source walk.mp4 --path-length 22.5
    python scripts/video_to_mission.py --source 0 --seconds 60 --camera-height 1.3     # webcam
    python scripts/video_to_mission.py --recording missions/<run> --camera-height 0.3  # recorded by the rover;
                                                                # its gas readings are placed on the map

One camera cannot know real size. Give ONE true measurement:
    --camera-height M       height of the camera above the floor (floor must be visible)
    --path-length M         distance the camera travelled
    --known-distance T X1 Y1 X2 Y2 M
                            two pixels in the frame at T seconds that are M metres apart,
                            e.g. the sides of a door. Get that frame with --grab-frame T.
Without one the map is still drawn, but its size is a guess and cracks stay in pixels.

Filming: walk slowly, keep walls and floor in view, good light, never turn on the
spot (walk round corners). This is for demos and review, not for driving the rover
or for safety decisions.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "rover_core"))

from rover_core import visual_mapping as vm                                     # noqa: E402
from rover_core.crack_metrics import measure, mm_per_px                         # noqa: E402
from rover_core.debrief import write_report_bundle                              # noqa: E402
from rover_core.debrief_html import render_html                                 # noqa: E402
from rover_core.env import load_env, resolve_repo_path                          # noqa: E402
from rover_core.mission import ENV_FIELDS, MissionReader, MissionWriter, _read_csv   # noqa: E402
from rover_core.recorder import FRAMES, SENSORS, SYSTEM, VIDEO                  # noqa: E402
from rover_core.segmenter import ClassicalCrackDetector, CrackSegmenter, draw   # noqa: E402

load_env(ROOT)

WORK_W = 640                    # tracking width in pixels
GUESSED_CAMERA_HEIGHT = 1.3     # only used, and labelled as a guess, when no measurement is given
MAX_VIEWER_VOXELS = 60000
MAX_FPS = 30.0                  # faster video only costs time
SEVERITY_ORDER = {"unknown": 0, "minor": 1, "moderate": 2, "severe": 3}


def is_live(source: str) -> bool:
    return source.isdigit() or source.startswith("rtsp://")


def record(source: str, seconds: float, out: Path) -> str:
    """Save a live camera first: mapping is slower than real time."""
    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise vm.MappingError(f"cannot open camera {source}")
    print(f"recording {seconds:.0f} s from {source} (Ctrl+C to stop early)...")
    shots, t0 = [], time.time()
    try:
        while time.time() - t0 < seconds:
            ok, img = cap.read()
            if not ok:
                break
            shots.append((time.time() - t0, cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1]))
    except KeyboardInterrupt:
        pass
    cap.release()
    if len(shots) < 10:
        raise vm.MappingError("the camera returned almost no frames")
    fps = (len(shots) - 1) / max(shots[-1][0] - shots[0][0], 1e-3)     # real rate, not the claimed one
    first = cv2.imdecode(shots[0][1], cv2.IMREAD_COLOR)
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps, (first.shape[1], first.shape[0]))
    if not vw.isOpened():
        raise vm.MappingError(f"cannot write {out}")
    for _, jpg in shots:
        vw.write(cv2.imdecode(jpg, cv2.IMREAD_COLOR))
    vw.release()
    print(f"saved {out} ({len(shots)} frames, {fps:.1f} fps)")
    return str(out)


def read_frames(path: str, start: float = 0.0, end: float = 0.0, times=None):
    """times: the real time of each frame (the rover writes them down); the file itself only knows an average rate."""
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise vm.MappingError(f"cannot open video {path}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    fps = fps if 1 <= fps <= 240 else 30.0
    i, last, used = 0, -1.0, -1.0
    while True:
        t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        ok, img = cap.read()
        if not ok:
            break
        if times is not None:
            if i >= len(times):             # power was cut between the video and the list
                break
            t = times[i]
        if t <= last:                       # some containers have no usable timestamps
            t = last + 1.0 / fps if i else 0.0
        last, i = t, i + 1
        if t - used < 0.9 / MAX_FPS:
            continue
        used = t
        if end and t > end:
            break
        if t >= start:
            yield t, img
    cap.release()


def load_calibration(path: str, width: int, height: int):
    """JSON {"width": px, "K": 3x3, "dist": [...]} -> K and dist for this video size."""
    c = json.loads(Path(path).read_text())
    K = np.array(c["K"], float) * (width / float(c["width"]))
    K[2, 2] = 1.0
    if abs(K[1, 2] - height / 2) > 0.2 * height:
        raise vm.MappingError("the calibration does not match this video's shape (was it made in another mode?)")
    return K, np.array(c.get("dist", [0, 0, 0, 0, 0]), float)


def scale_from_pixels(K, kfs, t, p1, p2, metres, shrink):
    kf = min(kfs, key=lambda k: abs(k.t - t))
    if abs(kf.t - t) > 0.1:
        raise vm.MappingError(f"--known-distance: the camera was not being tracked at {t} s; pick another moment")
    a, b = (vm.point_at(K, kf, p[0] * shrink, p[1] * shrink) for p in (p1, p2))
    if a is None or b is None:
        raise vm.MappingError("--known-distance: no depth at one of those pixels; pick textured points nearer the camera")
    d = float(np.linalg.norm(a[0] - b[0]))
    if d <= 0:
        raise vm.MappingError("--known-distance: the two points coincide")
    return metres / d


def find_cracks(K, kfs, originals, det, hfov_eff, real_scale, min_gap_s=0.5, merge_m=0.6):
    """Detect on full-size keyframes, place each crack in 3D, keep the best view of each."""
    found, unplaced, last = [], 0, -1e9
    for i, k in enumerate(kfs):
        if k.t - last < min_gap_s:
            continue
        last = k.t
        img = cv2.imdecode(originals[k.t], cv2.IMREAD_COLOR)
        shrink = k.gray.shape[1] / img.shape[1]
        for d in det(img):
            vs, us = np.nonzero(d.mask)
            if not len(us):
                continue
            m = int(np.argmin(np.hypot(us - us.mean(), vs - vs.mean())))     # a pixel ON the crack
            hit = vm.point_at(K, k, us[m] * shrink, vs[m] * shrink)
            if hit is None:
                unplaced += 1
                continue
            found.append((d.score, i, d, hit))
    found.sort(key=lambda f: -f[0])
    kept = []
    for f in found:
        if all(np.linalg.norm(f[3][0] - g[3][0]) > merge_m for g in kept):
            kept.append(f)
    out = []
    for i in sorted({f[1] for f in kept}):
        k, img = kfs[i], cv2.imdecode(originals[kfs[i].t], cv2.IMREAD_COLOR)
        x, y, yaw = vm.pose2d(k)
        dets, metrics, cracks = [], [], []
        for score, _, d, (p, depth) in (f for f in kept if f[1] == i):
            mt = measure(d.mask, mm_per_px(depth, hfov_eff, img.shape[1]) if real_scale else None)
            bearing = float(np.arctan2(p[1] - y, p[0] - x) - yaw)
            dets.append(d)
            metrics.append(mt)
            cracks.append({"label": d.label, "score": round(float(score), 3), "box": [int(b) for b in d.box],
                           "bearing_rad": round(float(np.arctan2(np.sin(bearing), np.cos(bearing))), 4),
                           "range_m": round(depth, 3),
                           "world_xy": [round(float(p[0]), 3), round(float(p[1]), 3)],
                           "height_m": round(float(p[2]), 3), "metrics": mt.as_dict()})
        out.append((k, img, draw(img, dets, metrics), cracks, (x, y, yaw)))
    return out, unplaced


def speed_ratio(kfs, window=5.0):
    """Fastest / slowest stretch of the route. People walk at a steady pace, so a big
    ratio means the scale slipped (it can, where the camera turns and sees little)."""
    t = np.array([k.t for k in kfs])
    c = np.array([k.center for k in kfs])
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
    starts = np.arange(t[0], t[-1] - window + 1e-6, window)
    if len(starts) < 2:
        return 1.0
    v = np.interp(starts + window, t, s) - np.interp(starts, t, s)
    return float(v.max() / max(v.min(), 1e-6))


def place_readings(mw, rows, kfs, base):
    """Gas readings were stamped with the same clock as the video, so the camera route says where each was taken."""
    t = np.array([k.t for k in kfs]) + base
    x, y, _ = np.array([vm.pose2d(k) for k in kfs]).T
    n = 0
    for r in rows:
        if isinstance(r.get("t"), float) and t[0] <= r["t"] <= t[-1]:
            mw.log_env(r["t"], float(np.interp(r["t"], t, x)), float(np.interp(r["t"], t, y)),
                       {k: r[k] for k in ENV_FIELDS if isinstance(r.get(k), float)})
            n += 1
    return n


def write_voxels(d: Path, vox: vm.VoxelMap):
    """voxels.json for the 3D viewer and cloud.ply for MeshLab / CloudCompare."""
    ijk = np.argwhere(vox.occupied)
    bgr = np.clip(vox.color[vox.occupied], 0, 255).astype(np.uint8)
    total = len(ijk)
    xyz = (vox.origin + (ijk + 0.5) * vox.size).astype("<f4")
    ply = np.empty(total, dtype=[("p", "<f4", 3), ("c", "u1", 3)])
    ply["p"], ply["c"] = xyz, bgr[:, ::-1]
    with open(d / "cloud.ply", "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {total}\nproperty float x\n"
                 "property float y\nproperty float z\nproperty uchar red\nproperty uchar green\n"
                 "property uchar blue\nend_header\n").encode())
        f.write(ply.tobytes())
    if total > MAX_VIEWER_VOXELS:
        pick = np.sort(np.random.default_rng(0).choice(total, MAX_VIEWER_VOXELS, replace=False))
        ijk, bgr = ijk[pick], bgr[pick]
    (d / "voxels.json").write_text(json.dumps({
        "size": vox.size, "origin": [round(float(v), 4) for v in vox.origin], "count": len(ijk), "total": total,
        "ijk_b64": base64.b64encode(ijk.astype("<i2").tobytes()).decode(),
        "rgb_b64": base64.b64encode(bgr[:, ::-1].tobytes()).decode()}))
    return total


def main(argv=None) -> Path:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--source", help="video file, webcam index (0, 1, ...) or rtsp:// address")
    src.add_argument("--recording", metavar="DIR", help="mission folder recorded by the rover")
    ap.add_argument("--out", default=os.getenv("MISSIONS_DIR", "missions"), help="missions folder")
    ap.add_argument("--name", default="", help="mission name (default: the video's file name)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--camera-height", type=float, metavar="M")
    g.add_argument("--path-length", type=float, metavar="M")
    g.add_argument("--known-distance", type=float, nargs=6, metavar=("T", "X1", "Y1", "X2", "Y2", "M"))
    ap.add_argument("--grab-frame", type=float, metavar="T", help="save the frame at T seconds as a PNG and exit")
    ap.add_argument("--hfov", type=float, default=float(os.getenv("CAMERA_HFOV_DEG", "66.0")),
                    help="horizontal field of view of the lens, degrees")
    ap.add_argument("--calib", help="camera calibration JSON (replaces --hfov)")
    ap.add_argument("--start", type=float, default=0.0, help="skip to this many seconds")
    ap.add_argument("--end", type=float, default=0.0, help="stop at this many seconds")
    ap.add_argument("--seconds", type=float, default=60.0, help="live cameras: how long to record")
    ap.add_argument("--voxel", type=float, default=0.10, help="voxel size in metres")
    ap.add_argument("--max-range", type=float, default=8.0, help="ignore surfaces further than this (m)")
    ap.add_argument("--model", default=os.getenv("CRACK_MODEL", "models/crack_seg.onnx"),
                    help='crack model; "" = OpenCV classical')
    ap.add_argument("--conf", type=float, default=float(os.getenv("CRACK_CONF", "0.35")))
    ap.add_argument("--no-cracks", action="store_true", help="only build the map")
    a = ap.parse_args(argv)
    measured = [v for v in (a.camera_height, a.path_length, a.known_distance and a.known_distance[5]) if v is not None]
    if any(v <= 0 for v in measured) or a.voxel <= 0 or a.max_range <= 0 or not 10 < a.hfov < 170:
        ap.error("measurements, --voxel and --max-range must be positive, and --hfov between 10 and 170")

    rec = times = None
    if a.recording:
        rec = MissionReader(a.recording)
        a.source = str(Path(a.recording) / VIDEO)
        times = [r["t"] for r in _read_csv(Path(a.recording) / FRAMES) if isinstance(r.get("t"), float)]
        if not times:
            raise vm.MappingError("this recording has no video")
        base0, times = times[0], [t - times[0] for t in times]
    source = a.source
    if is_live(source):
        Path(a.out).mkdir(parents=True, exist_ok=True)
        source = record(source, a.seconds, Path(a.out) / f"capture_{time.strftime('%Y%m%d_%H%M%S')}.mp4")
    elif not os.path.isfile(source):
        raise vm.MappingError(f"no such video: {source}")

    if a.grab_frame is not None:
        for t, img in read_frames(source, times=times):
            if t >= a.grab_frame:
                out = Path(f"{Path(source).stem}_{t:.2f}s.png")
                cv2.imwrite(str(out), img)
                print(f"saved {out}\nuse {t:.2f} as T, and read the two pixel positions in Paint")
                return out
        raise vm.MappingError("the video is shorter than that")

    # fail on a bad model before the slow part
    det = None
    if not a.no_cracks:
        det = CrackSegmenter(resolve_repo_path(a.model), conf=a.conf) if a.model else ClassicalCrackDetector()

    _, first = next(read_frames(source, a.start, times=times), (None, None))
    if first is None:
        raise vm.MappingError("the video has no readable frames there")
    H, W = first.shape[:2]
    dist = None
    K_full = vm.intrinsics(W, H, a.hfov)
    if a.calib:
        K_full, dist = load_calibration(a.calib, W, H)
    shrink = min(1.0, WORK_W / W)
    size = (int(round(W * shrink)), int(round(H * shrink)))
    K = K_full * shrink
    K[2, 2] = 1.0
    def frames():
        for t, img in read_frames(source, a.start, a.end, times):
            if dist is not None:
                img = cv2.undistort(img, K_full, dist)
            yield t, (cv2.resize(img, size, interpolation=cv2.INTER_AREA) if shrink < 1 else img)

    t0 = time.time()
    print(f"tracking {source} ({W}x{H})...")
    kfs, height, stats = vm.build_map(frames(), K, [a.known_distance[0]] if a.known_distance else (),
                                      lambda n, t: print(f"  {n} frames, {t:.0f} s of video"))

    if a.path_length:
        scale, how = a.path_length / vm.path_length(kfs), "path length"
    elif a.known_distance:
        T, x1, y1, x2, y2, metres = a.known_distance
        scale, how = scale_from_pixels(K, kfs, T, (x1, y1), (x2, y2), metres, shrink), "known distance"
    elif a.camera_height:
        if height is None:
            raise vm.MappingError("--camera-height needs a visible floor and none was found; "
                                  "use --path-length or --known-distance")
        scale, how = a.camera_height / height, "camera height"
    else:
        how = "guess"
        scale = GUESSED_CAMERA_HEIGHT / height if height else 0.8 * (kfs[-1].t - kfs[0].t) / vm.path_length(kfs)
    real_scale = how != "guess"
    vm.set_scale(kfs, scale)

    vox = vm.build_voxels(kfs, a.voxel, a.max_range)
    grid, info = vm.voxels_to_grid(vox, kfs, height is not None)
    if not (grid == 100).any():
        raise vm.MappingError("no walls could be reconstructed; film closer to textured walls")

    cracks, unplaced = [], 0
    if det is not None:
        print(f"looking for cracks in {len(kfs)} keyframes...")
        hfov_eff = float(np.degrees(2 * np.arctan(W / 2 / K_full[0, 0])))
        wanted, originals = {k.t for k in kfs}, {}      # full-size keyframes, read again: keeping every
        for t, img in read_frames(source, a.start, kfs[-1].t + 0.01, times):    # frame of a long video fills the RAM
            if t in wanted:
                if dist is not None:
                    img = cv2.undistort(img, K_full, dist)
                originals[t] = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1]
        cracks, unplaced = find_cracks(K, kfs, originals, det, hfov_eff, real_scale)

    span = stats["mapped_to_s"] - stats["mapped_from_s"]
    total = stats["video_s"] - a.start
    warnings = []
    if total > 0 and span < 0.8 * total:
        warnings.append(f"Tracking was lost, so only {span:.0f} of {total:.0f} s was mapped (the longest unbroken stretch).")
    slip = speed_ratio(kfs)
    if slip > 3:
        warnings.append(f"The map's size probably slipped at a corner (walking speed seems to change {slip:.0f}x), "
                        "so parts of it have the wrong size.")
    if not real_scale:
        warnings.append("No measurement was given, so all distances are a GUESS and cracks are in pixels.")

    default = rec.meta["name"] + " 3D" if rec else "camera" if is_live(a.source) else Path(source).stem
    mw = MissionWriter(a.out, a.name or default, {
        **({"started": rec.meta["started"], "recorded_as": rec.dir.name} if rec else {}),
        "robot": "rover video" if rec else "single camera video", "site": Path(source).name,
        "model": "none" if det is None else Path(a.model).name if a.model else "opencv-classical",
        "mapping": {"method": "monocular structure-from-motion (OpenCV)", "scale_source": how,
                    "scale_is_real": real_scale, "floor_found": height is not None,
                    "hfov_deg": None if a.calib else a.hfov, "loop_closure": False, "warnings": warnings, **stats}})
    base = base0 if rec else mw.meta["started"] - kfs[0].t         # Unix time of second 0 of the video
    for k in kfs:
        mw.log_pose(base + k.t, *vm.pose2d(k))
    for k, img, overlay, cs, pose in cracks:
        mw.add_detection(img, overlay, {
            "t": base + k.t, "model": mw.meta["model"], "robot_pose": [round(v, 4) for v in pose],
            "image_size": [W, H], "hfov_deg": round(hfov_eff, 2), "cracks": cs,
            "worst_severity": max((c["metrics"]["severity"] for c in cs), key=SEVERITY_ORDER.get)})
    n_env = 0
    if rec:
        for name in (SENSORS, SYSTEM):
            if (rec.dir / name).exists():
                shutil.copy(rec.dir / name, mw.dir / name)
        n_env = place_readings(mw, _read_csv(rec.dir / SENSORS), kfs, base)
    mw.save_map(grid, info)
    n_vox = write_voxels(mw.dir, vox)
    dist_m = vm.path_length(kfs)
    n_cracks = sum(len(c[3]) for c in cracks)
    mw.finish({**({} if n_env else {"worst_env_level": "not recorded"}), "distance_m": round(dist_m, 1),
               "explored_m2": round(float((grid >= 0).sum()) * a.voxel ** 2, 1),
               "voxels": n_vox, "cracks": n_cracks, "cracks_without_position": unplaced})
    report = write_report_bundle(mw.dir)
    (mw.dir / "report.html").write_text(render_html(report, mw.dir), encoding="utf-8")

    print(f"\nmission: {mw.dir}   ({time.time() - t0:.0f} s)")
    print(f"  route {dist_m:.1f} m, {n_vox} voxels, {n_cracks} crack(s)"
          + (f", {unplaced} detection(s) dropped for lack of depth" if unplaced else ""))
    print(f"  mapped {span:.0f} s of {total:.0f} s of video")
    for w in warnings:
        print(f"  WARNING: {w}")
    if not real_scale:
        print("  Add --camera-height, --path-length or --known-distance.")
    print(f"view it:  python -m dashboard.server --missions \"{a.out}\"\n"
          f"then open http://localhost:{os.getenv('DASHBOARD_PORT', '8080')}/static/explore3d.html?m={mw.dir.name}")
    return mw.dir


if __name__ == "__main__":
    try:
        main()
    except vm.MappingError as e:
        sys.exit(f"error: {e}")
