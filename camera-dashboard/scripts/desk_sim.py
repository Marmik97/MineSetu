#!/usr/bin/env python3
"""Pure-Python desk simulation: no rover needed.

Runs the rover_core exploration, crack detection, mission logging and
pre/post-blast comparison code on a simulated mine:
  * range sensor = ray casting on sample_data/post_blast_sim.png (the real rover has none)
  * map   = ideal occupancy mapping (true pose; no drift)
  * route = A* on a 0.1 m grid
  * camera = synthetic rock-face images with cracks painted at known wall spots

Use it to tune the explorer and to generate a demo mission for the dashboard:
    python3 scripts/desk_sim.py --out missions --model ml/runs/crack_seg/weights/best.onnx
"""
import argparse
import heapq
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "rover_core"))
from rover_core.control import CollisionGuard, PurePursuit                      # noqa: E402
from rover_core.crack_metrics import measure, mm_per_px, pixel_bearing          # noqa: E402
from rover_core.env import load_env, resolve_repo_path                         # noqa: E402
from rover_core.frontiers import FrontierExplorer, GridInfo, exploration_progress  # noqa: E402

load_env(os.path.dirname(os.path.abspath(__file__)))
from rover_core.geometry import range_at, project_detection               # noqa: E402
from rover_core.mapdiff import PlanSpec, compare                                 # noqa: E402
from rover_core.mission import MissionWriter, plan_dir                           # noqa: E402
from rover_core.segmenter import ClassicalCrackDetector, CrackSegmenter, draw   # noqa: E402

RES = 0.05


class World:
    def __init__(self, img_path, start_px, start_yaw_deg):
        self.rock = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE) < 60
        self.h, self.w = self.rock.shape
        self.su, self.sv = start_px
        self.th = math.radians(start_yaw_deg)

    def to_px(self, x, y):
        c, s = math.cos(self.th), math.sin(self.th)
        px, py = c * x - s * y, s * x + c * y
        return self.su + px / RES, self.sv - py / RES

    def scan(self, x, y, yaw, n=360, rmax=10.0):
        angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
        steps = np.arange(0.05, rmax, RES / 2)
        a = angles + yaw + self.th
        c, s = math.cos(self.th), math.sin(self.th)
        px, py = c * x - s * y, s * x + c * y
        u = (self.su + (px + np.outer(np.cos(a), steps)) / RES).astype(int)
        v = (self.sv - (py + np.outer(np.sin(a), steps)) / RES).astype(int)
        inside = (u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
        hit = ~inside
        hit[inside] = self.rock[v[inside], u[inside]]
        first = np.where(hit.any(1), hit.argmax(1), -1)
        r = np.where(first >= 0, steps[np.clip(first, 0, None)], np.inf)
        return angles, r


class Mapper:
    """Ideal 2D occupancy mapping in the robot-start (map) frame."""

    def __init__(self, size_m=70.0, origin=(-20.0, -45.0)):
        n = int(size_m / RES)
        self.info = GridInfo(RES, origin[0], origin[1], n, n)
        self.grid = np.full((n, n), -1, np.int8)

    def integrate(self, x, y, yaw, angles, ranges, rmax=10.0):
        for a, r in zip(angles, ranges):
            hit = math.isfinite(r) and r < rmax
            L = min(r if hit else rmax, rmax)
            ds = np.arange(0, L, RES / 2)
            xs, ys = x + ds * math.cos(yaw + a), y + ds * math.sin(yaw + a)
            n = self.grid.shape[0] - 1
            rr = np.clip(((ys - self.info.origin_y) / RES).astype(int), 0, n)
            cc = np.clip(((xs - self.info.origin_x) / RES).astype(int), 0, n)
            self.grid[rr, cc] = np.where(self.grid[rr, cc] == 100, 100, 0)
            if hit:
                hr = int((y + r * math.sin(yaw + a) - self.info.origin_y) / RES)
                hc = int((x + r * math.cos(yaw + a) - self.info.origin_x) / RES)
                self.grid[hr, hc] = 100


def astar(grid, info, start, goal, robot_radius=0.3, cell=0.1):
    """A* on a down-sampled grid; unknown is traversable."""
    k = int(round(cell / info.resolution))
    occ = (grid >= 50).astype(np.uint8)
    h, w = grid.shape[0] // k, grid.shape[1] // k
    occ_c = cv2.resize(occ[:h * k, :w * k], (w, h), interpolation=cv2.INTER_AREA) > 0
    infl = cv2.dilate(occ_c.astype(np.uint8), cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (2 * int(robot_radius / cell) + 1,) * 2)) > 0

    def to_c(p):
        return (int((p[1] - info.origin_y) / cell), int((p[0] - info.origin_x) / cell))
    s, g = to_c(start), to_c(goal)
    infl[s] = False
    if infl[g]:
        return None
    openq = [(0.0, s)]
    came, cost = {s: None}, {s: 0.0}
    nbrs = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == g:
            path = []
            while cur:
                path.append((info.origin_x + (cur[1] + .5) * cell, info.origin_y + (cur[0] + .5) * cell))
                cur = came[cur]
            return path[::-1]
        for dr, dc, c in nbrs:
            nb = (cur[0] + dr, cur[1] + dc)
            if not (0 <= nb[0] < h and 0 <= nb[1] < w) or infl[nb]:
                continue
            nc = cost[cur] + c
            if nc < cost.get(nb, 1e18):
                cost[nb], came[nb] = nc, cur
                heapq.heappush(openq, (nc + math.hypot(nb[0] - g[0], nb[1] - g[1]), nb))
    return None


# ---------------------------------------------------------------- synthetic camera
CRACK_SITES = [  # plan metres (x right, y up from start) is awkward; use plan pixels -> world below
    {"px": (240, 70), "seed": 1, "width": 5},     # north drive, north wall
    {"px": (475, 290), "seed": 2, "width": 3},    # middle drive wall near pillar
    {"px": (620, 130), "seed": 3, "width": 8},    # cross-cut wall
    {"px": (150, 530), "seed": 4, "width": 2},    # south drive
]


def rock_face(seed, width, w=960, h=540):
    rng = np.random.default_rng(seed)
    base = rng.normal(0, 1, (h // 8, w // 8)).astype(np.float32)
    img = cv2.resize(base, (w, h), interpolation=cv2.INTER_CUBIC) * 20 + 105
    img += rng.normal(0, 7, (h, w))
    img = cv2.GaussianBlur(img, (0, 0), 1.2)
    pts, x, y = [], 60, int(h * rng.uniform(0.3, 0.7))
    while x < w - 60:
        pts.append((x, y))
        x += int(rng.uniform(25, 60))
        y = int(np.clip(y + rng.normal(0, 18), 40, h - 40))
    cv2.polylines(img, [np.array(pts, np.int32)], False, 35, thickness=width, lineType=cv2.LINE_AA)
    # dim headlamp vignette
    yy, xx = np.mgrid[0:h, 0:w]
    vign = 1 - 0.55 * (((xx - w / 2) / (w / 2)) ** 2 + ((yy - h / 2) / (h / 2)) ** 2)
    img = np.clip(img * vign, 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def gas_at(world, x, y):
    u, v = world.to_px(x, y)
    d_fall = math.hypot(u - 440, v - 380) * RES       # roof fall releases methane + H2S
    d_face = math.hypot(u - 740, v - 300) * RES       # blast fumes at the face
    return {"ch4_pct": round(0.15 + 1.25 * math.exp(-d_fall / 4), 3),
            "co_ppm": round(5 + 70 * math.exp(-d_face / 5), 1),
            "o2_pct": round(20.8 - 1.9 * math.exp(-d_face / 6), 2),
            "h2s_ppm": round(0.5 + 18.0 * math.exp(-d_face / 5), 1),
            "temp_c": round(31.5 + 3.0 * math.exp(-d_face / 7), 1)}


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--data", default=os.getenv("SAMPLE_DATA_DIR", os.path.join(here, "..", "sample_data")))
    ap.add_argument("--out", default=os.getenv("MISSIONS_DIR", os.path.join(here, "..", "missions")))
    ap.add_argument("--model", default=os.getenv("CRACK_MODEL", ""), help="ONNX crack model (default: OpenCV classical)")
    ap.add_argument("--max-goals", type=int, default=int(os.getenv("DESK_SIM_MAX_GOALS", "60")))
    ap.add_argument("--hfov", type=float, default=float(os.getenv("CAMERA_HFOV_DEG", "66.0")))
    a = ap.parse_args()
    a.data = resolve_repo_path(a.data)
    a.model = resolve_repo_path(a.model)

    spec_y = yaml.safe_load(open(os.path.join(a.data, "plan.yaml")))
    world = World(os.path.join(a.data, "post_blast_sim.png"), spec_y["start_px"], spec_y["start_yaw_deg"])
    mapper = Mapper()
    ex = FrontierExplorer(min_size_m=0.4, clearance_m=0.35, done_after_empty=1)
    det = CrackSegmenter(a.model) if a.model else ClassicalCrackDetector()
    model_name = os.path.basename(a.model) if a.model else "opencv-classical"
    mw = MissionWriter(a.out, "desk_sim_demo", {"robot": "desk simulator", "site": "Sample room-and-pillar section",
                                                "model": model_name})

    # crack sites -> world coordinates (inverse of World.to_px)
    c, s = math.cos(world.th), math.sin(world.th)
    for site in CRACK_SITES:
        px = (site["px"][0] - world.su) * RES
        py = -(site["px"][1] - world.sv) * RES
        site["xy"] = (c * px + s * py, -s * px + c * py)
        site["seen"] = False

    x, y, yaw = 0.0, 0.0, 0.0
    t = time.time()
    dist_total, n_goals, n_fail = 0.0, 0, 0

    # drive is a real differential-drive step (pure pursuit on the planned path),
    # not a teleport, with a reactive collision guard on a fresh range scan at
    # every tick -- it reacts to whatever is actually in front of the robot
    # right now, not just what A* already planned around.
    SIM_DT = 0.1
    pp = PurePursuit(max_linear_mps=0.35, max_angular_rps=1.2,
                     lookahead_m=0.3, min_lookahead_m=0.25, max_lookahead_m=0.7, lookahead_gain=0.2)
    guard = CollisionGuard(stop_dist_m=0.18, slow_dist_m=0.45, cone_half_deg=25.0)

    def drive_along(path, max_time_s=150.0, stuck_time_s=5.0):
        nonlocal x, y, yaw, dist_total
        pp.set_path(path)
        v_prev, travelled, t_budget, blocked_for = 0.0, 0.0, 0.0, 0.0
        while not pp.done:
            v, w = pp.step(x, y, yaw, v_prev)
            ang, rng = world.scan(x, y, yaw, n=180)
            v, w, blocked = guard.limit(v, w, rng, ang)
            blocked_for = blocked_for + SIM_DT if blocked else 0.0
            ds, dth = v * SIM_DT, w * SIM_DT
            x += ds * math.cos(yaw + dth / 2)
            y += ds * math.sin(yaw + dth / 2)
            yaw = math.atan2(math.sin(yaw + dth), math.cos(yaw + dth))
            v_prev = v
            dist_total += abs(ds)
            travelled += abs(ds)
            t_budget += SIM_DT
            if travelled >= 0.25:
                travelled = 0.0
                sense()
            if blocked_for > stuck_time_s or t_budget > max_time_s:
                return False
        sense()
        return True

    def sense():
        nonlocal t
        ang, rng = world.scan(x, y, yaw)
        mapper.integrate(x, y, yaw, ang, rng)
        mw.log_pose(t, x, y, yaw)
        mw.log_env(t, x, y, gas_at(world, x, y))
        # camera: any un-photographed crack site within 3.5 m and inside the FOV with line of sight
        for site in CRACK_SITES:
            if site["seen"]:
                continue
            dx, dy = site["xy"][0] - x, site["xy"][1] - y
            d = math.hypot(dx, dy)
            brg = math.atan2(dy, dx) - yaw
            brg = math.atan2(math.sin(brg), math.cos(brg))
            if d > 3.5 or abs(brg) > math.radians(a.hfov / 2 - 5):
                continue
            r_los = range_at(list(rng), -math.pi, 2 * math.pi / 360, brg)
            if r_los is None or r_los + 0.3 < d:
                continue
            site["seen"] = True
            frame = rock_face(site["seed"], site["width"])
            dets = det(frame)
            if not dets:
                continue
            h, w = frame.shape[:2]
            cracks, metrics = [], []
            for dd in dets:
                bearing = pixel_bearing((dd.box[0] + dd.box[2]) / 2, w, a.hfov) * 0.0 + brg
                rr = range_at(list(rng), -math.pi, 2 * math.pi / 360, bearing)
                m = measure(dd.mask, mm_per_px(rr, a.hfov, w) if rr else None)
                metrics.append(m)
                wxy = project_detection(x, y, yaw, bearing, rr) if rr else None
                cracks.append({"label": dd.label, "score": round(dd.score, 3), "box": dd.box,
                               "bearing_rad": round(bearing, 4), "range_m": rr,
                               "world_xy": wxy and [round(wxy[0], 3), round(wxy[1], 3)],
                               "metrics": m.as_dict()})
            order = {"unknown": 0, "minor": 1, "moderate": 2, "severe": 3}
            mw.add_detection(frame, draw(frame, dets, metrics), {
                "t": t, "model": model_name, "robot_pose": [round(x, 3), round(y, 3), round(yaw, 4)],
                "image_size": [w, h], "hfov_deg": a.hfov, "cracks": cracks,
                "worst_severity": max((c_["metrics"]["severity"] for c_ in cracks), key=order.get)})
        t += 1.0

    sense()
    for _ in range(4):            # spin in place once at start, like a real start-up
        yaw += math.pi / 2
        sense()

    while n_goals < a.max_goals:
        f = ex.next_goal(mapper.grid, mapper.info, (x, y))
        if f is None:
            if ex.done:
                break
            continue
        n_goals += 1
        path = astar(mapper.grid, mapper.info, (x, y), f.goal)
        if not path:
            n_fail += 1
            ex.report_result(False)
            continue
        ok = drive_along(path)
        if not ok:
            n_fail += 1
        ex.report_result(ok)

    # return home
    path = astar(mapper.grid, mapper.info, (x, y), (0.0, 0.0)) or []
    returned_ok = bool(path) and drive_along(path, max_time_s=250.0)

    mw.save_map(mapper.grid, mapper.info)

    # A mine is normally surveyed on more than one plan sheet (one per level
    # or section), so demo that here rather than pretending there's only one:
    # split the single master plan image into two overlapping sheets. Row
    # offset shifts start_px into each sheet's own pixel frame; a sheet that
    # doesn't cover where the robot started (negative start_px) is normal --
    # it just means that sheet's own portal is off-image, same as a real
    # sheet for a deeper section wouldn't show the entrance.
    full_plan = cv2.imread(os.path.join(a.data, spec_y["image"]), cv2.IMREAD_GRAYSCALE)
    su, sv = spec_y["start_px"]
    SHEETS = [("North Section", 0, 400), ("South Section", 200, 600)]
    comparisons = {}
    for name, r0, r1 in SHEETS:
        sheet_img = full_plan[r0:r1, :]
        sheet_spec_y = {**spec_y, "start_px": [su, sv - r0], "image": "plan.png"}
        spec = PlanSpec(sheet_spec_y["resolution"], tuple(sheet_spec_y["start_px"]), sheet_spec_y["start_yaw_deg"])
        rep, overlay, _ = compare(sheet_img, spec, mapper.grid, mapper.info)
        sdir = plan_dir(mw.dir, name, create=True)
        cv2.imwrite(str(sdir / "plan.png"), sheet_img)
        with open(sdir / "plan.yaml", "w") as fy:
            yaml.safe_dump(sheet_spec_y, fy)
        cv2.imwrite(str(sdir / "comparison.png"), overlay)
        d = rep.as_dict()
        d["name"] = name
        with open(sdir / "comparison.json", "w") as fjs:
            json.dump(d, fjs, indent=2, default=float)
        comparisons[name] = d

    prog = exploration_progress(mapper.grid)
    mw.finish({"explored_m2": round(prog["known_cells"] * RES * RES, 1), "goals": n_goals,
               "failed_goals": n_fail, "distance_m": round(dist_total, 1), "returned_home": returned_ok})
    print(f"mission: {mw.dir}")
    print(f"goals {n_goals} (failed {n_fail}), driven {dist_total:.1f} m, explored "
          f"{prog['known_cells'] * RES * RES:.0f} m2, frontiers left {prog['frontier_cells']}, "
          f"cracks logged {mw.n_det}/{len(CRACK_SITES)}")
    for name, d in comparisons.items():
        print(f"[{name}] coverage {d['coverage_pct']:.1f}%  blocked {d['blocked_m2']:.1f} m2  "
              f"overbreak {d['overbreak_m2']:.1f} m2  not reached {d['not_reached_m2']:.1f} m2")
        for i, r in enumerate(d["regions"], 1):
            print(f"    #{i} {r['kind']:9s} {r['area_m2']:5.1f} m2 at "
                  f"{r['centroid_m'][0]:.1f},{r['centroid_m'][1]:.1f} m")


if __name__ == "__main__":
    main()
