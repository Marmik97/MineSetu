"""Sim-agnostic seeded tunnel world specification and generators."""

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from shapely.geometry import CAP_STYLE, JOIN_STYLE, LinearRing, LineString, Point, Polygon, box
from shapely.ops import unary_union
import yaml


def _r(val: float) -> float:
    return round(float(val), 6)


def default_config_path() -> Path:
    candidates = [
        Path.cwd() / "config" / "worlds.yaml",
        Path(__file__).resolve().parents[3] / "config" / "worlds.yaml",
        Path(__file__).resolve().parents[5] / "config" / "worlds.yaml",
    ]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "Could not locate config/worlds.yaml; pass --config explicitly or run from workspace root."
   )


def load_worlds_config(path: Path | None = None) -> dict[str, Any]:
    cfg_path = path if path is not None else default_config_path()
    with cfg_path.open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    if not isinstance(cfg, dict):
        raise ValueError(f"Invalid worlds config in {cfg_path}")
    return cfg


def compute_free_space(spec: dict[str, Any]) -> Polygon:
    """Compute union of corridor buffers (flat caps, mitre joins)."""
    buffered = []
    for corridor in spec["corridors"]:
        pts = [tuple(p) for p in corridor["points"]]
        half_w = float(corridor["width"]) / 2.0
        if corridor.get("closed", False):
            geom = LinearRing(pts)
        else:
            geom = LineString(pts)
        poly = geom.buffer(half_w, cap_style=CAP_STYLE.flat, join_style=JOIN_STYLE.mitre)
        buffered.append(poly)
    union_geom = unary_union(buffered)
    if not union_geom.is_valid:
        union_geom = union_geom.buffer(0.0)
    if isinstance(union_geom, Polygon):
        return union_geom
    # Should be a single connected tunnel polygon; fall back to largest component if needed.
    return max(union_geom.geoms, key=lambda g: g.area)


def _sample_corridor_center_points(corridors: list[dict[str, Any]], step: float) -> list[tuple[float, float]]:
    samples: list[tuple[float, float]] = []
    for corridor in corridors:
        pts = corridor["points"]
        geom = LinearRing(pts) if corridor.get("closed", False) else LineString(pts)
        length = geom.length
        n = max(2, int(length / step))
        for i in range(1, n):
            p = geom.interpolate((i / n) * length)
            samples.append((p.x, p.y))
    return samples


def _build_corridor_long(rng: np.random.Generator, width: float, cfg: dict[str, Any]) -> tuple[list[dict[str, Any]], list[float]]:
    _ = rng
    length = float(cfg["generators"]["corridor_long"]["length_m"])
    start_offset = float(cfg["defaults"]["start_offset_m"])
    corridors = [
        {
            "points": [[0.0, 0.0], [_r(length), 0.0]],
            "width": _r(width),
            "closed": False,
        }
    ]
    start = [_r(start_offset), 0.0, 0.0]
    return corridors, start


def _build_zigzag(rng: np.random.Generator, width: float, cfg: dict[str, Any]) -> tuple[list[dict[str, Any]], list[float]]:
    gcfg = cfg["generators"]["zigzag"]
    n_seg = int(gcfg["num_segments"])
    len_lo = float(gcfg["segment_length_min_m"])
    len_hi = float(gcfg["segment_length_max_m"])
    ang_lo = math.radians(float(gcfg["bend_angle_min_deg"]))
    ang_hi = math.radians(float(gcfg["bend_angle_max_deg"]))
    start_offset = float(cfg["defaults"]["start_offset_m"])

    pts = [[0.0, 0.0]]
    x, y = 0.0, 0.0
    heading = 0.0
    sign = 1.0 if rng.random() < 0.5 else -1.0

    for i in range(n_seg):
        seg_len = float(rng.uniform(len_lo, len_hi))
        x += seg_len * math.cos(heading)
        y += seg_len * math.sin(heading)
        pts.append([_r(x), _r(y)])
        if i < n_seg - 1:
            bend = float(rng.uniform(ang_lo, ang_hi))
            heading = sign * bend
            sign = -sign

    corridors = [
        {
            "points": pts,
            "width": _r(width),
            "closed": False,
        }
    ]
    start = [_r(start_offset), 0.0, 0.0]
    return corridors, start


def _build_loop(rng: np.random.Generator, width: float, cfg: dict[str, Any]) -> tuple[list[dict[str, Any]], list[float]]:
    gcfg = cfg["generators"]["loop"]
    lx = float(rng.uniform(float(gcfg["loop_x_min_m"]), float(gcfg["loop_x_max_m"])))
    ly = float(rng.uniform(float(gcfg["loop_y_min_m"]), float(gcfg["loop_y_max_m"])))
    branch_len = float(rng.uniform(float(gcfg["branch_length_min_m"]), float(gcfg["branch_length_max_m"])))
    jitter = math.radians(float(gcfg["branch_angle_jitter_deg"]))
    start_offset = float(cfg["defaults"]["start_offset_m"])

    loop_pts = [
        [0.0, 0.0],
        [_r(lx), 0.0],
        [_r(lx), _r(ly)],
        [0.0, _r(ly)],
    ]

    # Attach side branch at the midpoint of the right edge (x = lx, y = ly/2), heading outward (+x +/- jitter).
    bx0, by0 = lx, ly / 2.0
    b_ang = float(rng.uniform(-jitter, jitter))
    bx1 = bx0 + branch_len * math.cos(b_ang)
    by1 = by0 + branch_len * math.sin(b_ang)

    corridors = [
        {
            "points": loop_pts,
            "width": _r(width),
            "closed": True,
        },
        {
            "points": [[_r(bx0), _r(by0)], [_r(bx1), _r(by1)]],
            "width": _r(width),
            "closed": False,
        },
    ]
    start = [_r(start_offset), 0.0, 0.0]
    return corridors, start


def _build_climb(rng: np.random.Generator, width: float, cfg: dict[str, Any]) -> tuple[list[dict[str, Any]], list[float]]:
    _ = rng
    gcfg = cfg["generators"]["climb"]
    lane_len = float(gcfg["lane_length_m"])
    lane_sep = float(gcfg["lane_separation_m"])
    start_offset = float(cfg["defaults"]["start_offset_m"])
    corridors = [
        {"points": [[-1.0, 0.0], [_r(lane_len), 0.0]], "width": _r(width), "closed": False},
        {"points": [[-1.0, _r(lane_sep)], [_r(lane_len), _r(lane_sep)]], "width": _r(width), "closed": False},
        {"points": [[-1.0, 0.0], [-1.0, _r(lane_sep)]], "width": _r(width), "closed": False},
    ]
    start = [_r(start_offset), 0.0, 0.0]
    return corridors, start


def _rotated_rect(cx: float, cy: float, length: float, width: float, yaw: float) -> Polygon:
    hl, hw = length / 2.0, width / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for lx, ly in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)):
        corners.append((cx + lx * c - ly * s, cy + lx * s + ly * c))
    return Polygon(corners)


def _build_ramp_world(
    world_id: str, rng: np.random.Generator, width: float, cfg: dict[str, Any]
) -> tuple[list[dict[str, Any]], list[float], list[dict[str, Any]], list[dict[str, Any]]]:
    _ = rng
    gcfg = cfg["generators"][world_id]
    angle_deg = float(gcfg["angle_deg"])
    run_len = float(gcfg["length_m"])
    start_land = float(gcfg["start_landing_m"])
    end_land = float(gcfg["end_landing_m"])
    start_offset = float(cfg["defaults"]["start_offset_m"])

    total_len = start_land + run_len + end_land
    corridors = [
        {
            "points": [[0.0, 0.0], [_r(total_len), 0.0]],
            "width": _r(width),
            "closed": False,
        }
    ]
    start = [_r(start_offset), 0.0, 0.0]
    z_top = run_len * math.tan(math.radians(angle_deg))
    ramps = [
        {
            "id": "ramp_00",
            "start": [_r(start_land), 0.0],
            "end": [_r(start_land + run_len), 0.0],
            "yaw": 0.0,
            "angle_deg": _r(angle_deg),
            "length": _r(run_len),
            "width": _r(width),
            "landing_start_m": _r(start_land),
            "landing_end_m": _r(end_land),
            "z_start": 0.0,
            "z_end": _r(z_top),
            "direction": "up",
            "top_landing_length_m": _r(end_land),
        }
    ]
    goals = [
        {
            "id": "G01",
            "section": world_id,
            "pos": [_r(start_land + run_len + end_land * 0.5), 0.0, 0.0],
            "expected_unreachable": False,
        }
    ]
    return corridors, start, ramps, goals


def _sample_polyline_waypoints(
    pts: list[list[float]], spacing_m: float, closed: bool = False, skip_start_m: float = 0.0
) -> list[list[float]]:
    geom = LinearRing(pts) if closed else LineString(pts)
    total_len = geom.length
    if total_len <= 1e-6:
        return []
    wps: list[list[float]] = []
    d = max(skip_start_m, spacing_m)
    while d < total_len - 1.0:
        p = geom.interpolate(d)
        p_next = geom.interpolate(min(total_len, d + 0.25))
        yaw = math.atan2(p_next.y - p.y, p_next.x - p.x)
        wps.append([_r(p.x), _r(p.y), _r(yaw)])
        d += spacing_m
    if not closed and total_len > 1.5:
        p_end = geom.interpolate(total_len - 1.0)
        p_tip = geom.interpolate(total_len)
        yaw = math.atan2(p_tip.y - p_end.y, p_tip.x - p_end.x)
        if not wps or math.hypot(p_end.x - wps[-1][0], p_end.y - wps[-1][1]) > 1.5:
            wps.append([_r(p_end.x), _r(p_end.y), _r(yaw)])
    return wps


def _translate_corridors(corridors: list[dict[str, Any]], dx: float, dy: float) -> list[dict[str, Any]]:
    out = []
    for c in corridors:
        out.append(
            {
                "points": [[_r(p[0] + dx), _r(p[1] + dy)] for p in c["points"]],
                "width": c["width"],
                "closed": c.get("closed", False),
            }
       )
    return out


def _build_mine_combined(
    rng: np.random.Generator, width: float, cfg: dict[str, Any], world_id: str = "mine_combined"
) -> dict[str, Any]:
    gcfg = cfg["generators"][world_id]
    start_offset = float(cfg["defaults"]["start_offset_m"])
    corr_len = float(gcfg["corridor_length_m"])
    conn_len = float(gcfg["connector_length_m"])
    wp_spacing = float(gcfg["waypoint_spacing_m"])

    # Section 1: corridor_long
    c1 = [{"points": [[0.0, 0.0], [_r(corr_len), 0.0]], "width": _r(width), "closed": False}]
    # Connector 1
    conn1_x0, conn1_x1 = corr_len, corr_len + conn_len
    conn1 = [{"points": [[_r(conn1_x0), 0.0], [_r(conn1_x1), 0.0]], "width": _r(width), "closed": False}]

    # Section 2: zigzag translated to (conn1_x1, 0.0)
    zz_raw, _ = _build_zigzag(rng, width, cfg)
    c2 = _translate_corridors(zz_raw, conn1_x1, 0.0)
    zz_end_x, zz_end_y = c2[0]["points"][-1]

    # Connector 2 (horizontal, hosts optional rockfall event)
    conn2_x0, conn2_x1 = zz_end_x, zz_end_x + conn_len
    conn2 = [{"points": [[_r(conn2_x0), _r(zz_end_y)], [_r(conn2_x1), _r(zz_end_y)]], "width": _r(width), "closed": False}]

    # Section 3: loop translated to (conn2_x1, zz_end_y)
    loop_raw, _ = _build_loop(rng, width, cfg)
    c3 = _translate_corridors(loop_raw, conn2_x1, zz_end_y)

    corridors = c1 + conn1 + c2 + conn2 + c3
    start = [_r(start_offset), 0.0, 0.0]

    # Per-section waypoint lists for existing tools
    if world_id == "mine_combined_video":
        # : line-of-sight vertex-aligned goals (10-14 goals, 3-9.5 m apart, all within 12 m LiDAR range)
        # so every next goal is already inside the live SLAM /map (prevents out_of_bounds around blind bends).
        zz_pts = c2[0]["points"]
        lp_pts = c3[0]["points"]
        br_pts = c3[1]["points"]
        # Straight entry from start (1,0) to first zigzag vertex (zz_pts[1])
        v0x = float(zz_pts[1][0])
        sec1_wps = [
            [_r(6.5), 0.0, 0.0],
            [_r(min(13.0, v0x - 6.0)), 0.0, 0.0],
        ]
        # Zigzag vertices (all direct line-of-sight along segments)
        sec2_wps = []
        for idx in range(1, len(zz_pts)):
            px, py = float(zz_pts[idx][0]), float(zz_pts[idx][1])
            if idx + 1 < len(zz_pts):
                nx, ny = float(zz_pts[idx + 1][0]), float(zz_pts[idx + 1][1])
            else:
                nx, ny = float(lp_pts[1][0]), float(lp_pts[1][1])
            yaw = math.atan2(ny - py, nx - px)
            # Pull first vertex slightly before bend so rover sees around corner,
            # and pull final zigzag vertex back along incoming segment so it stays centered (0.9 m from walls).
            if idx == 1:
                px = max(px - 0.35, sec1_wps[-1][0] + 3.5)
            elif idx == len(zz_pts) - 1:
                prev_x, prev_y = float(zz_pts[idx - 1][0]), float(zz_pts[idx - 1][1])
                px = px - 0.15 * (px - prev_x)
                py = py - 0.15 * (py - prev_y)
            sec2_wps.append([_r(px), _r(py), _r(yaw)])
        # Loop entry past partial rockfall -> bottom-right corner -> branch junction -> working face
        lx0, ly0 = float(lp_pts[0][0]), float(lp_pts[0][1])
        lx1, ly1 = float(lp_pts[1][0]), float(lp_pts[1][1])
        bx0, by0 = float(br_pts[0][0]), float(br_pts[0][1])
        bx1, by1 = float(br_pts[1][0]), float(br_pts[1][1])
        br_yaw = math.atan2(by1 - by0, bx1 - bx0)
        br_len = math.hypot(bx1 - bx0, by1 - by0)
        br_end_x = bx0 + max(0.0, br_len - 1.0) * math.cos(br_yaw)
        br_end_y = by0 + max(0.0, br_len - 1.0) * math.sin(br_yaw)
        sec3_wps = [
            [_r(lx0 + 1.5), _r(ly0), 0.0],
            [_r((lx0 + 1.5 + lx1) / 2.0), _r(ly0), 0.0],
            [_r(lx1), _r(ly1), _r(math.pi / 2.0)],
            [_r(bx0), _r(by0), _r(br_yaw)],
            [_r(br_end_x), _r(br_end_y), _r(br_yaw)],
        ]
    else:
        sec1_wps = _sample_polyline_waypoints(c1[0]["points"], wp_spacing, closed=False, skip_start_m=start_offset + 2.0)
        sec2_wps = _sample_polyline_waypoints(c2[0]["points"], wp_spacing, closed=False, skip_start_m=1.5)
        sec3_loop_wps = _sample_polyline_waypoints(c3[0]["points"], wp_spacing, closed=True, skip_start_m=2.0)
        sec3_branch_wps = _sample_polyline_waypoints(c3[1]["points"], wp_spacing, closed=False, skip_start_m=2.0)
        sec3_wps = sec3_loop_wps + sec3_branch_wps

    sections = {
        "corridor_long": {"waypoints": sec1_wps},
        "zigzag": {"waypoints": sec2_wps},
        "loop": {"waypoints": sec3_wps},
    }
    goals: list[dict[str, Any]] = []
    g_idx = 1
    for sec_name in ("corridor_long", "zigzag", "loop"):
        for wp in sections[sec_name]["waypoints"]:
            goals.append(
                {
                    "id": f"G{g_idx:02d}",
                    "section": sec_name,
                    "pos": wp,
                    "expected_unreachable": False,
                }
           )
            g_idx += 1

    return {
        "corridors": corridors,
        "start": start,
        "sections": sections,
        "goals": goals,
        "ramp_anchor": {"x_start": 6.0, "y": 0.0, "yaw": 0.0, "corridor_len": corr_len},
        "rockfall_anchor": {
            "x": (conn2_x0 + conn2_x1) / 2.0,
            "y": zz_end_y,
            "yaw": 0.0,
            "downstream_sections": {"loop"},
        },
    }


def _place_wall_roughness(
    rng: np.random.Generator,
    corridors: list[dict[str, Any]],
    free_poly: Polygon,
    start: list[float],
    goals: list[dict[str, Any]],
    height: float,
    max_protrusion: float,
    avoid_polys: list[Polygon],
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    if max_protrusion <= 0.0:
        return []
    rcfg = cfg["features"]["wall_roughness"]
    min_free_w = float(rcfg["min_free_width_m"])
    excl_r = float(rcfg["exclusion_radius_m"])
    min_edge_len = float(rcfg["min_edge_length_m"])
    sp_lo = float(rcfg["spacing_min_m"])
    sp_hi = float(rcfg["spacing_max_m"])
    bulge_lo, bulge_hi = float(rcfg["bulge_length_min_m"]), float(rcfg["bulge_length_max_m"])
    boulder_lo, boulder_hi = float(rcfg["boulder_length_min_m"]), float(rcfg["boulder_length_max_m"])
    min_prot = min(float(rcfg["min_protrusion_m"]), max_protrusion)

    # Collect exclusion centres: start, every goal, and every corridor vertex (junction/bend/end).
    excl_pts: list[Point] = [Point(start[0], start[1])]
    for g in goals:
        excl_pts.append(Point(g["pos"][0], g["pos"][1]))
    for c in corridors:
        for pt in c["points"]:
            excl_pts.append(Point(pt[0], pt[1]))

    wall_features: list[dict[str, Any]] = []
    placed_polys: list[Polygon] = []
    rings = [free_poly.exterior] + list(free_poly.interiors)

    wf_idx = 1
    for ring in rings:
        coords = list(ring.coords)
        for i in range(len(coords) - 1):
            x0, y0 = coords[i]
            x1, y1 = coords[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            if seg_len < min_edge_len:
                continue
            tx, ty = dx / seg_len, dy / seg_len
            yaw = math.atan2(dy, dx)
            # Inward normal pointing into free_poly
            nx, ny = -dy / seg_len, dx / seg_len
            mx_mid, my_mid = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            if not free_poly.contains(Point(mx_mid + nx * 0.05, my_mid + ny * 0.05)):
                nx, ny = -nx, -ny

            s = float(rng.uniform(1.0, sp_lo))
            while s < seg_len - 1.0:
                kind = "bulge" if rng.random() < 0.55 else "boulder"
                if kind == "bulge":
                    feat_len = float(rng.uniform(bulge_lo, bulge_hi))
                    prot = float(rng.uniform(min_prot, max_protrusion * 0.85))
                else:
                    feat_len = float(rng.uniform(boulder_lo, boulder_hi))
                    prot = float(rng.uniform(max(min_prot, max_protrusion * 0.5), max_protrusion))
                prot = min(prot, max_protrusion)

                if s - feat_len / 2.0 < 0.4 or s + feat_len / 2.0 > seg_len - 0.4:
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue

                wx = x0 + tx * s
                wy = y0 + ty * s
                cx = wx + nx * (prot / 2.0)
                cy = wy + ny * (prot / 2.0)
                fp = _rotated_rect(cx, cy, feat_len, prot, yaw)

                # Must lie inside free_poly
                if not free_poly.buffer(1e-3).contains(fp):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue

                # Exclusion check: >= 1.0 m from start, any goal, or any junction centre
                if any(fp.distance(ep) < excl_r for ep in excl_pts):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue

                # Avoid ramps, rockfall, pits, and existing wall features
                if any(ap.buffer(0.35).intersects(fp) for ap in avoid_polys):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue
                if any(pp.buffer(0.25).intersects(fp) for pp in placed_polys):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue

                # Guarantee >= min_free_width_m (1.0 m) unobstructed passage across from this feature
                clr_w = min_free_w + 0.02
                clr_cx = wx + nx * (prot + clr_w / 2.0)
                clr_cy = wy + ny * (prot + clr_w / 2.0)
                clr_box = _rotated_rect(clr_cx, clr_cy, feat_len + 0.20, clr_w, yaw)
                if not free_poly.contains(clr_box):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue
                if any(pp.intersects(clr_box) for pp in placed_polys):
                    s += float(rng.uniform(sp_lo, sp_hi))
                    continue

                placed_polys.append(fp)
                wall_features.append(
                    {
                        "id": f"WF{wf_idx:02d}",
                        "kind": kind,
                        "pos": [_r(cx), _r(cy)],
                        "size": [_r(feat_len), _r(prot), _r(height)],
                        "yaw": _r(yaw),
                        "protrusion": _r(prot),
                        "z_min": 0.0,
                        "z_max": _r(height),
                    }
               )
                wf_idx += 1
                s += feat_len / 2.0 + float(rng.uniform(sp_lo, sp_hi))

    return wall_features


def _place_rockfall(
    rng: np.random.Generator,
    anchor: dict[str, Any],
    width: float,
    variant: str,
    t_spawn: float,
    cfg: dict[str, Any],
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    if variant not in ("partial", "full"):
        raise ValueError(f"Unsupported rockfall variant '{variant}'. Expected 'partial' or 'full'.")
    rfcfg = cfg["features"]["rockfall"]
    fcfg = cfg["features"]
    max_floor_obs = float(fcfg["max_floor_obstacle_m"])
    lidar_vis_min = float(fcfg["lidar_visible_min_m"])
    h_min = float(rfcfg["min_boulder_height_m"])
    h_max = float(rfcfg["max_boulder_height_m"])
    min_passage = float(rfcfg["partial_min_passage_m"])

    ax, ay = float(anchor["x"]), float(anchor["y"])
    boulders: list[dict[str, Any]] = []

    if variant == "partial":
        # 2-3 boulders on one side (+y wall), leaving >= max(0.90, min_passage) m clear passage on -y side.
        max_intrusion = max(0.35, width - (min_passage + 0.08))
        n_b = int(rng.integers(int(rfcfg["boulder_count_min"]), int(rfcfg["boulder_count_max"]) + 1))
        x_offsets = [-0.45, 0.0, 0.45] if n_b == 3 else [-0.30, 0.30]
        max_used = 0.0
        for idx in range(n_b):
            sx = float(rng.uniform(0.38, 0.50))
            sy = float(rng.uniform(max(0.35, max_intrusion * 0.65), max_intrusion))
            sz = float(rng.uniform(h_min, h_max))
            if max_floor_obs < sz < lidar_vis_min:
                sz = lidar_vis_min
            bx = ax + x_offsets[idx]
            by = ay + width / 2.0 - sy / 2.0 - 0.02
            max_used = max(max_used, sy + 0.02)
            boulders.append(
                {
                    "id": f"rockfall_00_b{idx}",
                    "event_id": "rockfall_00",
                    "variant": "partial",
                    "pos": [_r(bx), _r(by)],
                    "size": [_r(sx), _r(sy), _r(sz)],
                    "t_spawn": _r(t_spawn),
                }
           )
        passage_w = max(0.0, width - max_used)
    else:
        # Full block: 3 boulders spanning the full corridor width so rover cannot pass.
        n_b = 3
        cell_y = width / n_b
        for idx in range(n_b):
            sx = float(rng.uniform(0.45, 0.58))
            sy = cell_y + 0.02
            sz = float(rng.uniform(h_min, h_max))
            if max_floor_obs < sz < lidar_vis_min:
                sz = lidar_vis_min
            bx = ax + (idx - 1) * 0.06
            by = ay - width / 2.0 + (idx + 0.5) * cell_y
            boulders.append(
                {
                    "id": f"rockfall_00_b{idx}",
                    "event_id": "rockfall_00",
                    "variant": "full",
                    "pos": [_r(bx), _r(by)],
                    "size": [_r(sx), _r(sy), _r(sz)],
                    "t_spawn": _r(t_spawn),
                }
           )
        passage_w = 0.0

    event = {
        "event_id": "rockfall_00",
        "variant": variant,
        "t_spawn_s": _r(t_spawn),
        "center": [_r(ax), _r(ay)],
        "corridor_width_m": _r(width),
        "passage_width_m": _r(passage_w),
        "expected_unreachable": bool(variant == "full"),
        "boulders": [
            {"id": b["id"], "pos": b["pos"], "size": b["size"]}
            for b in boulders
        ],
    }
    return boulders, event


def _place_features(
    rng: np.random.Generator,
    world_id: str,
    corridors: list[dict[str, Any]],
    free_poly: Polygon,
    start: list[float],
    height: float,
    cfg: dict[str, Any],
    rubble_height_max: float | None = None,
    avoid_footprints: list[Polygon] | None = None,
) -> dict[str, list[dict[str, Any]]]:
    gcfg = cfg["generators"][world_id]
    fcfg = cfg["features"]
    start_pt = Point(start[0], start[1])
    start_clearance = float(cfg["defaults"]["start_clearance_m"])

    candidates = _sample_corridor_center_points(corridors, step=1.0)
    rng.shuffle(candidates)

    occupied_footprints: list[Polygon] = list(avoid_footprints) if avoid_footprints else []

    def _can_place(cx: float, cy: float, sx: float, sy: float) -> bool:
        if start_pt.distance(Point(cx, cy)) < start_clearance:
            return False
        fp = box(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0)
        if not free_poly.contains(fp):
            return False
        for existing in occupied_footprints:
            if existing.buffer(0.25).intersects(fp):
                return False
        return True

    def _pop_valid(sx: float, sy: float) -> tuple[float, float] | None:
        for idx, (cx, cy) in enumerate(candidates):
            if _can_place(cx, cy, sx, sy):
                candidates.pop(idx)
                occupied_footprints.append(box(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0))
                return cx, cy
        return None

    pits: list[dict[str, Any]] = []
    pit_sx, pit_sy = float(fcfg["pit_size_m"][0]), float(fcfg["pit_size_m"][1])
    pit_depth = float(fcfg["pit_depth_m"])
    for _ in range(int(gcfg["num_pits"])):
        pos = _pop_valid(pit_sx, pit_sy)
        if pos is not None:
            pits.append(
                {
                    "center": [_r(pos[0]), _r(pos[1])],
                    "size": [_r(pit_sx), _r(pit_sy)],
                    "depth": _r(pit_depth),
                }
           )

    rubble: list[dict[str, Any]] = []
    if world_id == "climb":
        lane_sep = float(gcfg["lane_separation_m"])
        width = float(corridors[0]["width"])
        ridge_len = float(gcfg["ridge_length_m"])
        spacing = float(gcfg["ridge_spacing_m"])
        first_x = float(gcfg["first_ridge_x_m"])
        half_w = width / 2.0
        for idx, h in enumerate(gcfg["ridge_heights_m"]):
            rx = first_x + idx * spacing
            rubble.append(
                {
                    "pos": [_r(rx), 0.0],
                    "size": [_r(ridge_len), _r(width)],
                    "height": _r(float(h)),
                    "lane": 1,
                    "kind": "full_ridge",
                }
           )
            rubble.append(
                {
                    "pos": [_r(rx), _r(lane_sep + half_w / 2.0)],
                    "size": [_r(ridge_len), _r(half_w)],
                    "height": _r(float(h)),
                    "lane": 2,
                    "kind": "half_box",
                }
           )
        return {
            "pits": [],
            "rubble": rubble,
            "blocks": [],
            "ramps": [],
            "markers": [],
            "gas_sources": [],
        }

    max_floor_obs = float(fcfg["max_floor_obstacle_m"])
    lidar_vis_min = float(fcfg["lidar_visible_min_m"])
    rub_sx, rub_sy = float(fcfg["rubble_size_m"][0]), float(fcfg["rubble_size_m"][1])
    rub_h_min = float(fcfg["rubble_height_min_m"])
    rub_h_max = float(rubble_height_max) if rubble_height_max is not None else float(fcfg["rubble_height_max_m"])
    if rub_h_max < rub_h_min:
        rub_h_min = rub_h_max * 0.5
    for _ in range(int(gcfg["num_rubble"])):
        pos = _pop_valid(rub_sx, rub_sy)
        if pos is not None:
            h = float(rng.uniform(rub_h_min, rub_h_max))
            #  obstacle policy: clamp floor rubble/ridges in the forbidden band
            # (max_floor_obstacle_m < top < lidar_visible_min_m) down to max_floor_obstacle_m.
            if max_floor_obs < h < lidar_vis_min:
                h = max_floor_obs
            rubble.append(
                {
                    "pos": [_r(pos[0]), _r(pos[1])],
                    "size": [_r(rub_sx), _r(rub_sy)],
                    "height": _r(h),
                }
           )

    blocks: list[dict[str, Any]] = []
    blk_sx, blk_sy, blk_sz = [float(v) for v in fcfg["block_size_m"]]
    if max_floor_obs < blk_sz < lidar_vis_min:
        blk_sz = lidar_vis_min
    blk_t_spawn = float(fcfg["block_t_spawn_s"])
    for _ in range(int(gcfg["num_blocks"])):
        pos = _pop_valid(blk_sx, blk_sy)
        if pos is not None:
            blocks.append(
                {
                    "pos": [_r(pos[0]), _r(pos[1])],
                    "size": [_r(blk_sx), _r(blk_sy), _r(blk_sz)],
                    "t_spawn": _r(blk_t_spawn),
                }
           )

    markers: list[dict[str, Any]] = []
    n_markers = int(gcfg["num_markers"])
    if n_markers > 0:
        ext_coords = list(free_poly.exterior.coords)
        wall_edges = []
        for i in range(len(ext_coords) - 1):
            x0, y0 = ext_coords[i]
            x1, y1 = ext_coords[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            if seg_len >= 1.0:
                mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
                # Test both normals to pick the inward-pointing one.
                nx, ny = -dy / seg_len, dx / seg_len
                eps = 0.05
                if not free_poly.contains(Point(mx + nx * eps, my + ny * eps)):
                    nx, ny = -nx, -ny
                wall_edges.append((mx, my, nx, ny))

        surfaces = ["wall", "ceiling", "floor"]
        wall_z = height * float(fcfg["marker_wall_z_frac"])
        m_off = float(fcfg["marker_offset_m"])
        center_pool = _sample_corridor_center_points(corridors, step=2.0)
        rng.shuffle(center_pool)
        rng.shuffle(wall_edges)

        for idx in range(n_markers):
            surf = surfaces[idx % len(surfaces)]
            mid = f"M{idx + 1:02d}"
            if surf == "wall" and wall_edges:
                mx, my, nx, ny = wall_edges[idx % len(wall_edges)]
                markers.append(
                    {
                        "id": mid,
                        "surface": "wall",
                        "pos": [_r(mx + nx * m_off), _r(my + ny * m_off), _r(wall_z)],
                        "normal": [_r(nx), _r(ny), 0.0],
                    }
               )
            elif surf == "ceiling" and center_pool:
                cx, cy = center_pool[idx % len(center_pool)]
                markers.append(
                    {
                        "id": mid,
                        "surface": "ceiling",
                        "pos": [_r(cx), _r(cy), _r(height - m_off)],
                        "normal": [0.0, 0.0, -1.0],
                    }
               )
            elif center_pool:
                cx, cy = center_pool[idx % len(center_pool)]
                markers.append(
                    {
                        "id": mid,
                        "surface": "floor",
                        "pos": [_r(cx), _r(cy), _r(m_off)],
                        "normal": [0.0, 0.0, 1.0],
                    }
               )

    gas_sources: list[dict[str, Any]] = []
    species_list = list(fcfg["gas_species"])
    g_min = float(fcfg["gas_strength_min"])
    g_max = float(fcfg["gas_strength_max"])
    gas_pool = _sample_corridor_center_points(corridors, step=2.5)
    rng.shuffle(gas_pool)
    for idx in range(int(gcfg["num_gas_sources"])):
        if idx < len(gas_pool):
            gx, gy = gas_pool[idx]
            gas_sources.append(
                {
                    "pos": [_r(gx), _r(gy), _r(height * 0.25)],
                    "species": str(species_list[idx % len(species_list)]),
                    "strength": _r(float(rng.uniform(g_min, g_max))),
                }
           )

    return {
        "pits": pits,
        "rubble": rubble,
        "blocks": blocks,
        "ramps": [],  # Schema only; ramps are not implemented in baseline.
        "markers": markers,
        "gas_sources": gas_sources,
    }


def make_world(
    world_id: str,
    seed: int,
    params: dict[str, Any] | None = None,
    config_path: Path | None = None,
) -> dict[str, Any]:
    """Generate a deterministic, sim-agnostic tunnel world specification."""
    cfg = load_worlds_config(config_path)
    params = params or {}
    defaults = cfg["defaults"]

    width = float(params.get("width", defaults["width_m"]))
    height = float(params.get("height", defaults["height_m"]))

    if not (float(defaults["width_min_m"]) <= width <= float(defaults["width_max_m"])):
        raise ValueError(f"width {width} out of range [{defaults['width_min_m']}, {defaults['width_max_m']}]")
    if not (float(defaults["height_min_m"]) <= height <= float(defaults["height_max_m"])):
        raise ValueError(f"height {height} out of range [{defaults['height_min_m']}, {defaults['height_max_m']}]")

    rng = np.random.default_rng(int(seed))

    single_builders = {
        "corridor_long": _build_corridor_long,
        "zigzag": _build_zigzag,
        "loop": _build_loop,
        "climb": _build_climb,
    }
    ramp_worlds = {"ramp_5", "ramp_10", "ramp_15", "ramp_20"}
    supported = sorted(list(single_builders.keys()) + list(ramp_worlds) + ["mine_combined", "mine_combined_video"])
    if world_id not in supported:
        raise ValueError(f"Unknown world_id '{world_id}'. Supported: {supported}")

    gcfg = cfg["generators"][world_id]
    rcfg_ramps = cfg["features"]["ramps"]
    rubble_height_max = params.get("rubble_height_max", gcfg.get("rubble_height_max_m"))
    if rubble_height_max is not None:
        rubble_height_max = float(rubble_height_max)

    ramps: list[dict[str, Any]] = []
    sections: dict[str, Any] | None = None
    goals: list[dict[str, Any]] = []
    rockfall_anchor: dict[str, Any] | None = None
    avoid_footprints: list[Polygon] = []

    if world_id in single_builders:
        corridors, start = single_builders[world_id](rng, width, cfg)
        if world_id == "corridor_long":
            corr_len = float(gcfg["length_m"])
            rockfall_anchor = {"x": corr_len / 2.0, "y": 0.0, "yaw": 0.0, "downstream_x": corr_len / 2.0}
    elif world_id in ramp_worlds:
        corridors, start, ramps, goals = _build_ramp_world(world_id, rng, width, cfg)
    else:
        combined = _build_mine_combined(rng, width, cfg, world_id=world_id)
        corridors = combined["corridors"]
        start = combined["start"]
        sections = combined["sections"]
        goals = combined["goals"]
        rockfall_anchor = combined["rockfall_anchor"]

        use_ramp_pair = bool(params.get("ramp_pair", gcfg.get("ramp_pair", False)))
        if use_ramp_pair:
            r_ang = float(params.get("ramp_angle_deg", gcfg.get("ramp_angle_deg", 10.0)))
            allowed = [float(a) for a in rcfg_ramps["allowed_angles_deg"]]
            if r_ang not in allowed:
                raise ValueError(f"ramp_angle_deg {r_ang} not in allowed {allowed}")
            r_len = float(params.get("ramp_length_m", gcfg.get("ramp_length_m", 3.5)))
            top_land = float(gcfg.get("ramp_top_landing_m", rcfg_ramps["top_landing_m"]))
            ra = combined["ramp_anchor"]
            x0 = float(ra["x_start"])
            y0 = float(ra["y"])
            z_top = r_len * math.tan(math.radians(r_ang))
            x1 = x0 + r_len
            x2 = x1 + top_land
            x3 = x2 + r_len
            ramps = [
                {
                    "id": "ramp_00",
                    "start": [_r(x0), _r(y0)],
                    "end": [_r(x1), _r(y0)],
                    "yaw": 0.0,
                    "angle_deg": _r(r_ang),
                    "length": _r(r_len),
                    "width": _r(width),
                    "landing_start_m": _r(x0 - float(defaults["start_offset_m"])),
                    "landing_end_m": _r(top_land),
                    "z_start": 0.0,
                    "z_end": _r(z_top),
                    "direction": "up",
                    "top_landing_length_m": _r(top_land),
                },
                {
                    "id": "ramp_01",
                    "start": [_r(x2), _r(y0)],
                    "end": [_r(x3), _r(y0)],
                    "yaw": 0.0,
                    "angle_deg": _r(r_ang),
                    "length": _r(r_len),
                    "width": _r(width),
                    "landing_start_m": _r(top_land),
                    "landing_end_m": _r(float(ra["corridor_len"]) - x3),
                    "z_start": _r(z_top),
                    "z_end": 0.0,
                    "direction": "down",
                    "top_landing_length_m": 0.0,
                },
            ]
            avoid_footprints.append(box(x0 - 1.0, y0 - width / 2.0, x3 + 1.0, y0 + width / 2.0))

    # Ensure ceiling clearance above any ramp surface is >= min_ceiling_clearance_m (1.2 m).
    if ramps:
        max_ramp_z = max(max(float(r["z_start"]), float(r["z_end"])) for r in ramps)
        min_clr = float(rcfg_ramps["min_ceiling_clearance_m"])
        margin_clr = float(rcfg_ramps["ceiling_margin_m"])
        height = max(height, max_ramp_z + min_clr + margin_clr)
        for r in ramps:
            rx0, ry0 = float(r["start"][0]), float(r["start"][1])
            rx1, ry1 = float(r["end"][0]), float(r["end"][1])
            top_l = float(r.get("top_landing_length_m", 0.0))
            avoid_footprints.append(
                box(min(rx0, rx1) - 0.5, min(ry0, ry1) - width / 2.0, max(rx0, rx1) + top_l + 0.5, max(ry0, ry1) + width / 2.0)
           )

    prelim_spec = {"corridors": corridors}
    free_poly = compute_free_space(prelim_spec)

    if not free_poly.contains(Point(start[0], start[1])):
        raise RuntimeError(f"Generated start pose {start} is outside free space for {world_id} s{seed}")

    # Optional rockfall event
    rockfall_variant = str(params.get("rockfall", gcfg.get("rockfall", "none")) or "none").lower()
    rockfall_events: list[dict[str, Any]] = []
    rockfall_blocks: list[dict[str, Any]] = []
    if rockfall_variant != "none":
        if rockfall_anchor is None:
            raise ValueError(f"rockfall is not configured for world_id '{world_id}'")
        rf_t = float(params.get("rockfall_t_spawn", gcfg.get("rockfall_t_spawn_s", cfg["features"]["rockfall"]["default_t_spawn_s"])))
        rng_rf = np.random.default_rng(int(seed) + 20000)
        rockfall_blocks, rf_event = _place_rockfall(rng_rf, rockfall_anchor, width, rockfall_variant, rf_t, cfg)
        rockfall_events.append(rf_event)
        ax, ay = float(rockfall_anchor["x"]), float(rockfall_anchor["y"])
        avoid_footprints.append(box(ax - 1.5, ay - width / 2.0, ax + 1.5, ay + width / 2.0))
        if rockfall_variant == "full":
            downstream_secs = rockfall_anchor.get("downstream_sections", set())
            downstream_x = rockfall_anchor.get("downstream_x")
            for g in goals:
                if g.get("section") in downstream_secs or (downstream_x is not None and g["pos"][0] > float(downstream_x)):
                    g["expected_unreachable"] = True

    features = _place_features(
        rng,
        world_id,
        corridors,
        free_poly,
        start,
        height,
        cfg,
        rubble_height_max=rubble_height_max,
        avoid_footprints=avoid_footprints if avoid_footprints else None,
   )
    if ramps:
        features["ramps"] = ramps
    if rockfall_blocks:
        features["blocks"] = list(features.get("blocks", [])) + rockfall_blocks
        features["rockfall"] = rockfall_events

    # Optional wall roughness (uses separate RNG stream so single worlds are untouched when 0)
    wall_roughness = float(params.get("wall_roughness", gcfg.get("wall_roughness_m", 0.0)))
    if wall_roughness > 0.0:
        wr_seed = int(params.get("wall_roughness_seed", int(seed) + 10000))
        rng_wr = np.random.default_rng(wr_seed)
        pit_polys = [
            box(
                float(p["center"][0]) - float(p["size"][0]) / 2.0,
                float(p["center"][1]) - float(p["size"][1]) / 2.0,
                float(p["center"][0]) + float(p["size"][0]) / 2.0,
                float(p["center"][1]) + float(p["size"][1]) / 2.0,
           )
            for p in features.get("pits", [])
        ]
        wf_goals = goals
        if not wf_goals and world_id == "corridor_long":
            wf_goals = [
                {"id": "G01", "section": "corridor_long", "pos": [_r(float(gcfg["length_m"]) - 1.5), 0.0, 0.0], "expected_unreachable": False}
            ]
        wall_features = _place_wall_roughness(
            rng_wr,
            corridors,
            free_poly,
            start,
            wf_goals,
            height,
            wall_roughness,
            avoid_footprints + pit_polys,
            cfg,
       )
        features["wall_features"] = wall_features

    spec: dict[str, Any] = {
        "world_id": world_id,
        "seed": int(seed),
        "start": start,
        "height": _r(height),
        "corridors": corridors,
        "features": features,
    }
    if wall_roughness > 0.0:
        spec["wall_roughness_m"] = _r(wall_roughness)
        spec["wall_roughness_seed"] = int(params.get("wall_roughness_seed", int(seed) + 10000))
    if rubble_height_max is not None:
        spec["rubble_height_max_m"] = _r(rubble_height_max)
    if sections is not None:
        spec["sections"] = sections
    if goals:
        spec["goals"] = goals
    return spec


def write_world_yaml(spec: dict[str, Any], out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        yaml.safe_dump(spec, fh, sort_keys=False)
    return out_path


def write_world_metadata(spec: dict[str, Any], out_path: Path) -> Path:
    """Write world metadata JSON (rockfall spawn times/positions, ramps, sections, goals, parameters)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    feats = spec.get("features", {})
    meta = {
        "world_id": spec["world_id"],
        "seed": spec["seed"],
        "start": spec["start"],
        "height_m": spec["height"],
        "wall_roughness_m": spec.get("wall_roughness_m", 0.0),
        "wall_roughness_seed": spec.get("wall_roughness_seed"),
        "rubble_height_max_m": spec.get("rubble_height_max_m"),
        "num_wall_features": len(feats.get("wall_features", [])),
        "ramps": feats.get("ramps", []),
        "rockfall": feats.get("rockfall", []),
        "sections": spec.get("sections", {}),
        "goals": spec.get("goals", []),
    }
    out_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return out_path


def render_world_preview(spec: dict[str, Any], free_poly: Polygon, out_png: Path, title: str | None = None) -> Path:
    """Render a top-down matplotlib preview PNG directly from the world spec (no sim render)."""
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib.patches import Polygon as MplPolygon, Rectangle
    import matplotlib.pyplot as plt

    minx, miny, maxx, maxy = free_poly.bounds
    span_x = max(maxx - minx, 4.0)
    span_y = max(maxy - miny, 4.0)
    aspect = span_x / span_y
    fig_w = min(16.0, max(8.0, 5.5 * min(aspect, 2.8)))
    fig_h = min(10.0, max(4.2, fig_w / max(aspect, 1.0) + 1.2))
    fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=150)

    # Free corridor polygon
    ext_xy = np.asarray(free_poly.exterior.coords)
    ax.add_patch(MplPolygon(ext_xy, closed=True, facecolor="#e8e8e8", edgecolor="#222222", linewidth=1.6, label="Corridor"))
    for interior in free_poly.interiors:
        ax.add_patch(MplPolygon(np.asarray(interior.coords), closed=True, facecolor="#444444", edgecolor="#222222", linewidth=1.4))

    feats = spec.get("features", {})

    # Ramps + top landings
    for idx, r in enumerate(feats.get("ramps", [])):
        rx0, ry0 = float(r["start"][0]), float(r["start"][1])
        rx1, ry1 = float(r["end"][0]), float(r["end"][1])
        rw = float(r["width"])
        rcx, rcy = (rx0 + rx1) / 2.0, (ry0 + ry1) / 2.0
        rlen = math.hypot(rx1 - rx0, ry1 - ry0)
        poly = _rotated_rect(rcx, rcy, rlen, rw, float(r["yaw"]))
        fc = "#ffd580" if r.get("direction") == "up" else "#a8d8ea"
        ax.add_patch(MplPolygon(np.asarray(poly.exterior.coords), closed=True, facecolor=fc, edgecolor="#cc7a00", linewidth=1.2, alpha=0.85, label="Ramp" if idx == 0 else None))
        ax.annotate(
            f"{r['direction'].upper()} {r['angle_deg']:.0f}°",
            (rcx, rcy),
            ha="center",
            va="center",
            fontsize=7.5,
            fontweight="bold",
            color="#332200",
       )
        top_l = float(r.get("top_landing_length_m", 0.0))
        if top_l > 0.0:
            yaw = float(r["yaw"])
            tcx = rx1 + (top_l / 2.0) * math.cos(yaw)
            tcy = ry1 + (top_l / 2.0) * math.sin(yaw)
            tpoly = _rotated_rect(tcx, tcy, top_l, rw, yaw)
            ax.add_patch(MplPolygon(np.asarray(tpoly.exterior.coords), closed=True, facecolor="#d9f2d9", edgecolor="#2e7d32", linestyle="--", linewidth=1.0, alpha=0.7, label="Top landing" if idx == 0 else None))

    # Wall roughness features
    for idx, wf in enumerate(feats.get("wall_features", [])):
        wx, wy = float(wf["pos"][0]), float(wf["pos"][1])
        wl, wp, _wh = [float(v) for v in wf["size"]]
        poly = _rotated_rect(wx, wy, wl, wp, float(wf["yaw"]))
        ax.add_patch(MplPolygon(np.asarray(poly.exterior.coords), closed=True, facecolor="#6d4c41", edgecolor="#3e2723", linewidth=0.9, alpha=0.9, label="Wall roughness" if idx == 0 else None))

    # Pits
    for idx, pit in enumerate(feats.get("pits", [])):
        px, py = float(pit["center"][0]), float(pit["center"][1])
        psx, psy = float(pit["size"][0]), float(pit["size"][1])
        ax.add_patch(Rectangle((px - psx / 2.0, py - psy / 2.0), psx, psy, facecolor="#80deea", edgecolor="#006064", linestyle="--", linewidth=1.0, label="Pit" if idx == 0 else None))

    # Rubble
    for idx, rub in enumerate(feats.get("rubble", [])):
        rx, ry = float(rub["pos"][0]), float(rub["pos"][1])
        rsx, rsy = float(rub["size"][0]), float(rub["size"][1])
        ax.add_patch(Rectangle((rx - rsx / 2.0, ry - rsy / 2.0), rsx, rsy, facecolor="#ff9800", edgecolor="#e65100", linewidth=0.9, alpha=0.85, label="Rubble" if idx == 0 else None))

    # Rockfall / blocks
    for idx, blk in enumerate(feats.get("blocks", [])):
        bx, by = float(blk["pos"][0]), float(blk["pos"][1])
        bsx, bsy = float(blk["size"][0]), float(blk["size"][1])
        ax.add_patch(Rectangle((bx - bsx / 2.0, by - bsy / 2.0), bsx, bsy, facecolor="#c62828", edgecolor="#4a0000", linewidth=1.0, alpha=0.9, label="Rockfall / block" if idx == 0 else None))

    # Start & goals
    sx, sy = float(spec["start"][0]), float(spec["start"][1])
    ax.scatter([sx], [sy], c="#00c853", edgecolors="black", s=75, zorder=8, label="Start")
    for idx, g in enumerate(spec.get("goals", [])):
        gx, gy = float(g["pos"][0]), float(g["pos"][1])
        unreach = bool(g.get("expected_unreachable", False))
        ax.scatter(
            [gx],
            [gy],
            c="#d50000" if unreach else "#1565c0",
            marker="x" if unreach else "o",
            edgecolors="black" if not unreach else None,
            s=45,
            zorder=8,
            label=("Goal (unreachable)" if unreach else "Goal") if idx == 0 else None,
       )

    ax.set_xlim(minx - 1.2, maxx + 1.2)
    ax.set_ylim(miny - 1.2, maxy + 1.2)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title(title or f"{spec['world_id']} (seed {spec['seed']}, h={spec['height']:.2f}m)", fontsize=10)
    ax.legend(loc="upper right", fontsize=7.5, framealpha=0.88)
    ax.grid(True, linestyle=":", alpha=0.35)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return out_png
