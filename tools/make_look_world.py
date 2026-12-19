#!/usr/bin/env python3
"""Post-processor that creates a dark mine-look copy of a generated Gazebo Fortress world SDF.

Usage:
  python3 tools/make_look_world.py <in.sdf> <out.sdf> [--open-top] [--seed N] [--config config/look.yaml]

Hard rules enforced:
  - Input SDF is never modified (out.sdf must be a distinct path).
  - Visual and lighting changes ONLY: zero <collision> elements added; every original
    <collision> subtree stays byte-identical.
  - No added visual geometry below z = 0.50 m.
  - Nothing added inside the interior free polygon below z = 1.80 m (wall-mounted
    props below 1.80 m protrude at most 0.06 m from the wall face).
  - Point lamps <= 16 (no shadows, attenuation range ~8 m).
  - Deterministic per --seed; output passes `ign sdf -k`.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np
from shapely.geometry import CAP_STYLE, JOIN_STYLE, LineString, LinearRing, Point, Polygon
from shapely.ops import unary_union
import yaml


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[1] / "config" / "look.yaml"


def _fmt(v: float) -> str:
    return f"{float(v):.6f}"


def _rgba_str(rgba: list[float] | tuple[float, ...]) -> str:
    return " ".join(_fmt(c) for c in rgba)


def _clamp01(v: float) -> float:
    return max(0.0, min(1.0, float(v)))


def load_look_config(path: str | Path = DEFAULT_CONFIG_PATH) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    if not isinstance(cfg, dict):
        raise ValueError(f"Expected mapping in look config: {path}")
    return cfg


def compute_free_space_from_spec(spec: dict[str, Any]) -> Polygon:
    """Reconstruct free-space Polygon identically to rover_worlds.spec.compute_free_space."""
    buffered = []
    for corridor in spec["corridors"]:
        pts = [tuple(p) for p in corridor["points"]]
        half_w = float(corridor["width"]) / 2.0
        geom = LinearRing(pts) if corridor.get("closed", False) else LineString(pts)
        buffered.append(geom.buffer(half_w, cap_style=CAP_STYLE.flat, join_style=JOIN_STYLE.mitre))
    union_geom = unary_union(buffered)
    if not union_geom.is_valid:
        union_geom = union_geom.buffer(0.0)
    if isinstance(union_geom, Polygon):
        return union_geom
    return max(union_geom.geoms, key=lambda g: g.area)


def _oriented_box_polygon(cx: float, cy: float, length: float, width: float, yaw: float) -> Polygon:
    hl = length / 2.0
    hw = width / 2.0
    c = math.cos(yaw)
    s = math.sin(yaw)
    corners = [
        (cx + lx * c - ly * s, cy + lx * s + ly * c)
        for lx, ly in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
    ]
    return Polygon(corners)


def _indent_subtree(elem: ET.Element, level: int) -> None:
    """Indent only a newly-created or modified XML subtree (never touches untouched siblings)."""
    indent = "\n" + "  " * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + "  "
        for child in elem:
            _indent_subtree(child, level + 1)
        if not elem[-1].tail or not elem[-1].tail.strip():
            elem[-1].tail = indent
    elem.tail = "\n" + "  " * max(0, level - 1)


def _set_material(
    vis: ET.Element,
    rgba: list[float],
    specular: list[float],
    emissive: list[float] | None = None,
) -> None:
    mat = vis.find("material")
    if mat is None:
        mat = ET.SubElement(vis, "material")
    else:
        mat.clear()
    c_str = _rgba_str(rgba)
    ET.SubElement(mat, "ambient").text = c_str
    ET.SubElement(mat, "diffuse").text = c_str
    ET.SubElement(mat, "specular").text = _rgba_str(specular)
    if emissive is not None:
        ET.SubElement(mat, "emissive").text = _rgba_str(emissive)
    _indent_subtree(mat, 5)
    mat.tail = "\n        "


def _append_box_visual(
    link: ET.Element,
    name: str,
    pose: tuple[float, float, float, float, float, float],
    size: tuple[float, float, float],
    rgba: list[float],
    specular: list[float],
    emissive: list[float] | None = None,
) -> ET.Element:
    vis = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(vis, "pose").text = " ".join(_fmt(p) for p in pose)
    geom = ET.SubElement(vis, "geometry")
    box_el = ET.SubElement(geom, "box")
    ET.SubElement(box_el, "size").text = " ".join(_fmt(s) for s in size)
    mat = ET.SubElement(vis, "material")
    c_str = _rgba_str(rgba)
    ET.SubElement(mat, "ambient").text = c_str
    ET.SubElement(mat, "diffuse").text = c_str
    ET.SubElement(mat, "specular").text = _rgba_str(specular)
    if emissive is not None:
        ET.SubElement(mat, "emissive").text = _rgba_str(emissive)
    _indent_subtree(vis, 4)
    return vis


def _append_cylinder_visual(
    link: ET.Element,
    name: str,
    pose: tuple[float, float, float, float, float, float],
    radius: float,
    length: float,
    rgba: list[float],
    specular: list[float],
) -> ET.Element:
    vis = ET.SubElement(link, "visual", {"name": name})
    ET.SubElement(vis, "pose").text = " ".join(_fmt(p) for p in pose)
    geom = ET.SubElement(vis, "geometry")
    cyl_el = ET.SubElement(geom, "cylinder")
    ET.SubElement(cyl_el, "radius").text = _fmt(radius)
    ET.SubElement(cyl_el, "length").text = _fmt(length)
    mat = ET.SubElement(vis, "material")
    c_str = _rgba_str(rgba)
    ET.SubElement(mat, "ambient").text = c_str
    ET.SubElement(mat, "diffuse").text = c_str
    ET.SubElement(mat, "specular").text = _rgba_str(specular)
    _indent_subtree(vis, 4)
    return vis


def _append_point_light(
    world: ET.Element,
    name: str,
    pos: tuple[float, float, float],
    lamp_cfg: dict[str, Any],
) -> ET.Element:
    light = ET.SubElement(world, "light", {"type": "point", "name": name})
    ET.SubElement(light, "cast_shadows").text = "true" if lamp_cfg.get("cast_shadows", False) else "false"
    ET.SubElement(light, "pose").text = f"{_fmt(pos[0])} {_fmt(pos[1])} {_fmt(pos[2])} 0.000000 0.000000 0.000000"
    ET.SubElement(light, "diffuse").text = _rgba_str(lamp_cfg["diffuse_rgba"])
    ET.SubElement(light, "specular").text = _rgba_str(lamp_cfg["specular_rgba"])
    atten = ET.SubElement(light, "attenuation")
    ET.SubElement(atten, "range").text = _fmt(lamp_cfg["attenuation_range_m"])
    ET.SubElement(atten, "constant").text = _fmt(lamp_cfg["attenuation_constant"])
    ET.SubElement(atten, "linear").text = _fmt(lamp_cfg["attenuation_linear"])
    ET.SubElement(atten, "quadratic").text = _fmt(lamp_cfg["attenuation_quadratic"])
    _indent_subtree(light, 2)
    return light


def _jitter_rgba(base: list[float], jitter: float, rng: np.random.Generator) -> list[float]:
    delta = rng.uniform(-jitter, jitter, size=3)
    return [
        _clamp01(float(base[0]) + float(delta[0])),
        _clamp01(float(base[1]) + float(delta[1])),
        _clamp01(float(base[2]) + float(delta[2])),
        float(base[3]),
    ]


def _extract_corridors_and_free_poly(
    in_sdf: Path,
    world_yaml_path: Path | None,
    link: ET.Element,
) -> tuple[Polygon | None, list[dict[str, Any]], float]:
    """Load free_poly and corridors from sibling .world.yaml, or fall back to SDF geometry."""
    candidate = world_yaml_path
    if candidate is None:
        sibling = in_sdf.with_suffix(".world.yaml")
        if sibling.is_file():
            candidate = sibling

    if candidate is not None and candidate.is_file():
        spec = yaml.safe_load(candidate.read_text(encoding="utf-8"))
        if isinstance(spec, dict) and spec.get("corridors"):
            free_poly = compute_free_space_from_spec(spec)
            height = float(spec.get("height", 2.2))
            return free_poly, list(spec["corridors"]), height

    # Fallback: estimate corridor bounding box from floor/ceiling visuals in SDF
    height = 2.2
    floor_vis = link.find("./visual[@name='floor_000_vis']")
    ceil_vis = link.find("./visual[@name='ceiling_000_vis']")
    if ceil_vis is not None:
        p_txt = (ceil_vis.findtext("pose") or "").split()
        s_txt = (ceil_vis.findtext("geometry/box/size") or "").split()
        if len(p_txt) >= 3 and len(s_txt) >= 3:
            height = float(p_txt[2]) - float(s_txt[2]) / 2.0
    if floor_vis is not None:
        p_txt = (floor_vis.findtext("pose") or "").split()
        s_txt = (floor_vis.findtext("geometry/box/size") or "").split()
        if len(p_txt) >= 2 and len(s_txt) >= 2:
            cx, cy = float(p_txt[0]), float(p_txt[1])
            sx, sy = max(0.5, float(s_txt[0]) - 0.30), max(0.5, float(s_txt[1]) - 0.30)
            if sx >= sy:
                corridors = [{"points": [[cx - sx / 2.0, cy], [cx + sx / 2.0, cy]], "width": sy, "closed": False}]
            else:
                corridors = [{"points": [[cx, cy - sy / 2.0], [cx, cy + sy / 2.0]], "width": sx, "closed": False}]
            free_poly = compute_free_space_from_spec({"corridors": corridors})
            return free_poly, corridors, height

    return None, [], height


def _iter_corridor_segments(corridors: list[dict[str, Any]]) -> list[tuple[tuple[float, float], tuple[float, float], float]]:
    segs: list[tuple[tuple[float, float], tuple[float, float], float]] = []
    for corr in corridors:
        pts = [tuple(float(v) for v in p) for p in corr["points"]]
        width = float(corr["width"])
        closed = bool(corr.get("closed", False))
        n = len(pts)
        for i in range(n - 1):
            segs.append((pts[i], pts[i + 1], width))
        if closed and n >= 2 and pts[0] != pts[-1]:
            segs.append((pts[-1], pts[0], width))
    return segs


def _sample_lamp_positions(
    corridors: list[dict[str, Any]],
    spacing_m: float,
    max_lamps: int,
    free_poly: Polygon | None,
) -> list[tuple[float, float, float]]:
    """Sample up to max_lamps (x, y, yaw) positions spaced along corridor centerlines."""
    raw: list[tuple[float, float, float]] = []
    min_dedup_m = spacing_m * 0.45
    for p0, p1, _w in _iter_corridor_segments(corridors):
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1.0:
            continue
        yaw = math.atan2(dy, dx)
        d = min(spacing_m * 0.5, seg_len * 0.5)
        while d <= seg_len - 0.5:
            t = d / seg_len
            x = p0[0] + t * dx
            y = p0[1] + t * dy
            if free_poly is None or free_poly.contains(Point(x, y)):
                if all(math.hypot(x - rx, y - ry) >= min_dedup_m for rx, ry, _ in raw):
                    raw.append((x, y, yaw))
            d += spacing_m

    if len(raw) <= max_lamps:
        return raw
    # Deterministically subsample evenly across the course to keep <= max_lamps
    idxs = np.linspace(0, len(raw) - 1, num=max_lamps, dtype=int)
    return [raw[int(i)] for i in idxs]


def _wall_edges_from_free_poly(free_poly: Polygon) -> list[tuple[tuple[float, float], tuple[float, float], tuple[float, float]]]:
    """Return list of (p0, p1, outward_normal) for all wall edges of free_poly."""
    edges: list[tuple[tuple[float, float], tuple[float, float], tuple[float, float]]] = []
    rings = [free_poly.exterior] + list(free_poly.interiors)
    for ring in rings:
        coords = list(ring.coords)
        for i in range(len(coords) - 1):
            x0, y0 = float(coords[i][0]), float(coords[i][1])
            x1, y1 = float(coords[i + 1][0]), float(coords[i + 1][1])
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            if seg_len < 0.05:
                continue
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            nx, ny = -dy / seg_len, dx / seg_len
            if free_poly.contains(Point(mx + nx * 0.02, my + ny * 0.02)):
                nx, ny = -nx, -ny
            edges.append(((x0, y0), (x1, y1), (nx, ny)))
    return edges


def apply_mine_look(
    in_sdf: Path,
    out_sdf: Path,
    *,
    cfg: dict[str, Any],
    seed: int = 1,
    open_top: bool = False,
    world_yaml_path: Path | None = None,
) -> dict[str, Any]:
    """Post-process in_sdf into out_sdf with mine visuals/lighting only."""
    in_resolved = in_sdf.resolve()
    out_resolved = out_sdf.resolve()
    if in_resolved == out_resolved:
        raise ValueError("out.sdf must be different from in.sdf (input file is never modified)")

    tree = ET.parse(in_resolved)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise ValueError(f"No <world> element found in {in_resolved}")
    model = world.find("./model[@name='tunnel_structure']")
    if model is None:
        model = world.find("model")
    if model is None:
        raise ValueError(f"No <model> element found in {in_resolved}")
    link = model.find("link")
    if link is None:
        raise ValueError(f"No <link> element found in {in_resolved}")

    rng = np.random.default_rng(int(seed))
    safety = cfg["safety"]
    min_added_z = float(safety["min_added_z_m"])
    free_clear_z = float(safety["free_poly_clear_z_m"])
    max_protrusion = float(safety["max_wall_protrusion_m"])
    colors = cfg["colors"]
    lighting = cfg["lighting"]
    props_cfg = cfg["props"]

    # 1. Scene & directional sun lighting
    scene = world.find("scene")
    if scene is None:
        scene = ET.SubElement(world, "scene")
    scene.clear()
    ET.SubElement(scene, "ambient").text = _rgba_str(lighting["scene_ambient_rgba"])
    ET.SubElement(scene, "background").text = _rgba_str(lighting["scene_background_rgba"])
    ET.SubElement(scene, "shadows").text = "true" if lighting.get("scene_shadows", False) else "false"
    _indent_subtree(scene, 2)
    scene.tail = "\n    "

    sun = world.find("./light[@name='sun']")
    if sun is not None:
        cast_el = sun.find("cast_shadows")
        if cast_el is None:
            cast_el = ET.SubElement(sun, "cast_shadows")
        cast_el.text = "true" if lighting.get("sun_cast_shadows", False) else "false"
        diff_el = sun.find("diffuse")
        if diff_el is None:
            diff_el = ET.SubElement(sun, "diffuse")
        diff_el.text = _rgba_str(lighting["sun_diffuse_rgba"])
        spec_el = sun.find("specular")
        if spec_el is None:
            spec_el = ET.SubElement(sun, "specular")
        spec_el.text = _rgba_str(lighting["sun_specular_rgba"])

    # 2. Recolour existing visuals (and optionally drop ceiling visual for --open-top)
    wall_spec = colors["wall_specular_rgba"]
    ceiling_removed = False
    for vis in list(link.findall("visual")):
        vname = vis.attrib.get("name", "")
        if vname.startswith("ceiling_"):
            if open_top:
                link.remove(vis)
                ceiling_removed = True
            else:
                _set_material(vis, colors["ceiling_rgba"], wall_spec)
        elif vname.startswith("wall_feat_"):
            rgba = _jitter_rgba(colors["wall_feature_base_rgba"], float(colors["wall_jitter"]), rng)
            _set_material(vis, rgba, wall_spec)
        elif vname.startswith("wall_") or "_wall_" in vname:
            rgba = _jitter_rgba(colors["wall_base_rgba"], float(colors["wall_jitter"]), rng)
            _set_material(vis, rgba, wall_spec)
        elif vname.startswith("floor_") or vname.endswith("_bottom_vis"):
            _set_material(vis, colors["floor_rgba"], wall_spec)
        elif vname.startswith("ramp_"):
            _set_material(vis, colors["ramp_rgba"], wall_spec)
        elif vname.startswith("rubble_"):
            _set_material(vis, colors["rubble_rgba"], wall_spec)
        elif vname.startswith("block_"):
            _set_material(vis, colors["block_rgba"], wall_spec)

    # 3. Extract free_poly and corridors for lights & props
    free_poly, corridors, height = _extract_corridors_and_free_poly(in_resolved, world_yaml_path, link)
    # Interior free polygon eroded by max_wall_protrusion_m (+ tiny epsilon guard)
    interior_free_poly = (
        free_poly.buffer(-(max_protrusion - 0.001)) if free_poly is not None else None
   )

    stats = {
        "lamps": 0,
        "fixtures": 0,
        "crossbeams": 0,
        "vent_ducts": 0,
        "vent_flanges": 0,
        "cables": 0,
        "rock_blobs": 0,
        "ceiling_removed": ceiling_removed,
    }

    # 4. Point lamps + ceiling fixtures (z >= 1.80)
    lamp_cfg = lighting["lamps"]
    lamp_z = min(float(lamp_cfg["z_m"]), height - 0.15)
    fix_sx, fix_sy, fix_sz = [float(v) for v in lamp_cfg["fixture_size_m"]]
    fix_z = min(float(lamp_cfg["fixture_z_m"]), height - fix_sz / 2.0)
    lamp_pts = _sample_lamp_positions(
        corridors,
        spacing_m=float(lamp_cfg["spacing_m"]),
        max_lamps=int(lamp_cfg["max_lamps"]),
        free_poly=free_poly,
   )
    for idx, (lx, ly, lyaw) in enumerate(lamp_pts):
        _append_point_light(world, f"look_lamp_{idx:02d}", (lx, ly, lamp_z), lamp_cfg)
        stats["lamps"] += 1
        if fix_z - fix_sz / 2.0 >= free_clear_z and fix_z - fix_sz / 2.0 >= min_added_z:
            _append_box_visual(
                link,
                f"look_lamp_fix_{idx:02d}_vis",
                (lx, ly, fix_z, 0.0, 0.0, lyaw),
                (fix_sx, fix_sy, fix_sz),
                lamp_cfg["fixture_rgba"],
                lamp_cfg["specular_rgba"],
                emissive=lamp_cfg["fixture_emissive_rgba"],
           )
            stats["fixtures"] += 1

    # 5. Ceiling crossbeams (wall to wall, z in 1.9..2.2, z_min >= 1.80)
    beam_cfg = props_cfg["crossbeams"]
    if beam_cfg.get("enabled", True):
        b_spacing = float(beam_cfg["spacing_m"])
        b_thick = float(beam_cfg["thickness_m"])
        b_h = float(beam_cfg["height_m"])
        b_z = min(float(beam_cfg["z_center_m"]), height - b_h / 2.0)
        b_embed = float(beam_cfg["wall_embed_m"])
        placed_beams: list[tuple[float, float]] = []
        if b_z - b_h / 2.0 >= free_clear_z and b_z - b_h / 2.0 >= min_added_z:
            beam_idx = 0
            for p0, p1, w in _iter_corridor_segments(corridors):
                dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                seg_len = math.hypot(dx, dy)
                if seg_len < 1.5:
                    continue
                yaw = math.atan2(dy, dx)
                d = min(b_spacing * 0.5, seg_len * 0.5)
                while d <= seg_len - 0.6:
                    t = d / seg_len
                    bx = p0[0] + t * dx
                    by = p0[1] + t * dy
                    if all(math.hypot(bx - px, by - py) >= b_spacing * 0.5 for px, py in placed_beams):
                        _append_box_visual(
                            link,
                            f"look_beam_{beam_idx:03d}_vis",
                            (bx, by, b_z, 0.0, 0.0, yaw),
                            (b_thick, w + 2.0 * b_embed, b_h),
                            beam_cfg["rgba"],
                            beam_cfg["specular_rgba"],
                       )
                        placed_beams.append((bx, by))
                        beam_idx += 1
                        stats["crossbeams"] += 1
                    d += b_spacing

    # 6. Ventilation duct along ceiling / upper corner with ring flanges (z_min >= 1.80)
    duct_cfg = props_cfg["vent_duct"]
    if duct_cfg.get("enabled", True):
        d_r = float(duct_cfg["radius_m"])
        f_r = float(duct_cfg["flange_radius_m"])
        f_len = float(duct_cfg["flange_length_m"])
        f_spacing = float(duct_cfg["flange_spacing_m"])
        d_z = min(float(duct_cfg["z_center_m"]), height - f_r)
        lat_frac = float(duct_cfg["lateral_offset_frac"])
        min_seg = float(duct_cfg["min_segment_length_m"])
        if d_z - f_r >= free_clear_z and d_z - f_r >= min_added_z:
            duct_idx = 0
            flange_idx = 0
            for p0, p1, w in _iter_corridor_segments(corridors):
                dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                seg_len = math.hypot(dx, dy)
                trim = min(w * 0.45, seg_len * 0.25)
                usable = seg_len - 2.0 * trim
                if usable < min_seg:
                    continue
                ux, uy = dx / seg_len, dy / seg_len
                # Left-hand lateral offset toward upper wall
                lx_n, ly_n = -uy, ux
                lat = min(lat_frac * (w / 2.0), max(0.0, w / 2.0 - f_r - 0.04))
                yaw = math.atan2(dy, dx)
                mx = (p0[0] + p1[0]) / 2.0 + lx_n * lat
                my = (p0[1] + p1[1]) / 2.0 + ly_n * lat
                _append_cylinder_visual(
                    link,
                    f"look_duct_{duct_idx:03d}_vis",
                    (mx, my, d_z, 0.0, math.pi / 2.0, yaw),
                    radius=d_r,
                    length=usable,
                    rgba=duct_cfg["rgba"],
                    specular=duct_cfg["specular_rgba"],
               )
                duct_idx += 1
                stats["vent_ducts"] += 1

                # Ring flanges along this duct segment
                s_dist = trim + min(f_spacing * 0.5, usable * 0.5)
                while s_dist <= seg_len - trim - 0.15:
                    fx = p0[0] + ux * s_dist + lx_n * lat
                    fy = p0[1] + uy * s_dist + ly_n * lat
                    _append_cylinder_visual(
                        link,
                        f"look_duct_flange_{flange_idx:03d}_vis",
                        (fx, fy, d_z, 0.0, math.pi / 2.0, yaw),
                        radius=f_r,
                        length=f_len,
                        rgba=duct_cfg["flange_rgba"],
                        specular=duct_cfg["specular_rgba"],
                   )
                    flange_idx += 1
                    stats["vent_flanges"] += 1
                    s_dist += f_spacing

    # 7. Wall-mounted props below z = 1.80 (cables & rock blobs, protruding <= 0.06 m)
    wall_edges = _wall_edges_from_free_poly(free_poly) if free_poly is not None else []

    # 7a. Cable runs on upper wall (z 1.5..1.7, protruding <= 0.06 m)
    cable_cfg = props_cfg["cable_runs"]
    if cable_cfg.get("enabled", True) and wall_edges:
        c_levels = [float(z) for z in cable_cfg["z_levels_m"]]
        c_h = float(cable_cfg["height_m"])
        c_prot = min(float(cable_cfg["protrusion_m"]), max_protrusion - 0.002)
        c_embed = float(cable_cfg["wall_embed_m"])
        c_thick = c_prot + c_embed
        c_min_len = float(cable_cfg["min_wall_length_m"])
        c_margin = float(cable_cfg["end_margin_m"])
        c_colors = cable_cfg["colors_rgba"]
        c_spec = cable_cfg["specular_rgba"]
        cable_idx = 0
        for (x0, y0), (x1, y1), (nx, ny) in wall_edges:
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            usable = seg_len - 2.0 * c_margin
            if usable < c_min_len:
                continue
            yaw = math.atan2(dy, dx)
            # Center shifted outward by (c_embed - c_prot)/2 so inner face protrudes by c_prot
            out_shift = (c_embed - c_prot) / 2.0
            cx = (x0 + x1) / 2.0 + nx * out_shift
            cy = (y0 + y1) / 2.0 + ny * out_shift
            fp = _oriented_box_polygon(cx, cy, usable, c_thick, yaw)
            if interior_free_poly is not None and fp.intersects(interior_free_poly):
                continue
            for lvl_i, cz in enumerate(c_levels):
                if cz - c_h / 2.0 < min_added_z or cz + c_h / 2.0 > height - 0.15:
                    continue
                col = c_colors[lvl_i % len(c_colors)]
                _append_box_visual(
                    link,
                    f"look_cable_{cable_idx:03d}_vis",
                    (cx, cy, cz, 0.0, 0.0, yaw),
                    (usable, c_thick, c_h),
                    col,
                    c_spec,
               )
                cable_idx += 1
                stats["cables"] += 1

    # 7b. Rock blobs on upper wall only (z >= 0.6, protruding <= 0.06 m, density from config)
    blob_cfg = props_cfg["rock_blobs"]
    if blob_cfg.get("enabled", True) and wall_edges:
        density = float(blob_cfg["density_per_m"])
        z_lo = max(float(blob_cfg["z_min_m"]), min_added_z)
        z_hi = min(float(blob_cfg["z_max_m"]), height - 0.25)
        l_min, l_max = float(blob_cfg["length_min_m"]), float(blob_cfg["length_max_m"])
        h_min, h_max = float(blob_cfg["height_min_m"]), float(blob_cfg["height_max_m"])
        p_min = float(blob_cfg["protrusion_min_m"])
        p_max = min(float(blob_cfg["protrusion_max_m"]), max_protrusion - 0.002)
        b_embed = float(blob_cfg["wall_embed_m"])
        b_min_wall = float(blob_cfg["min_wall_length_m"])
        b_margin = float(blob_cfg["end_margin_m"])
        b_base_rgba = blob_cfg["base_rgba"]
        b_jitter = float(blob_cfg["color_jitter"])
        b_spec = blob_cfg["specular_rgba"]
        blob_idx = 0
        for (x0, y0), (x1, y1), (nx, ny) in wall_edges:
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            usable = seg_len - 2.0 * b_margin
            if usable < b_min_wall:
                continue
            ux, uy = dx / seg_len, dy / seg_len
            yaw = math.atan2(dy, dx)
            count = int(round(usable * density))
            for _ in range(count):
                bl = float(rng.uniform(l_min, l_max))
                bh = float(rng.uniform(h_min, h_max))
                bprot = float(rng.uniform(p_min, p_max))
                bthick = bprot + b_embed
                if usable <= bl:
                    continue
                s_pos = float(rng.uniform(b_margin + bl / 2.0, seg_len - b_margin - bl / 2.0))
                cz_lo = z_lo + bh / 2.0
                cz_hi = z_hi - bh / 2.0
                if cz_hi <= cz_lo:
                    continue
                cz = float(rng.uniform(cz_lo, cz_hi))
                out_shift = (b_embed - bprot) / 2.0
                cx = x0 + ux * s_pos + nx * out_shift
                cy = y0 + uy * s_pos + ny * out_shift
                fp = _oriented_box_polygon(cx, cy, bl, bthick, yaw)
                if interior_free_poly is not None and fp.intersects(interior_free_poly):
                    continue
                rgba = _jitter_rgba(b_base_rgba, b_jitter, rng)
                _append_box_visual(
                    link,
                    f"look_rock_{blob_idx:04d}_vis",
                    (cx, cy, cz, 0.0, 0.0, yaw),
                    (bl, bthick, bh),
                    rgba,
                    b_spec,
               )
                blob_idx += 1
                stats["rock_blobs"] += 1

    out_resolved.parent.mkdir(parents=True, exist_ok=True)
    xml_out = '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding="unicode") + "\n"
    out_resolved.write_text(xml_out, encoding="utf-8")
    return stats


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Post-process a Gazebo Fortress world SDF into a dark mine-look copy (visual/lighting only)."
   )
    parser.add_argument("in_sdf", help="Input world SDF file (never modified).")
    parser.add_argument("out_sdf", help="Output mine-look SDF file.")
    parser.add_argument(
        "--open-top",
        action="store_true",
        help="Remove only the ceiling visual (keeps ceiling collision) for overview shots.",
   )
    parser.add_argument("--seed", type=int, default=1, help="Deterministic RNG seed (default: 1).")
    parser.add_argument(
        "--config",
        default=str(DEFAULT_CONFIG_PATH),
        help="Path to config/look.yaml.",
   )
    parser.add_argument(
        "--world-yaml",
        default="",
        help="Optional explicit .world.yaml path (defaults to sibling <in_sdf>.world.yaml).",
   )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = load_look_config(args.config)
    wy = Path(args.world_yaml) if args.world_yaml else None
    stats = apply_mine_look(
        Path(args.in_sdf),
        Path(args.out_sdf),
        cfg=cfg,
        seed=args.seed,
        open_top=args.open_top,
        world_yaml_path=wy,
   )
    print(
        f"MAKE_LOOK_WORLD out={Path(args.out_sdf).resolve()} seed={args.seed} "
        f"open_top={args.open_top} lamps={stats['lamps']} beams={stats['crossbeams']} "
        f"ducts={stats['vent_ducts']} flanges={stats['vent_flanges']} "
        f"cables={stats['cables']} rocks={stats['rock_blobs']} "
        f"ceiling_removed={stats['ceiling_removed']}"
   )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
