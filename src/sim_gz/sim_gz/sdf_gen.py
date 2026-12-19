"""Gazebo Fortress SDF generator from sim-agnostic rover_worlds specifications.

All collision and visual geometry uses box primitives only.
Plugin names verified against installed Ignition Gazebo Fortress 6.18.0 worlds.
"""

import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from shapely.geometry import Point, Polygon


def _fmt(v: float) -> str:
    return f"{float(v):.6f}"


def _rgba_str(rgba: list[float]) -> str:
    return " ".join(_fmt(c) for c in rgba)


def _subtract_rect(
    rects: list[tuple[float, float, float, float]],
    cut: tuple[float, float, float, float],
    eps: float = 1e-6,
) -> list[tuple[float, float, float, float]]:
    """Subtract axis-aligned rectangle `cut` from a list of rectangles."""
    cx0, cy0, cx1, cy1 = cut
    out: list[tuple[float, float, float, float]] = []
    for x0, y0, x1, y1 in rects:
        if cx1 <= x0 + eps or cx0 >= x1 - eps or cy1 <= y0 + eps or cy0 >= y1 - eps:
            out.append((x0, y0, x1, y1))
            continue
        ix0 = max(x0, cx0)
        ix1 = min(x1, cx1)
        iy0 = max(y0, cy0)
        iy1 = min(y1, cy1)
        if ix0 > x0 + eps:
            out.append((x0, y0, ix0, y1))
        if x1 > ix1 + eps:
            out.append((ix1, y0, x1, y1))
        if iy0 > y0 + eps:
            out.append((ix0, y0, ix1, iy0))
        if y1 > iy1 + eps:
            out.append((ix0, iy1, ix1, y1))
    return out


def _add_box_visual(
    link: ET.Element,
    name: str,
    pose: tuple[float, float, float, float, float, float],
    size: tuple[float, float, float],
    rgba: list[float],
) -> None:
    vis = ET.SubElement(link, "visual", {"name": f"{name}_vis"})
    ET.SubElement(vis, "pose").text = " ".join(_fmt(p) for p in pose)
    geom = ET.SubElement(vis, "geometry")
    box_el = ET.SubElement(geom, "box")
    ET.SubElement(box_el, "size").text = " ".join(_fmt(s) for s in size)
    mat = ET.SubElement(vis, "material")
    c_str = _rgba_str(rgba)
    ET.SubElement(mat, "ambient").text = c_str
    ET.SubElement(mat, "diffuse").text = c_str
    ET.SubElement(mat, "specular").text = "0.100000 0.100000 0.100000 1.000000"


def _add_box_collision(
    link: ET.Element,
    name: str,
    pose: tuple[float, float, float, float, float, float],
    size: tuple[float, float, float],
    friction_mu: float | None = None,
    friction_mu2: float | None = None,
) -> None:
    col = ET.SubElement(link, "collision", {"name": f"{name}_col"})
    ET.SubElement(col, "pose").text = " ".join(_fmt(p) for p in pose)
    geom = ET.SubElement(col, "geometry")
    box_el = ET.SubElement(geom, "box")
    ET.SubElement(box_el, "size").text = " ".join(_fmt(s) for s in size)
    if friction_mu is not None:
        surf = ET.SubElement(col, "surface")
        fric = ET.SubElement(surf, "friction")
        ode = ET.SubElement(fric, "ode")
        ET.SubElement(ode, "mu").text = _fmt(friction_mu)
        ET.SubElement(ode, "mu2").text = _fmt(friction_mu2 if friction_mu2 is not None else friction_mu)


def _indent_xml(elem: ET.Element, level: int = 0) -> None:
    indent = "\n" + "  " * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + "  "
        for child in elem:
            _indent_xml(child, level + 1)
        if not elem[-1].tail or not elem[-1].tail.strip():
            elem[-1].tail = indent
    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = indent


def build_sdf_xml(spec: dict[str, Any], free_poly: Polygon, cfg: dict[str, Any]) -> str:
    """Build deterministic Gazebo Fortress SDF XML string from a world spec."""
    scfg = cfg["sdf"]
    sdf_ver = str(scfg["version"])
    wall_t = float(scfg["wall_thickness_m"])
    floor_t = float(scfg["floor_thickness_m"])
    ceil_t = float(scfg["ceiling_thickness_m"])
    pit_wall_t = float(scfg["pit_wall_thickness_m"])
    min_edge = float(scfg["min_edge_length_m"])
    max_step = float(scfg["physics_max_step_size"])
    rtf = float(scfg["physics_real_time_factor"])
    mu = float(scfg["ground_friction_mu"])
    mu2 = float(scfg["ground_friction_mu2"])
    height = float(spec["height"])

    sdf = ET.Element("sdf", {"version": sdf_ver})
    world_name = f"{spec['world_id']}_s{spec['seed']}"
    world = ET.SubElement(sdf, "world", {"name": world_name})

    physics = ET.SubElement(world, "physics", {"name": "1ms", "type": "ignored"})
    ET.SubElement(physics, "max_step_size").text = _fmt(max_step)
    ET.SubElement(physics, "real_time_factor").text = _fmt(rtf)

    # Exact Fortress 6.18.0 system plugins (verified against installed worlds).
    plugins = [
        ("ignition-gazebo-physics-system", "gz::sim::systems::Physics", None),
        ("ignition-gazebo-user-commands-system", "gz::sim::systems::UserCommands", None),
        ("ignition-gazebo-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster", None),
        ("ignition-gazebo-sensors-system", "gz::sim::systems::Sensors", ("render_engine", "ogre2")),
        ("ignition-gazebo-imu-system", "gz::sim::systems::Imu", None),
    ]
    for filename, name, extra in plugins:
        p_el = ET.SubElement(world, "plugin", {"filename": filename, "name": name})
        if extra is not None:
            ET.SubElement(p_el, extra[0]).text = extra[1]

    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.400000 0.400000 0.400000 1.000000"
    ET.SubElement(scene, "background").text = "0.200000 0.200000 0.200000 1.000000"
    ET.SubElement(scene, "shadows").text = "false"

    light = ET.SubElement(world, "light", {"type": "directional", "name": "sun"})
    ET.SubElement(light, "cast_shadows").text = "false"
    ET.SubElement(light, "pose").text = "0.000000 0.000000 10.000000 0.000000 0.000000 0.000000"
    ET.SubElement(light, "diffuse").text = "0.800000 0.800000 0.800000 1.000000"
    ET.SubElement(light, "specular").text = "0.200000 0.200000 0.200000 1.000000"
    ET.SubElement(light, "direction").text = "-0.500000 0.100000 -0.900000"

    model = ET.SubElement(world, "model", {"name": "tunnel_structure"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "structure_link"})

    # 1. Walls along exterior and interior polygon rings.
    rings = [free_poly.exterior] + list(free_poly.interiors)
    wall_idx = 0
    for ring in rings:
        coords = list(ring.coords)
        for i in range(len(coords) - 1):
            x0, y0 = coords[i]
            x1, y1 = coords[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg_len = math.hypot(dx, dy)
            if seg_len < min_edge:
                continue
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            yaw = math.atan2(dy, dx)
            # Determine outward normal (pointing away from free_poly).
            nx, ny = -dy / seg_len, dx / seg_len
            if free_poly.contains(Point(mx + nx * 0.02, my + ny * 0.02)):
                nx, ny = -nx, -ny
            cx = mx + nx * (wall_t / 2.0)
            cy = my + ny * (wall_t / 2.0)
            pose = (cx, cy, height / 2.0, 0.0, 0.0, yaw)
            size = (seg_len + wall_t, wall_t, height)
            wname = f"wall_{wall_idx:03d}"
            _add_box_collision(link, wname, pose, size)
            _add_box_visual(link, wname, pose, size, scfg["wall_color_rgba"])
            wall_idx += 1

    # 2. Ceiling slab covering tunnel footprint.
    minx, miny, maxx, maxy = free_poly.bounds
    bx0, by0 = minx - wall_t, miny - wall_t
    bx1, by1 = maxx + wall_t, maxy + wall_t
    ceil_pose = ((bx0 + bx1) / 2.0, (by0 + by1) / 2.0, height + ceil_t / 2.0, 0.0, 0.0, 0.0)
    ceil_size = (bx1 - bx0, by1 - by0, ceil_t)
    _add_box_collision(link, "ceiling_000", ceil_pose, ceil_size)
    _add_box_visual(link, "ceiling_000", ceil_pose, ceil_size, scfg["ceiling_color_rgba"])

    # 3. Floor with pit cut-outs (exact box decomposition).
    pits = spec["features"].get("pits", [])
    floor_rects = [(bx0, by0, bx1, by1)]
    for pit in pits:
        pcx, pcy = float(pit["center"][0]), float(pit["center"][1])
        psx, psy = float(pit["size"][0]), float(pit["size"][1])
        floor_rects = _subtract_rect(floor_rects, (pcx - psx / 2.0, pcy - psy / 2.0, pcx + psx / 2.0, pcy + psy / 2.0))

    for f_idx, (fx0, fy0, fx1, fy1) in enumerate(floor_rects):
        f_pose = ((fx0 + fx1) / 2.0, (fy0 + fy1) / 2.0, -floor_t / 2.0, 0.0, 0.0, 0.0)
        f_size = (fx1 - fx0, fy1 - fy0, floor_t)
        fname = f"floor_{f_idx:03d}"
        _add_box_collision(link, fname, f_pose, f_size, friction_mu=mu, friction_mu2=mu2)
        _add_box_visual(link, fname, f_pose, f_size, scfg["floor_color_rgba"])

    # Pit bottoms and pit side walls (all box primitives).
    for p_idx, pit in enumerate(pits):
        pcx, pcy = float(pit["center"][0]), float(pit["center"][1])
        psx, psy = float(pit["size"][0]), float(pit["size"][1])
        depth = float(pit["depth"])
        # Pit bottom
        bot_pose = (pcx, pcy, -depth - floor_t / 2.0, 0.0, 0.0, 0.0)
        bot_size = (psx + 2.0 * pit_wall_t, psy + 2.0 * pit_wall_t, floor_t)
        bname = f"pit_{p_idx:02d}_bottom"
        _add_box_collision(link, bname, bot_pose, bot_size, friction_mu=mu, friction_mu2=mu2)
        _add_box_visual(link, bname, bot_pose, bot_size, scfg["floor_color_rgba"])

        # 4 pit side walls
        pit_walls = [
            ("n", (pcx, pcy + psy / 2.0 + pit_wall_t / 2.0, -depth / 2.0, 0.0, 0.0, 0.0), (psx + 2.0 * pit_wall_t, pit_wall_t, depth)),
            ("s", (pcx, pcy - psy / 2.0 - pit_wall_t / 2.0, -depth / 2.0, 0.0, 0.0, 0.0), (psx + 2.0 * pit_wall_t, pit_wall_t, depth)),
            ("e", (pcx + psx / 2.0 + pit_wall_t / 2.0, pcy, -depth / 2.0, 0.0, 0.0, 0.0), (pit_wall_t, psy, depth)),
            ("w", (pcx - psx / 2.0 - pit_wall_t / 2.0, pcy, -depth / 2.0, 0.0, 0.0, 0.0), (pit_wall_t, psy, depth)),
        ]
        for side, wpose, wsize in pit_walls:
            pwname = f"pit_{p_idx:02d}_wall_{side}"
            _add_box_collision(link, pwname, wpose, wsize)
            _add_box_visual(link, pwname, wpose, wsize, scfg["wall_color_rgba"])

    # 4. Rubble boxes (low floor hazards, height <= 0.12 m).
    for r_idx, rub in enumerate(spec["features"].get("rubble", [])):
        rx, ry = float(rub["pos"][0]), float(rub["pos"][1])
        rsx, rsy = float(rub["size"][0]), float(rub["size"][1])
        rh = float(rub["height"])
        rpose = (rx, ry, rh / 2.0, 0.0, 0.0, 0.0)
        rsize = (rsx, rsy, rh)
        rname = f"rubble_{r_idx:02d}"
        _add_box_collision(link, rname, rpose, rsize, friction_mu=mu, friction_mu2=mu2)
        _add_box_visual(link, rname, rpose, rsize, scfg["rubble_color_rgba"])

    # 5. Static blocks (t_spawn is None). Scheduled rockfall blocks (t_spawn != None) are spawned at runtime.
    for b_idx, blk in enumerate(spec["features"].get("blocks", [])):
        if blk.get("t_spawn") is not None:
            continue
        bx, by = float(blk["pos"][0]), float(blk["pos"][1])
        bsx, bsy, bsz = [float(v) for v in blk["size"]]
        bpose = (bx, by, bsz / 2.0, 0.0, 0.0, 0.0)
        bsize = (bsx, bsy, bsz)
        bname = f"block_{b_idx:02d}"
        _add_box_collision(link, bname, bpose, bsize, friction_mu=mu, friction_mu2=mu2)
        _add_box_visual(link, bname, bpose, bsize, scfg["block_color_rgba"])

    # 6. Markers (visual-only plaques on wall/ceiling/floor).
    msx, msy, msz = [float(v) for v in scfg["marker_size_m"]]
    for m_idx, marker in enumerate(spec["features"].get("markers", [])):
        mx, my, mz = [float(v) for v in marker["pos"]]
        nx, ny, nz = [float(v) for v in marker["normal"]]
        if abs(nz) > 0.5:
            mpose = (mx, my, mz, 0.0, 0.0, 0.0)
            msize = (msx, msy, msz)
        else:
            yaw = math.atan2(ny, nx)
            mpose = (mx, my, mz, 0.0, 0.0, yaw)
            msize = (msz, msx, msy)
        _add_box_visual(link, f"marker_{m_idx:02d}_{marker['id']}", mpose, msize, scfg["marker_color_rgba"])

    # 7. Wall roughness features (bulges and boulders extruded floor to ceiling).
    wf_rgba = scfg.get("wall_feature_color_rgba", scfg["wall_color_rgba"])
    for wf_idx, wf in enumerate(spec["features"].get("wall_features", [])):
        wx, wy = float(wf["pos"][0]), float(wf["pos"][1])
        wl, wp, wh = [float(v) for v in wf["size"]]
        wyaw = float(wf["yaw"])
        z_min = float(wf.get("z_min", 0.0))
        wf_pose = (wx, wy, z_min + wh / 2.0, 0.0, 0.0, wyaw)
        wf_size = (wl, wp, wh)
        wfname = f"wall_feat_{wf_idx:03d}"
        _add_box_collision(link, wfname, wf_pose, wf_size)
        _add_box_visual(link, wfname, wf_pose, wf_size, wf_rgba)

    # 8. Ramps and elevated landings (same floor friction mu, mu2).
    ramp_rgba = scfg.get("ramp_color_rgba", scfg["floor_color_rgba"])
    for r_idx, ramp in enumerate(spec["features"].get("ramps", [])):
        rx0, ry0 = float(ramp["start"][0]), float(ramp["start"][1])
        rx1, ry1 = float(ramp["end"][0]), float(ramp["end"][1])
        z0, z1 = float(ramp["z_start"]), float(ramp["z_end"])
        rw = float(ramp["width"])
        ryaw = float(ramp["yaw"])
        dx_run = math.hypot(rx1 - rx0, ry1 - ry0)
        dz = z1 - z0
        theta = math.atan2(dz, dx_run)
        slope_len = math.hypot(dx_run, dz)
        mx, my, mz = (rx0 + rx1) / 2.0, (ry0 + ry1) / 2.0, (z0 + z1) / 2.0
        # Pitch = -theta so local +x ascends for dz > 0; offset center by -floor_t/2 along surface normal.
        cx = mx + (floor_t / 2.0) * math.sin(theta) * math.cos(ryaw)
        cy = my + (floor_t / 2.0) * math.sin(theta) * math.sin(ryaw)
        cz = mz - (floor_t / 2.0) * math.cos(theta)
        rpose = (cx, cy, cz, 0.0, -theta, ryaw)
        rsize = (slope_len, rw, floor_t)
        rname = f"ramp_{r_idx:02d}"
        _add_box_collision(link, rname, rpose, rsize, friction_mu=mu, friction_mu2=mu2)
        _add_box_visual(link, rname, rpose, rsize, ramp_rgba)

        top_land = float(ramp.get("top_landing_length_m", 0.0))
        if top_land > 0.0 and z1 > 0.0:
            tcx = rx1 + (top_land / 2.0) * math.cos(ryaw)
            tcy = ry1 + (top_land / 2.0) * math.sin(ryaw)
            t_h = z1 + floor_t
            tcz = (z1 - floor_t) / 2.0
            tpose = (tcx, tcy, tcz, 0.0, 0.0, ryaw)
            tsize = (top_land, rw, t_h)
            tname = f"ramp_{r_idx:02d}_landing"
            _add_box_collision(link, tname, tpose, tsize, friction_mu=mu, friction_mu2=mu2)
            _add_box_visual(link, tname, tpose, tsize, ramp_rgba)

    _indent_xml(sdf)
    return '<?xml version="1.0" ?>\n' + ET.tostring(sdf, encoding="unicode") + "\n"


def write_sdf(spec: dict[str, Any], free_poly: Polygon, cfg: dict[str, Any], out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    xml_str = build_sdf_xml(spec, free_poly, cfg)
    out_path.write_text(xml_str, encoding="utf-8")
    return out_path
