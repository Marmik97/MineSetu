"""Ground-truth LiDAR-plane occupancy map and separate hazard layer generation."""

import math
from pathlib import Path
from typing import Any

import numpy as np
from shapely.geometry import Polygon, box
from shapely.ops import unary_union
import shapely.vectorized as sv
import yaml


def _write_pgm(path: Path, grid: np.ndarray) -> None:
    """Write binary P5 PGM (row 0 = top / max_y, standard ROS map_server order)."""
    height_px, width_px = grid.shape
    header = f"P5\n{width_px} {height_px}\n255\n".encode("ascii")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as fh:
        fh.write(header)
        fh.write(np.ascontiguousarray(grid, dtype=np.uint8).tobytes())


def _grid_coordinates(
    free_poly: Polygon, res: float, margin: float
) -> tuple[float, float, int, int, np.ndarray, np.ndarray]:
    minx, miny, maxx, maxy = free_poly.bounds
    origin_x = math.floor((minx - margin) / res) * res
    origin_y = math.floor((miny - margin) / res) * res
    width_px = int(math.ceil((maxx + margin - origin_x) / res))
    height_px = int(math.ceil((maxy + margin - origin_y) / res))

    xs = origin_x + (np.arange(width_px, dtype=np.float64) + 0.5) * res
    # Row 0 is top (max_y), row height_px-1 is bottom (origin_y + 0.5*res).
    ys = origin_y + (np.arange(height_px - 1, -1, -1, dtype=np.float64) + 0.5) * res
    xx, yy = np.meshgrid(xs, ys)
    return round(origin_x, 6), round(origin_y, 6), width_px, height_px, xx, yy


def write_ground_truth(
    spec: dict[str, Any],
    free_poly: Polygon,
    cfg: dict[str, Any],
    out_dir: Path,
    prefix: str,
) -> dict[str, Path]:
    """Write LiDAR-plane GT occupancy map (PGM+YAML) and separate hazard layer (YAML+PGM)."""
    mcfg = cfg["map"]
    res = float(mcfg["resolution_m"])
    margin = float(mcfg["margin_m"])
    lidar_z = float(mcfg["lidar_plane_z_m"])
    free_val = int(mcfg["pgm_free_val"])
    occ_val = int(mcfg["pgm_occupied_val"])
    haz_val = int(mcfg["pgm_hazard_val"])
    safe_val = int(mcfg["pgm_safe_val"])

    origin_x, origin_y, width_px, height_px, xx, yy = _grid_coordinates(free_poly, res, margin)

    # Occupancy in LiDAR plane: free space minus static blocks tall enough to intersect lidar_z
    # and floor-to-ceiling wall roughness features.
    # Pits (floor holes, z < 0) and low rubble (height <= 0.12 m < lidar_z) are NOT obstacles in the LiDAR plane.
    lidar_free_poly = free_poly
    static_block_polys = []
    for blk in spec["features"].get("blocks", []):
        if blk.get("t_spawn") is None and float(blk["size"][2]) >= lidar_z:
            cx, cy = float(blk["pos"][0]), float(blk["pos"][1])
            sx, sy = float(blk["size"][0]), float(blk["size"][1])
            static_block_polys.append(box(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0))
    for wf in spec["features"].get("wall_features", []):
        if float(wf.get("z_max", wf["size"][2])) >= lidar_z:
            wx, wy = float(wf["pos"][0]), float(wf["pos"][1])
            wl, wp = float(wf["size"][0]), float(wf["size"][1])
            yaw = float(wf["yaw"])
            hl, hw = wl / 2.0, wp / 2.0
            c, s = math.cos(yaw), math.sin(yaw)
            corners = [
                (wx + lx * c - ly * s, wy + lx * s + ly * c)
                for lx, ly in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
            ]
            static_block_polys.append(Polygon(corners))
    if static_block_polys:
        lidar_free_poly = lidar_free_poly.difference(unary_union(static_block_polys))

    free_mask = sv.contains(lidar_free_poly, xx, yy)
    occ_grid = np.where(free_mask, free_val, occ_val).astype(np.uint8)

    gt_pgm_path = out_dir / f"{prefix}_gt_map.pgm"
    gt_yaml_path = out_dir / f"{prefix}_gt_map.yaml"
    _write_pgm(gt_pgm_path, occ_grid)

    gt_meta = {
        "image": gt_pgm_path.name,
        "mode": "trinary",
        "resolution": res,
        "origin": [origin_x, origin_y, 0.0],
        "negate": int(mcfg["negate"]),
        "occupied_thresh": float(mcfg["occupied_thresh"]),
        "free_thresh": float(mcfg["free_thresh"]),
        "width_px": width_px,
        "height_px": height_px,
        "lidar_plane_z_m": lidar_z,
    }
    with gt_yaml_path.open("w", encoding="utf-8") as fh:
        yaml.safe_dump(gt_meta, fh, sort_keys=False)

    # Separate hazard layer: pits + rubble polygons (floor hazards invisible to 2D LiDAR).
    pit_entries = []
    rubble_entries = []
    hazard_polys = []

    for pit in spec["features"].get("pits", []):
        cx, cy = float(pit["center"][0]), float(pit["center"][1])
        sx, sy = float(pit["size"][0]), float(pit["size"][1])
        p_box = box(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0)
        hazard_polys.append(p_box)
        pit_entries.append(
            {
                "center": pit["center"],
                "size": pit["size"],
                "depth": pit["depth"],
                "polygon": [[round(x, 6), round(y, 6)] for x, y in list(p_box.exterior.coords)[:-1]],
            }
       )

    for rub in spec["features"].get("rubble", []):
        cx, cy = float(rub["pos"][0]), float(rub["pos"][1])
        sx, sy = float(rub["size"][0]), float(rub["size"][1])
        r_box = box(cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0)
        hazard_polys.append(r_box)
        rubble_entries.append(
            {
                "pos": rub["pos"],
                "size": rub["size"],
                "height": rub["height"],
                "polygon": [[round(x, 6), round(y, 6)] for x, y in list(r_box.exterior.coords)[:-1]],
            }
       )

    if hazard_polys:
        haz_mask = sv.contains(unary_union(hazard_polys), xx, yy)
    else:
        haz_mask = np.zeros_like(free_mask, dtype=bool)
    haz_grid = np.where(haz_mask, haz_val, safe_val).astype(np.uint8)

    haz_pgm_path = out_dir / f"{prefix}_hazards.pgm"
    haz_yaml_path = out_dir / f"{prefix}_hazards.yaml"
    _write_pgm(haz_pgm_path, haz_grid)

    haz_meta = {
        "image": haz_pgm_path.name,
        "resolution": res,
        "origin": [origin_x, origin_y, 0.0],
        "width_px": width_px,
        "height_px": height_px,
        "pits": pit_entries,
        "rubble": rubble_entries,
    }
    with haz_yaml_path.open("w", encoding="utf-8") as fh:
        yaml.safe_dump(haz_meta, fh, sort_keys=False)

    return {
        "gt_map_pgm": gt_pgm_path,
        "gt_map_yaml": gt_yaml_path,
        "hazards_pgm": haz_pgm_path,
        "hazards_yaml": haz_yaml_path,
    }
