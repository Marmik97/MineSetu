"""Tests for seeded tunnel world generation, GT occupancy map, hazard layer, and SDF determinism."""

import hashlib
import json
import math
from pathlib import Path
import subprocess

import numpy as np
import pytest
from shapely.geometry import MultiPolygon, Point, Polygon, box
from shapely.ops import unary_union
import yaml

from rover_worlds.ground_truth import write_ground_truth
from rover_worlds.spec import (
    _rotated_rect,
    compute_free_space,
    load_worlds_config,
    make_world,
    write_world_metadata,
)
from sim_gz.sdf_gen import write_sdf


def _read_pgm(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    header_end = 0
    tokens = []
    idx = 0
    while len(tokens) < 4:
        if raw[idx : idx + 1] == b"#":
            idx = raw.index(b"\n", idx) + 1
            continue
        if raw[idx : idx + 1].isspace():
            idx += 1
            continue
        start = idx
        while idx < len(raw) and not raw[idx : idx + 1].isspace():
            idx += 1
        tokens.append(raw[start:idx].decode("ascii"))
    header_end = idx + 1
    assert tokens[0] == "P5"
    w, h = int(tokens[1]), int(tokens[2])
    arr = np.frombuffer(raw[header_end:], dtype=np.uint8)
    assert arr.size == w * h
    return arr.reshape((h, w))


def _world_to_pixel(x: float, y: float, origin: list[float], res: float, height_px: int) -> tuple[int, int]:
    col = int((x - origin[0]) / res)
    row = height_px - 1 - int((y - origin[1]) / res)
    return row, col


@pytest.mark.parametrize(
    ("world_id", "seed"),
    [
        ("corridor_long", 1),
        ("zigzag", 2),
        ("loop", 3),
    ],
)
def test_gt_area_hazards_and_start(tmp_path: Path, world_id: str, seed: int) -> None:
    cfg = load_worlds_config()
    spec = make_world(world_id, seed)
    free_poly = compute_free_space(spec)
    prefix = f"{world_id}_s{seed}"
    gt_paths = write_ground_truth(spec, free_poly, cfg, tmp_path, prefix)

    gt_meta = yaml.safe_load(gt_paths["gt_map_yaml"].read_text(encoding="utf-8"))
    haz_meta = yaml.safe_load(gt_paths["hazards_yaml"].read_text(encoding="utf-8"))
    occ_grid = _read_pgm(gt_paths["gt_map_pgm"])
    haz_grid = _read_pgm(gt_paths["hazards_pgm"])

    res = float(gt_meta["resolution"])
    origin = gt_meta["origin"]
    h_px, _ = occ_grid.shape
    free_val = int(cfg["map"]["pgm_free_val"])
    haz_val = int(cfg["map"]["pgm_hazard_val"])

    # 1. GT free-cell area within 2% of polygon area.
    free_area_pgm = float(np.count_nonzero(occ_grid == free_val)) * (res * res)
    rel_err = abs(free_area_pgm - free_poly.area) / free_poly.area
    assert rel_err <= 0.02, f"{prefix}: free area mismatch {rel_err:.4%} (pgm={free_area_pgm:.3f}, poly={free_poly.area:.3f})"

    # 2. Start pose is in free space (both polygon and GT occupancy raster).
    sx, sy, _ = spec["start"]
    assert free_poly.contains(Point(sx, sy)), f"{prefix}: start {spec['start']} not inside free_poly"
    s_row, s_col = _world_to_pixel(sx, sy, origin, res, h_px)
    assert occ_grid[s_row, s_col] == free_val, f"{prefix}: start cell is not free in GT map"

    # 3. Pits appear in the hazard layer and NOT in the occupancy layer.
    pits = spec["features"]["pits"]
    assert len(haz_meta["pits"]) == len(pits)
    if world_id != "corridor_long":
        assert len(pits) > 0, f"{prefix}: expected pits in {world_id}"
    for pit in pits:
        px, py = pit["center"]
        row, col = _world_to_pixel(px, py, origin, res, h_px)
        assert occ_grid[row, col] == free_val, f"{prefix}: pit at {(px, py)} should be free in LiDAR occupancy map"
        assert haz_grid[row, col] == haz_val, f"{prefix}: pit at {(px, py)} missing from hazard layer raster"

    # 4. Rubble height invariant and schema keys.
    for rub in spec["features"]["rubble"]:
        assert float(rub["height"]) <= 0.12
    assert "ramps" in spec["features"]


def test_determinism_sha256(tmp_path: Path) -> None:
    cfg = load_worlds_config()
    hashes = []
    for run in ("run_a", "run_b"):
        out_dir = tmp_path / run
        spec = make_world("loop", 3)
        free_poly = compute_free_space(spec)
        gt_paths = write_ground_truth(spec, free_poly, cfg, out_dir, "loop_s3")
        sdf_path = write_sdf(spec, free_poly, cfg, out_dir / "loop_s3.sdf")
        hashes.append(
            (
                hashlib.sha256(sdf_path.read_bytes()).hexdigest(),
                hashlib.sha256(gt_paths["gt_map_pgm"].read_bytes()).hexdigest(),
           )
       )
    assert hashes[0] == hashes[1], f"Non-deterministic output: {hashes}"


@pytest.mark.parametrize(
    ("world_id", "seed"),
    [
        ("corridor_long", 1),
        ("zigzag", 2),
        ("loop", 3),
    ],
)
def test_obstacle_policy_invariants(tmp_path: Path, world_id: str, seed: int) -> None:
    """Assert  obstacle-policy rules across generated world specs and SDFs."""
    cfg = load_worlds_config()
    lidar_z = float(cfg["map"]["lidar_plane_z_m"])
    spec = make_world(world_id, seed)
    free_poly = compute_free_space(spec)
    sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / f"{world_id}_s{seed}.sdf")
    sdf_text = sdf_path.read_text(encoding="utf-8")

    # 1. Floor rubble must obey  forbidden-band policy: top <= max_floor_obstacle_m (0.06 m)
    #    or >= lidar_visible_min_m (0.23 m).
    max_floor = float(cfg["features"]["max_floor_obstacle_m"])
    lidar_min = float(cfg["features"]["lidar_visible_min_m"])
    for rub in spec["features"].get("rubble", []):
        h = float(rub["height"])
        assert 0.0 < h <= max_floor + 1e-6 or h >= lidar_min - 1e-6, (
            f"rubble height {h} in forbidden band ({max_floor}, {lidar_min}): {rub}"
       )

    # 2. Non-climbable blocks / wall obstacles must intersect the LiDAR plane (z >= lidar_min).
    for blk in spec["features"].get("blocks", []):
        assert float(blk["size"][2]) >= max(lidar_z, lidar_min), f"block below LiDAR plane ({lidar_z} m): {blk}"

    # 3. Ceiling features are visual-only (no collision in SDF) and above the rover envelope (> 0.60 m).
    for idx, mk in enumerate(spec["features"].get("markers", [])):
        if mk["surface"] == "ceiling":
            assert float(mk["pos"][2]) > 0.60, f"ceiling feature inside rover envelope: {mk}"
            assert f"marker_{idx:02d}_col" not in sdf_text, f"ceiling marker_{idx:02d} must be visual-only"


def test_climb_world_geometry_and_sdf(tmp_path: Path) -> None:
    """Assert climb world generates two 1.8 m lanes with 5/10/15/20 cm full ridges and half-width boxes."""
    cfg = load_worlds_config()
    spec = make_world("climb", 1)
    free_poly = compute_free_space(spec)
    sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / "climb_s1.sdf")
    gt_paths = write_ground_truth(spec, free_poly, cfg, tmp_path, "climb_s1")
    sdf_text = sdf_path.read_text(encoding="utf-8")

    rubble = spec["features"]["rubble"]
    full = [r for r in rubble if r.get("kind") == "full_ridge"]
    half = [r for r in rubble if r.get("kind") == "half_box"]
    assert [r["height"] for r in full] == [0.05, 0.1, 0.15, 0.2]
    assert [r["height"] for r in half] == [0.05, 0.1, 0.15, 0.2]
    assert [r["pos"][0] for r in full] == [5.0, 9.0, 13.0, 17.0]
    assert all(abs(r["size"][1] - 1.8) < 1e-6 for r in full)
    assert all(abs(r["size"][1] - 0.9) < 1e-6 for r in half)
    assert all(r["pos"][1] > 4.0 for r in half)
    assert "rubble_07_col" in sdf_text
    assert gt_paths["hazards_yaml"].is_file()


@pytest.mark.parametrize(
    ("world_id", "seed", "expected_sha256"),
    [
        ("corridor_long", 1, "6fe0fda089b5016af71b6fc11afab6c47256d7b8b8519ae03f00a6d32f27b025"),
        # : re-pinned after clamping forbidden-band rubble (0.06 < h < 0.23) down to 0.06 m.
        ("zigzag", 2, "beceea3015f287fcc7a930bd5e6abb4f1c665b887b80c3a0b917c667300f0e59"),
        ("loop", 3, "bce0896077ded006c872c4685194586bbd082d8a094f7803f96f2f17bc00a52a"),
        ("climb", 1, "35cd1894f3c751856c4c0e2b3db3a9b8daeffdc22085309d9b0c693419333447"),
        # : re-pinned mine_combined_video_s1 (ramp_pair=false, wall_roughness=0, corridor=8m, 12 LOS goals,).
        ("mine_combined_video", 1, "06a14ca2a8913df672983513fe3bd8c12e0f0b1d60f99788151ec4c976132c3c"),
    ],
)
def test_existing_single_world_sdf_hashes_unchanged(
    tmp_path: Path, world_id: str, seed: int, expected_sha256: str
) -> None:
    """Single worlds must stay untouched: SDF hashes for existing seeds must not change."""
    cfg = load_worlds_config()
    spec = make_world(world_id, seed)
    free_poly = compute_free_space(spec)
    sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / f"{world_id}_s{seed}.sdf")
    actual = hashlib.sha256(sdf_path.read_bytes()).hexdigest()
    assert actual == expected_sha256, f"{world_id}_s{seed} SDF hash drifted: {actual} != {expected_sha256}"


@pytest.mark.parametrize(
    ("world_id", "seed", "params"),
    [
        ("ramp_10", 1, {}),
        ("mine_combined", 1, {}),
        ("corridor_long", 1, {"wall_roughness": 0.30, "wall_roughness_seed": 7}),
    ],
)
def test_new_worlds_determinism_sha256(tmp_path: Path, world_id: str, seed: int, params: dict) -> None:
    cfg = load_worlds_config()
    hashes = []
    for run in ("a", "b"):
        spec = make_world(world_id, seed, params=params)
        free_poly = compute_free_space(spec)
        sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / f"{run}_{world_id}.sdf")
        hashes.append(hashlib.sha256(sdf_path.read_bytes()).hexdigest())
    assert hashes[0] == hashes[1], f"Non-deterministic SDF for {world_id}: {hashes}"


def _obstacle_polygons_from_spec(spec: dict, include_rockfall: bool = True) -> list[Polygon]:
    polys: list[Polygon] = []
    feats = spec.get("features", {})
    for wf in feats.get("wall_features", []):
        wx, wy = float(wf["pos"][0]), float(wf["pos"][1])
        wl, wp = float(wf["size"][0]), float(wf["size"][1])
        polys.append(_rotated_rect(wx, wy, wl, wp, float(wf["yaw"])))
    if include_rockfall:
        for blk in feats.get("blocks", []):
            if blk.get("event_id") is not None or blk.get("t_spawn") is None:
                bx, by = float(blk["pos"][0]), float(blk["pos"][1])
                bsx, bsy = float(blk["size"][0]), float(blk["size"][1])
                polys.append(box(bx - bsx / 2.0, by - bsy / 2.0, bx + bsx / 2.0, by + bsy / 2.0))
    return polys


def _same_component(geom: Polygon | MultiPolygon, p1: Point, p2: Point) -> bool:
    if geom.is_empty:
        return False
    comps = [geom] if isinstance(geom, Polygon) else list(geom.geoms)
    for comp in comps:
        if comp.contains(p1) and comp.contains(p2):
            return True
    return False


@pytest.mark.parametrize(
    ("world_id", "seed", "params"),
    [
        ("corridor_long", 1, {"wall_roughness": 0.30, "wall_roughness_seed": 11}),
        ("ramp_5", 1, {}),
        ("ramp_10", 1, {}),
        ("ramp_15", 1, {}),
        ("ramp_20", 1, {}),
        ("mine_combined", 1, {}),
        ("mine_combined", 1, {"rockfall": "full"}),
        ("mine_combined_video", 1, {}),
    ],
)
def test_p4w_obstacle_policy_invariants(tmp_path: Path, world_id: str, seed: int, params: dict) -> None:
    """Assert extended obstacle policy invariants: wall roughness floor-to-ceiling, ramp ceiling clearance, min width, rockfall."""
    cfg = load_worlds_config()
    lidar_z = float(cfg["map"]["lidar_plane_z_m"])
    spec = make_world(world_id, seed, params=params)
    free_poly = compute_free_space(spec)
    sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / f"{world_id}_s{seed}.sdf")
    meta_path = write_world_metadata(spec, tmp_path / f"{world_id}_s{seed}_meta.json")
    sdf_text = sdf_path.read_text(encoding="utf-8")
    meta = json.loads(meta_path.read_text(encoding="utf-8"))

    height = float(spec["height"])
    feats = spec["features"]
    excl_pts = [Point(spec["start"][0], spec["start"][1])]
    for g in spec.get("goals", []):
        excl_pts.append(Point(g["pos"][0], g["pos"][1]))
    for c in spec["corridors"]:
        for pt in c["points"]:
            excl_pts.append(Point(pt[0], pt[1]))

    # 1. Wall roughness features: floor to ceiling, <= max protrusion, >= 1.0 m from exclusions, >= 1.0 m free width
    max_rough = float(spec.get("wall_roughness_m", 0.0))
    wall_feats = feats.get("wall_features", [])
    if max_rough > 0.0:
        assert len(wall_feats) > 0, f"Expected wall features for {world_id} with wall_roughness={max_rough}"
    for wf in wall_feats:
        assert abs(float(wf["z_min"]) - 0.0) < 1e-6
        assert abs(float(wf["z_max"]) - height) < 1e-6
        assert float(wf["size"][2]) >= lidar_z
        assert float(wf["protrusion"]) <= max_rough + 1e-6
        fp = _rotated_rect(float(wf["pos"][0]), float(wf["pos"][1]), float(wf["size"][0]), float(wf["size"][1]), float(wf["yaw"]))
        for ep in excl_pts:
            assert fp.distance(ep) >= 1.0 - 1e-3, f"wall feature {wf['id']} within 1.0 m of {ep.coords[0]}"

    # Minimum corridor width >= 1.0 m everywhere wall features are present (erosion by 0.495 m keeps start connected)
    if wall_feats:
        wf_polys = _obstacle_polygons_from_spec(spec, include_rockfall=False)
        nav_poly = free_poly.difference(unary_union(wf_polys))
        eroded_1m = nav_poly.buffer(-0.495)
        start_pt = Point(spec["start"][0], spec["start"][1])
        assert eroded_1m.contains(start_pt), f"Start lost under 1.0 m width check in {world_id}"

    # 2. Ramps: angle_deg in {5,10,15,20}, full corridor width, >= 1.0 m landings, >= 1.2 m ceiling clearance, same friction
    for r in feats.get("ramps", []):
        assert float(r["angle_deg"]) in (5.0, 10.0, 15.0, 20.0)
        assert float(r["landing_start_m"]) >= 1.0 - 1e-6
        assert float(r["landing_end_m"]) >= 1.0 - 1e-6
        assert abs(float(r["width"]) - float(spec["corridors"][0]["width"])) < 1e-6
        max_z = max(float(r["z_start"]), float(r["z_end"]))
        assert height - max_z >= 1.2 - 1e-6, f"Ramp ceiling clearance {height - max_z:.3f} < 1.2 m"
        assert "ramp_00_col" in sdf_text
        assert f"<mu>{float(cfg['sdf']['ground_friction_mu']):.6f}</mu>" in sdf_text

    # 3. Rockfall: 2-3 boulders >= 0.5 m tall, metadata JSON records spawn time & positions
    for rf in feats.get("rockfall", []):
        assert 2 <= len(rf["boulders"]) <= 3
        for b in rf["boulders"]:
            assert float(b["size"][2]) >= 0.50
        if rf["variant"] == "partial":
            assert float(rf["passage_width_m"]) >= 0.90
            assert rf["expected_unreachable"] is False
        else:
            assert rf["expected_unreachable"] is True
    assert meta["rockfall"] == feats.get("rockfall", [])


def test_rubble_height_max_override() -> None:
    spec_default = make_world("loop", 3)
    assert any(float(r["height"]) > 0.05 for r in spec_default["features"]["rubble"])
    spec_low = make_world("loop", 3, params={"rubble_height_max": 0.035})
    assert len(spec_low["features"]["rubble"]) == len(spec_default["features"]["rubble"])
    for r in spec_low["features"]["rubble"]:
        assert 0.0 < float(r["height"]) <= 0.035 + 1e-6


@pytest.mark.parametrize(
    ("world_id", "seed", "params"),
    [
        ("corridor_long", 1, {}),
        ("corridor_long", 1, {"wall_roughness": 0.30, "wall_roughness_seed": 11}),
        ("zigzag", 2, {}),
        ("loop", 3, {}),
        ("ramp_5", 1, {}),
        ("ramp_10", 1, {}),
        ("ramp_15", 1, {}),
        ("ramp_20", 1, {}),
        ("mine_combined", 1, {}),
        ("mine_combined", 1, {"rockfall": "full"}),
        ("mine_combined_video", 1, {}),
    ],
)
def test_footprint_erosion_connectivity(world_id: str, seed: int, params: dict) -> None:
    """Connectivity from start to every goal by footprint erosion at 0.595 m, except expected_unreachable goals."""
    spec = make_world(world_id, seed, params=params)
    free_poly = compute_free_space(spec)
    obs = _obstacle_polygons_from_spec(spec, include_rockfall=True)
    nav_poly = free_poly.difference(unary_union(obs)) if obs else free_poly

    # Footprint width 0.595 m -> erosion radius 0.2975 m
    eroded = nav_poly.buffer(-0.595 / 2.0)
    start_pt = Point(spec["start"][0], spec["start"][1])
    assert eroded.contains(start_pt), f"{world_id}: start not inside 0.595 m eroded free space"

    goals = spec.get("goals", [])
    if not goals:
        from rover_worlds.spec import _sample_polyline_waypoints

        for c_idx, c in enumerate(spec["corridors"]):
            for w_idx, wp in enumerate(_sample_polyline_waypoints(c["points"], spacing_m=5.0, closed=bool(c.get("closed", False)), skip_start_m=2.0)):
                goals.append({"id": f"C{c_idx}_G{w_idx}", "pos": wp, "expected_unreachable": False})

    has_unreachable = False
    for g in goals:
        gpt = Point(float(g["pos"][0]), float(g["pos"][1]))
        connected = _same_component(eroded, start_pt, gpt)
        if g.get("expected_unreachable", False):
            has_unreachable = True
            assert not connected, f"{world_id}: goal {g['id']} marked expected_unreachable but is connected!"
        else:
            assert connected, f"{world_id}: goal {g['id']} at {g['pos'][:2]} disconnected after 0.595 m erosion!"
    if params.get("rockfall") == "full":
        assert has_unreachable, f"{world_id} full rockfall must flag downstream goals as expected_unreachable"


@pytest.mark.parametrize(
    ("world_id", "seed", "params"),
    [
        ("corridor_long", 1, {}),
        ("corridor_long", 1, {"wall_roughness": 0.30, "wall_roughness_seed": 11}),
        ("zigzag", 2, {}),
        ("loop", 3, {}),
        ("climb", 1, {}),
        ("ramp_5", 1, {}),
        ("ramp_10", 1, {}),
        ("ramp_15", 1, {}),
        ("ramp_20", 1, {}),
        ("mine_combined", 1, {}),
    ],
)
def test_ign_sdf_validate_all_worlds(tmp_path: Path, world_id: str, seed: int, params: dict) -> None:
    """Every generated world must pass ign sdf -k."""
    cfg = load_worlds_config()
    spec = make_world(world_id, seed, params=params)
    free_poly = compute_free_space(spec)
    sdf_path = write_sdf(spec, free_poly, cfg, tmp_path / f"{world_id}_s{seed}.sdf")
    proc = subprocess.run(["ign", "sdf", "-k", str(sdf_path)], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"ign sdf -k failed for {world_id}: {proc.stdout}\n{proc.stderr}"
    assert "Valid." in proc.stdout


@pytest.mark.parametrize(
    ("world_id", "seed", "params"),
    [
        ("corridor_long", 1, {}),
        ("corridor_long", 1, {"wall_roughness": 0.30, "wall_roughness_seed": 11}),
        ("zigzag", 2, {}),
        ("loop", 3, {}),
        ("loop", 3, {"rubble_height_max": 0.15}),
        ("ramp_5", 1, {}),
        ("ramp_10", 1, {}),
        ("ramp_15", 1, {}),
        ("ramp_20", 1, {}),
        ("mine_combined", 1, {}),
        ("mine_combined", 1, {"rockfall": "full"}),
        ("mine_combined_video", 1, {}),
    ],
)
def test_no_floor_object_in_forbidden_band(world_id: str, seed: int, params: dict) -> None:
    """ policy: no floor object in rover-reachable areas may lie in (max_floor_obstacle_m, lidar_visible_min_m)."""
    cfg = load_worlds_config()
    max_floor = float(cfg["features"]["max_floor_obstacle_m"])
    lidar_min = float(cfg["features"]["lidar_visible_min_m"])
    assert abs(max_floor - 0.06) < 1e-6
    assert abs(lidar_min - 0.23) < 1e-6

    spec = make_world(world_id, seed, params=params)
    feats = spec["features"]
    eps = 1e-6

    for idx, rub in enumerate(feats.get("rubble", [])):
        top = float(rub["height"])
        in_forbidden = (max_floor + eps) < top < (lidar_min - eps)
        assert not in_forbidden, f"{world_id}_s{seed} rubble_{idx:02d} top={top} in forbidden band ({max_floor}, {lidar_min})"

    for idx, blk in enumerate(feats.get("blocks", [])):
        top = float(blk["size"][2])
        in_forbidden = (max_floor + eps) < top < (lidar_min - eps)
        assert not in_forbidden, f"{world_id}_s{seed} block_{idx:02d} top={top} in forbidden band ({max_floor}, {lidar_min})"

    for rf in feats.get("rockfall", []):
        for b in rf.get("boulders", []):
            top = float(b["size"][2])
            in_forbidden = (max_floor + eps) < top < (lidar_min - eps)
            assert not in_forbidden, f"{world_id}_s{seed} rockfall {b['id']} top={top} in forbidden band ({max_floor}, {lidar_min})"

    for wf in feats.get("wall_features", []):
        top = float(wf["z_max"])
        in_forbidden = (max_floor + eps) < top < (lidar_min - eps)
        assert not in_forbidden, f"{world_id}_s{seed} wall_feature {wf['id']} top={top} in forbidden band ({max_floor}, {lidar_min})"

