import math

import cv2
import numpy as np
import pytest

from rover_core import protocol as P
from rover_core.crack_metrics import measure, mm_per_px, pixel_bearing
from rover_core.frontiers import FrontierExplorer, GridInfo, find_frontiers
from rover_core.geometry import range_at, project_detection
from rover_core.mapdiff import PlanSpec, compare
from rover_core.mission import MissionReader, MissionWriter, grid_to_image, image_to_grid
from rover_core.safety import assess
from rover_core.segmenter import ClassicalCrackDetector
from rover_core.debrief import build_report, hash_manifest, _flatten_detections


# ---------------------------------------------------------------- protocol
def test_protocol_roundtrip_and_checksum():
    line = P.encode("S", 1200, 0.5, 12.0, 20.8, 35.0, 50.0, 29.5, 70.0)
    f = P.decode(line)
    assert isinstance(f, P.SensorFrame) and f.o2_pct == pytest.approx(20.8)
    bad = line.replace(b"20.8", b"21.8")
    with pytest.raises(P.ProtocolError):
        P.decode(bad)


def test_line_buffer_handles_partial_and_garbage():
    lb = P.LineBuffer()
    a = P.encode("E", 10, 5, 7)
    b = P.encode("H", 20, 0b10001)
    out = lb.feed(a[:5]) + lb.feed(a[5:] + b"junk*00\n" + b)
    assert [type(x).__name__ for x in out] == ["EncoderFrame", "HeartbeatFrame"]
    assert out[1].flags["estop_active"] and out[1].flags["cmd_timeout"]
    assert lb.errors == 1


def test_odometry_straight_and_turn():
    odo = P.DiffDriveOdometry(wheel_radius=0.05, wheel_base=0.3, ticks_per_rev=1000)
    odo.update(P.EncoderFrame(0, 0, 0))
    ticks_1m = int(1000 / (2 * math.pi * 0.05))
    odo.update(P.EncoderFrame(1000, ticks_1m, ticks_1m))
    assert odo.x == pytest.approx(1.0, abs=0.01) and abs(odo.y) < 1e-6
    # spin in place 90 deg: each wheel travels pi/2 * b/2
    arc = math.pi / 2 * 0.15
    t = int(arc / (2 * math.pi * 0.05) * 1000)
    odo.update(P.EncoderFrame(2000, ticks_1m - t, ticks_1m + t))
    assert odo.yaw == pytest.approx(math.pi / 2, abs=0.02)


def test_twist_saturation_keeps_ratio():
    l, r = P.twist_to_wheels(1.0, 2.0, 0.3, 0.5)
    assert max(abs(l), abs(r)) == pytest.approx(0.5)
    assert r / l == pytest.approx((1.0 + 0.3) / (1.0 - 0.3))


# ---------------------------------------------------------------- frontiers
def corridor_grid():
    """10 m x 4 m world, 0.05 m cells. A 1.5 m wide corridor along x; robot has
    explored x in [0, 4] m only."""
    res = 0.05
    g = np.full((80, 200), -1, np.int8)
    info = GridInfo(res, 0.0, 0.0, 200, 80)
    g[20:21, 0:80] = 100          # lower wall (y=1.0)
    g[50:51, 0:80] = 100          # upper wall (y=2.5)
    g[21:50, 0:80] = 0            # free corridor explored up to x=4 m
    return g, info


def test_frontier_found_at_corridor_end():
    g, info = corridor_grid()
    fr = find_frontiers(g, info, robot_xy=(1.0, 1.75))
    assert fr, "expected a frontier"
    gx, gy = fr[0].goal
    assert 3.5 < gx <= 4.0 and 1.2 < gy < 2.3


def test_explorer_blacklists_and_finishes():
    g, info = corridor_grid()
    ex = FrontierExplorer(done_after_empty=2)
    goal = ex.next_goal(g, info, (1.0, 1.75))
    ex.report_result(False)
    assert ex.next_goal(g, info, (1.0, 1.75)) is None  # only frontier blacklisted
    assert not ex.done
    ex.next_goal(g, info, (1.0, 1.75))
    assert ex.done and goal is not None


# ---------------------------------------------------------------- crack metrics
def test_crack_metrics_straight_line():
    m = np.zeros((200, 400), np.uint8)
    m[98:103, 50:351] = 1          # exactly 5 px wide, 300 px long
    cm = measure(m, scale_mm_per_px=0.5)
    assert cm.length_px == pytest.approx(300, rel=0.05)
    assert cm.max_width_px == pytest.approx(5, abs=1.5)
    assert cm.max_width_mm == pytest.approx(2.5, abs=0.75)
    assert cm.severity == "moderate"


def test_crack_metrics_diagonal_length():
    m = np.zeros((300, 300), np.uint8)
    cv2.line(m, (20, 20), (220, 220), 1, thickness=1)
    cm = measure(m)
    assert cm.length_px == pytest.approx(200 * math.sqrt(2), rel=0.05)


def test_scale_and_bearing():
    # 90 deg HFOV, 1 m away -> view 2 m wide, 1000 px -> 2 mm/px
    assert mm_per_px(1.0, 90, 1000) == pytest.approx(2.0)
    assert pixel_bearing(500, 1000, 90) == pytest.approx(0)
    assert pixel_bearing(1000, 1000, 90) == pytest.approx(-math.pi / 4)  # right edge -> negative


# ---------------------------------------------------------------- geometry
def test_range_and_projection():
    ranges = [5.0] * 360
    ranges[90] = 2.0
    ranges[89] = ranges[91] = 2.0
    r = range_at(ranges, -math.pi, math.radians(1), math.radians(-90), math.radians(1))
    assert r == pytest.approx(2.0)
    x, y = project_detection(1, 1, math.pi / 2, 0.0, 2.0)
    assert (x, y) == pytest.approx((1, 3))


# ---------------------------------------------------------------- map diff
def make_plan():
    """L-shaped drive: 20 m east then 10 m north, 2 m wide, 0.1 m/px plan."""
    plan = np.zeros((200, 300), np.uint8)          # rock
    cv2.rectangle(plan, (20, 150), (220, 170), 255, -1)   # east leg
    cv2.rectangle(plan, (200, 50), (220, 170), 255, -1)   # north leg
    return plan, PlanSpec(resolution=0.1, start_px=(25, 160), start_yaw_deg=0.0)


def slam_from_plan(plan, spec, blocked_box_px=None, res=0.05, yaw_deg=0.0):
    """Fake SLAM map in the robot-start frame, sampled independently of the code
    under test: every SLAM cell centre is rotated into plan axes by the robot's
    start yaw and looked up in the plan. A blockage hides everything past it."""
    free = plan > 200
    if blocked_box_px:
        x0, y0, x1, y1 = blocked_box_px
        free = free.copy()
        free[:y1, x0:x1 + 1] = False
    info = GridInfo(res, -25.0, -25.0, 1000, 1000)
    rows, cols = np.mgrid[0:1000, 0:1000]
    x = info.origin_x + (cols + 0.5) * res          # robot-start frame
    y = info.origin_y + (rows + 0.5) * res
    th = math.radians(yaw_deg)
    xp = math.cos(th) * x - math.sin(th) * y         # plan axes (x right, y up)
    yp = math.sin(th) * x + math.cos(th) * y
    u = np.floor(spec.start_px[0] + xp / spec.resolution).astype(int)
    v = np.floor(spec.start_px[1] - yp / spec.resolution).astype(int)
    ok = (u >= 0) & (u < plan.shape[1]) & (v >= 0) & (v < plan.shape[0])
    grid = np.full((1000, 1000), -1, np.int8)
    seen = np.zeros_like(ok)
    seen[ok] = free[v[ok], u[ok]]
    grid[seen] = 0
    k = np.ones((3, 3), np.uint8)
    edge = (cv2.dilate(seen.astype(np.uint8), k) > 0) & ~seen
    grid[edge] = 100                                  # walls / debris face
    return grid, info


def test_mapdiff_finds_blockage():
    plan, spec = make_plan()
    # debris blocks the north leg between rows 90..110
    grid, info = slam_from_plan(plan, spec, blocked_box_px=(200, 90, 220, 110))
    rep, overlay, labels = compare(plan, spec, grid, info, refine=False)
    assert overlay.shape[:2] == plan.shape
    blocked = [r for r in rep.regions if r.kind == "blocked"]
    assert blocked, rep.as_dict()
    # blockage face sits near plan row ~110, i.e. about 5 m north of start
    assert 195 < blocked[0].centroid_px[0] < 225
    assert rep.not_reached_m2 > 5           # area beyond the blockage
    assert 50 < rep.coverage_pct < 95


def test_mapdiff_clean_run_has_no_blockage():
    plan, spec = make_plan()
    grid, info = slam_from_plan(plan, spec)
    rep, _, _ = compare(plan, spec, grid, info, refine=False)
    assert not [r for r in rep.regions if r.kind == "blocked"]
    assert rep.coverage_pct > 90


def test_mapdiff_with_rotated_start():
    plan, spec = make_plan()
    grid, info = slam_from_plan(plan, PlanSpec(spec.resolution, spec.start_px, 90.0), yaw_deg=90.0)
    rep, _, _ = compare(plan, PlanSpec(spec.resolution, spec.start_px, 90.0), grid, info, refine=False)
    assert rep.coverage_pct > 90
    assert not [r for r in rep.regions if r.kind == "blocked"]


def test_mapdiff_ecc_fixes_small_start_error():
    plan, spec = make_plan()
    grid, info = slam_from_plan(plan, spec, yaw_deg=0.0)
    wrong = PlanSpec(spec.resolution, (spec.start_px[0] + 4, spec.start_px[1] - 3), 0.0)
    rep_raw, _, _ = compare(plan, wrong, grid, info, refine=False)
    rep_ecc, _, _ = compare(plan, wrong, grid, info, refine=True)
    assert rep_ecc.ecc_correction["status"] == "applied"
    assert rep_ecc.coverage_pct > rep_raw.coverage_pct
    assert rep_ecc.coverage_pct > 90


# ---------------------------------------------------------------- mission + safety
def test_mission_roundtrip(tmp_path):
    w = MissionWriter(str(tmp_path), "test run")
    w.log_pose(1.0, 0.0, 0.0, 0.0)
    assert w.log_env(1.0, 0, 0, {"ch4_pct": 1.3, "o2_pct": 20.9}) == "danger"
    img = np.zeros((10, 10, 3), np.uint8)
    w.add_detection(img, img, {"t": 1.0, "world_xy": [1, 2]})
    g, info = corridor_grid()
    w.save_map(g, info)
    w.finish()
    (m,) = MissionReader.list(tmp_path)
    r = MissionReader(m)
    assert r.meta["summary"]["worst_env_level"] == "danger"
    assert r.detections()[0]["id"] == "det_00001"
    g2, info2 = r.map()
    assert (g2 == g).all() and info2 == info
    assert (image_to_grid(grid_to_image(g)) == np.where(g >= 50, 100, g)).all()


def test_safety_levels():
    a = assess({"o2_pct": 19.3, "co_ppm": 10, "h2s_ppm": 22.0})
    assert a["o2_pct"] == "warn" and a["h2s_ppm"] == "danger" and a["overall"] == "danger"


# ---------------------------------------------------------------- classical detector
def test_classical_detector_finds_synthetic_crack():
    rng = np.random.default_rng(0)
    img = rng.normal(130, 18, (480, 640)).astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 2)
    pts = np.array([[60, 100], [200, 180], [330, 210], [470, 330], [600, 380]], np.int32)
    cv2.polylines(img, [pts], False, 40, thickness=4)
    bgr = cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    dets = ClassicalCrackDetector()(bgr)
    assert dets
    biggest = max(dets, key=lambda d: d.mask.sum())
    assert biggest.box[2] - biggest.box[0] > 300


# ---------------------------------------------------------------- debrief
def test_flatten_detections_handles_both_record_shapes():
    flat = {"id": "det_00001", "t": 12.5, "metrics": {"severity": "minor"}, "world_xy": [1, 2]}
    grouped = {"id": "det_00002", "t": 25.0, "cracks": [
        {"metrics": {"severity": "severe"}, "world_xy": [3, 4]},
        {"metrics": {"severity": "minor"}, "world_xy": [5, 6]},
    ]}
    out = _flatten_detections([flat, grouped])
    assert len(out) == 3
    assert out[0]["metrics"]["severity"] == "minor" and out[0]["t"] == 12.5
    assert out[1]["metrics"]["severity"] == "severe" and out[1]["image_id"] == "det_00002"
    assert out[1]["id"] == "det_00002#0" and out[1]["t"] == 25.0
    assert out[2]["t"] == 25.0


def test_hash_manifest_detects_tampering(tmp_path):
    (tmp_path / "a.txt").write_text("hello")
    m1 = hash_manifest(tmp_path)
    (tmp_path / "a.txt").write_text("hello!")
    m2 = hash_manifest(tmp_path)
    assert m1["a.txt"] != m2["a.txt"]


def test_build_report_is_honest_about_missing_sensors(tmp_path):
    w = MissionWriter(str(tmp_path), name="t")
    w.finish()
    report = build_report(w.dir)
    assert report["schema_version"] == "1.3"
    assert report["health"]["available"] is False
    assert "pits" in report["hazards"]["not_available"]
    assert report["hazards"]["heatmaps"]["h2s_ppm"]["available"] is False
    assert report["playback"]["available"] is False
    assert report["findings"]["count"] == 0


def test_per_gas_heatmaps_and_playback(tmp_path):
    w = MissionWriter(str(tmp_path), name="gas_run")
    w.log_pose(10.0, 0.5, 0.5, 0.0)
    w.log_pose(12.0, 1.5, 0.5, 0.1)
    w.log_env(10.0, 0.5, 0.5, {"ch4_pct": 0.2, "co_ppm": 5.0, "o2_pct": 20.8, "h2s_ppm": 12.0, "temp_c": 29.0})
    w.log_env(12.0, 1.5, 0.5, {"ch4_pct": 1.3, "co_ppm": 5.0, "o2_pct": 20.8, "h2s_ppm": 12.0, "temp_c": 29.0})
    g, info = corridor_grid()
    w.save_map(g, info)
    w.finish()

    report = build_report(w.dir)
    hms = report["hazards"]["heatmaps"]
    assert hms["ch4_pct"]["available"] is True and hms["ch4_pct"]["cell_m"] == 0.25
    assert hms["ch4_pct"]["direction"] == "high"
    assert hms["o2_pct"]["direction"] == "low"
    assert hms["ch4_pct"]["thresholds"] == {"warn": 1.0, "danger": 1.25}
    assert hms["h2s_ppm"]["available"] is True
    assert any(c[3] == "danger" for c in hms["ch4_pct"]["cells"])
    assert any(c[3] == "warn" for c in hms["h2s_ppm"]["cells"])
    pb = report["playback"]
    assert pb["available"] is True
    assert pb["duration_s"] == pytest.approx(2.0)
    assert len(pb["pose_samples"]) == 2
    assert len(pb["env_samples"]) == 2
    # Per-sensor levels must be independent (CH4 danger must not taint O2 ok)
    assert pb["env_samples"][1]["levels"]["ch4_pct"] == "danger"
    assert pb["env_samples"][1]["levels"]["o2_pct"] == "ok"
    assert pb["env_samples"][1]["levels"]["h2s_ppm"] == "warn"
