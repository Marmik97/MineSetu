#!/usr/bin/env python3
""" Mine-Look SDF Post-Processor & Terminal Gas HUD tests (no Gazebo, ROS_DOMAIN_ID=79).

Run with:
  source /opt/ros/humble/setup.bash
  ROS_DOMAIN_ID=79 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_look_and_hud.py -v -s
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import pytest
from shapely.geometry import Polygon

WS_DIR = Path(__file__).resolve().parents[1]
TOOLS_DIR = WS_DIR / "tools"
CONFIG_PATH = WS_DIR / "config" / "look.yaml"
WORLDS_CFG_PATH = WS_DIR / "config" / "worlds.yaml"

sys.path.insert(0, str(WS_DIR / "src" / "rover_worlds"))
sys.path.insert(0, str(WS_DIR / "src" / "sim_gz"))
sys.path.insert(0, str(TOOLS_DIR))

from rover_worlds.spec import compute_free_space, load_worlds_config, make_world, write_world_yaml  # noqa: E402
from sim_gz.sdf_gen import write_sdf  # noqa: E402
import make_look_world  # noqa: E402
import gas_hud  # noqa: E402


TEST_WORLDS = [
    ("corridor_long", 1),
    ("mine_combined_video", 1),
    ("loop", 3),
]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _generate_base_world(world_id: str, seed: int, out_dir: Path) -> tuple[Path, Path, Polygon]:
    cfg = load_worlds_config(WORLDS_CFG_PATH)
    spec = make_world(world_id, seed, config_path=WORLDS_CFG_PATH)
    free_poly = compute_free_space(spec)
    prefix = f"{world_id}_s{seed}"
    wy_path = write_world_yaml(spec, out_dir / f"{prefix}.world.yaml")
    sdf_path = write_sdf(spec, free_poly, cfg, out_dir / f"{prefix}.sdf")
    return sdf_path, wy_path, free_poly


def _visual_z_min_and_poly(vis: ET.Element) -> tuple[float, Polygon]:
    """Compute exact minimum z and 2D XY footprint Polygon of an added visual."""
    pose_vals = [float(v) for v in (vis.findtext("pose") or "0 0 0 0 0 0").split()]
    cx, cy, cz, _roll, pitch, yaw = pose_vals
    geom = vis.find("geometry")
    assert geom is not None
    box_el = geom.find("box")
    cyl_el = geom.find("cylinder")
    if box_el is not None:
        sx, sy, sz = [float(v) for v in (box_el.findtext("size") or "0 0 0").split()]
        z_min = cz - sz / 2.0
        poly = make_look_world._oriented_box_polygon(cx, cy, sx, sy, yaw)
        return z_min, poly
    if cyl_el is not None:
        r = float(cyl_el.findtext("radius") or "0")
        length = float(cyl_el.findtext("length") or "0")
        if abs(abs(pitch) - math.pi / 2.0) < 0.05:
            # Horizontal cylinder aligned along yaw
            z_min = cz - r
            poly = make_look_world._oriented_box_polygon(cx, cy, length, 2.0 * r, yaw)
        else:
            z_min = cz - length / 2.0
            poly = make_look_world._oriented_box_polygon(cx, cy, 2.0 * r, 2.0 * r, yaw)
        return z_min, poly
    raise AssertionError(f"Unsupported geometry in visual {vis.attrib.get('name')}")


def _collision_bytes_list(sdf_path: Path) -> list[bytes]:
    root = ET.parse(sdf_path).getroot()
    return [ET.tostring(col, encoding="utf-8") for col in root.iter("collision")]


@pytest.mark.parametrize("world_id,seed", TEST_WORLDS)
def test_make_look_world_rules_and_ign_check(world_id: str, seed: int, tmp_path: Path) -> None:
    """Validate SDF parse, ign sdf -k, byte-identical collisions, z & free-poly rules, lamps <= 16, determinism, --open-top."""
    in_sdf, _wy, free_poly = _generate_base_world(world_id, seed, tmp_path)
    in_hash_before = _sha256(in_sdf)
    in_collisions = _collision_bytes_list(in_sdf)

    out_sdf = tmp_path / f"{world_id}_s{seed}_look.sdf"
    res = subprocess.run(
        [
            sys.executable,
            str(TOOLS_DIR / "make_look_world.py"),
            str(in_sdf),
            str(out_sdf),
            "--seed",
            "7",
            "--config",
            str(CONFIG_PATH),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=True,
   )
    assert "MAKE_LOOK_WORLD" in res.stdout

    # 1. Input file unchanged
    assert _sha256(in_sdf) == in_hash_before, "Input SDF hash changed!"

    # 2. Output parses & passes ign sdf -k
    out_root = ET.parse(out_sdf).getroot()
    chk = subprocess.run(
        ["ign", "sdf", "-k", str(out_sdf)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
   )
    assert chk.returncode == 0, f"ign sdf -k failed on {world_id}_s{seed}: {chk.stdout}\n{chk.stderr}"

    # 3. Collision subtrees byte-identical and zero collisions added
    out_collisions = _collision_bytes_list(out_sdf)
    assert len(out_collisions) == len(in_collisions)
    assert out_collisions == in_collisions, "Original <collision> subtrees were modified!"

    # 4. Point lamps <= 16, no shadows
    world_el = out_root.find("world")
    assert world_el is not None
    point_lights = [l for l in world_el.findall("light") if l.attrib.get("type") == "point"]
    assert 1 <= len(point_lights) <= 16, f"Expected 1..16 point lamps, got {len(point_lights)}"
    for lamp in point_lights:
        assert (lamp.findtext("cast_shadows") or "").strip() == "false"

    # 5. No flat mid-grey on walls, floor, or ceiling
    link_el = world_el.find(".//link")
    assert link_el is not None
    for vis in link_el.findall("visual"):
        vname = vis.attrib.get("name", "")
        diff = (vis.findtext("material/diffuse") or "").strip()
        if vname.startswith("wall_"):
            assert diff != "0.550000 0.550000 0.550000 1.000000"
        elif vname.startswith("floor_"):
            assert diff != "0.450000 0.450000 0.450000 1.000000"
        elif vname.startswith("ceiling_"):
            assert diff != "0.500000 0.500000 0.500000 1.000000"

    # 6. Every added visual obeys z >= 0.50 and free-polygon rule below z = 1.80
    added_visuals = [v for v in link_el.findall("visual") if v.attrib.get("name", "").startswith("look_")]
    assert len(added_visuals) > 0, "Expected added look_* visuals"

    interior_free = free_poly.buffer(-0.06)
    min_z_seen = float("inf")
    min_clearance_to_free = float("inf")
    for vis in added_visuals:
        vname = vis.attrib.get("name", "")
        z_min, vpoly = _visual_z_min_and_poly(vis)
        min_z_seen = min(min_z_seen, z_min)
        assert z_min >= 0.50 - 1e-6, f"Visual {vname} violates z>=0.50: z_min={z_min:.4f}"
        if z_min < 1.80 - 1e-6:
            clr = float(vpoly.distance(interior_free))
            min_clearance_to_free = min(min_clearance_to_free, clr)
            assert not vpoly.intersects(interior_free), (
                f"Visual {vname} (z_min={z_min:.3f}) intrudes >0.06 m into free_poly"
           )

    print(
        f"LOOK_CHECK {world_id}_s{seed}: lamps={len(point_lights)} added_vis={len(added_visuals)} "
        f"min_added_z={min_z_seen:.4f}m min_free_interior_clearance={min_clearance_to_free:.4f}m"
   )

    # 7. Deterministic per seed
    out_sdf_2 = tmp_path / f"{world_id}_s{seed}_look_repeat.sdf"
    subprocess.run(
        [
            sys.executable,
            str(TOOLS_DIR / "make_look_world.py"),
            str(in_sdf),
            str(out_sdf_2),
            "--seed",
            "7",
            "--config",
            str(CONFIG_PATH),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
   )
    assert out_sdf.read_bytes() == out_sdf_2.read_bytes(), "Output not deterministic for identical seed!"

    # 8. --open-top removes ONLY the ceiling visual (ceiling collision stays)
    out_open = tmp_path / f"{world_id}_s{seed}_open.sdf"
    subprocess.run(
        [
            sys.executable,
            str(TOOLS_DIR / "make_look_world.py"),
            str(in_sdf),
            str(out_open),
            "--open-top",
            "--seed",
            "7",
            "--config",
            str(CONFIG_PATH),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
   )
    open_root = ET.parse(out_open).getroot()
    open_vis_names = [v.attrib.get("name", "") for v in open_root.iter("visual")]
    open_col_names = [c.attrib.get("name", "") for c in open_root.iter("collision")]
    assert not any(n.startswith("ceiling_") for n in open_vis_names), "--open-top did not remove ceiling visual"
    assert any(n.startswith("ceiling_") for n in open_col_names), "--open-top removed ceiling collision!"
    assert _collision_bytes_list(out_open) == in_collisions
    chk_open = subprocess.run(["ign", "sdf", "-k", str(out_open)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert chk_open.returncode == 0, f"ign sdf -k failed on --open-top: {chk_open.stderr}"


def test_gas_hud_ros_fake_publisher_and_no_gt() -> None:
    """Fake ROS publisher on ROS_DOMAIN_ID=79 -> gas_hud prints flag text, profile, disclaimer, and subscribes to zero GT topics."""
    src = (TOOLS_DIR / "gas_hud.py").read_text(encoding="utf-8")
    assert "/ground_truth" not in src, "gas_hud.py must never reference /ground_truth topics"

    os.environ["ROS_DOMAIN_ID"] = "79"
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "79"

    hud_proc = subprocess.Popen(
        [
            sys.executable,
            str(TOOLS_DIR / "gas_hud.py"),
            "--hz",
            "5",
            "--no-clear",
            "--duration",
            "1.8",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
   )

    import rclpy
    from builtin_interfaces.msg import Time as RosTime
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Temperature
    from std_msgs.msg import Float32, String

    rclpy.init(args=None)
    pub_node = Node("p11_fake_gas_pub")
    try:
        pub_clock = pub_node.create_publisher(Clock, "/clock", 10)
        pub_flags = pub_node.create_publisher(String, "/gas/flags", 10)
        pub_temp = pub_node.create_publisher(Temperature, "/gas/temp", 10)
        pub_mq4 = pub_node.create_publisher(Float32, "/gas/mq4_v", 10)
        pub_exp = pub_node.create_publisher(String, "/exploration/state", 10)

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and pub_flags.get_subscription_count() < 1:
            rclpy.spin_once(pub_node, timeout_sec=0.05)
        assert pub_flags.get_subscription_count() >= 1, "gas_hud did not subscribe to /gas/flags"

        # Verify no ground-truth topics are subscribed by gas_hud
        topics_and_types = pub_node.get_topic_names_and_types()
        assert not any(t.startswith("/ground_truth") for t, _ in topics_and_types)

        payload = {
            "profile": "NIOSH_OSHA",
            "any_flagged": True,
            "max_level": 2,
            "active_flags": ["CH4_WARN_10LEL", "H2S_DANGER"],
            "gases": {
                "ch4": {"species": "ch4", "level": 1, "max_level": 2, "label": "CH4_WARN_10LEL", "valid": True, "value": 5200.0, "unit": "ppm"},
                "co": {"species": "co", "level": 0, "max_level": 2, "label": "CLEAR", "valid": True, "value": 12.0, "unit": "ppm"},
                "h2s": {"species": "h2s", "level": 2, "max_level": 2, "label": "H2S_DANGER", "valid": True, "value": 24.5, "unit": "ppm"},
                "o2": {"species": "o2", "level": 0, "max_level": 2, "label": "CLEAR", "valid": True, "value": 20.8, "unit": "%vol"},
            },
        }
        for step in range(8):
            clk = Clock()
            clk.clock = RosTime(sec=42 + step, nanosec=0)
            pub_clock.publish(clk)
            pub_flags.publish(String(data=json.dumps(payload)))
            pub_exp.publish(String(data="exploring"))
            pub_mq4.publish(Float32(data=2.345))
            tmsg = Temperature()
            tmsg.temperature = 31.5
            pub_temp.publish(tmsg)
            rclpy.spin_once(pub_node, timeout_sec=0.02)
            time.sleep(0.12)

        stdout, stderr = hud_proc.communicate(timeout=15)
    finally:
        pub_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if hud_proc.poll() is None:
            hud_proc.kill()
            hud_proc.communicate()

    assert hud_proc.returncode == 0, f"gas_hud failed: stderr={stderr!r}"
    assert gas_hud.DISCLAIMER_LINE in stdout
    assert "NIOSH_OSHA" in stdout
    assert "CH4_WARN_10LEL" in stdout
    assert "H2S_DANGER" in stdout
    assert "exploring" in stdout
    assert "31.50 degC" in stdout
    assert "no data" in stdout  # un-published raw topics (/gas/mq7_v, etc.)
    assert "\033[" in stdout  # ANSI colours active
