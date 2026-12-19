"""Tests for rover sensor mount frames (: gas_cluster_link and temp_link clearance)."""

import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml


WS_DIR = Path(__file__).resolve().parents[3]
XACRO_PATH = WS_DIR / "src" / "rover_description" / "urdf" / "rover.urdf.xacro"
CAD_CFG_PATH = WS_DIR / "config" / "cad_rover.yaml"
SENSORS_CFG_PATH = WS_DIR / "config" / "sensors.yaml"


def _expand_urdf(support_model: str = "cad_tracked") -> ET.Element:
    proc = subprocess.run(
        ["xacro", str(XACRO_PATH), f"support_model:={support_model}"],
        capture_output=True,
        text=True,
        check=True,
   )
    return ET.fromstring(proc.stdout)


def _joint_origin(root: ET.Element, child_link: str) -> tuple[str, np.ndarray, np.ndarray]:
    for j in root.findall("joint"):
        c = j.find("child")
        if c is not None and c.attrib.get("link") == child_link:
            parent = j.find("parent").attrib["link"]
            orig = j.find("origin")
            xyz = np.array([float(v) for v in orig.attrib.get("xyz", "0 0 0").split()], dtype=float)
            rpy = np.array([float(v) for v in orig.attrib.get("rpy", "0 0 0").split()], dtype=float)
            return parent, xyz, rpy
    raise KeyError(f"Joint for child link '{child_link}' not found in URDF")


def _rpy_to_rot(rpy: np.ndarray) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _point_in_sensor_cone(
    pt: np.ndarray, origin: np.ndarray, rpy: np.ndarray, hfov_deg: float, vfov_deg: float
) -> bool:
    rot = _rpy_to_rot(rpy)
    local = rot.T @ (pt - origin)
    if local[0] <= 1e-6:
        return False
    h_ang = abs(math.degrees(math.atan2(local[1], local[0])))
    v_ang = abs(math.degrees(math.atan2(local[2], local[0])))
    return (h_ang <= hfov_deg / 2.0) and (v_ang <= vfov_deg / 2.0)


@pytest.mark.parametrize("support_model", ["cad_tracked", "wheeled"])
def test_gas_frames_clear_of_lidar_scan_plane(support_model: str) -> None:
    """Fail if any gas/temp frame is within clearance of the LiDAR scan plane in z."""
    root = _expand_urdf(support_model)
    _, lidar_xyz, _ = _joint_origin(root, "lidar_link")
    lidar_z = float(lidar_xyz[2])

    gas_links = ["gas_intake_link"]
    if support_model == "cad_tracked":
        gas_links.extend(["gas_cluster_link", "temp_link"])

    for lname in gas_links:
        parent, xyz, _ = _joint_origin(root, lname)
        assert parent == "base_link", f"{lname} expected parent base_link, got {parent}"
        min_dz = 0.015 if lname in ("gas_cluster_link", "temp_link") else 0.03
        dz = abs(float(xyz[2]) - lidar_z)
        assert dz >= min_dz - 1e-6, (
            f"{support_model}: {lname} z={xyz[2]:.4f} m is within {min_dz:.3f} m of LiDAR scan plane z={lidar_z:.4f} m (dz={dz:.4f} m)"
       )


def test_cad_gas_and_temp_placement_and_no_collision() -> None:
    """Verify  on-deck gas_cluster_link and temp_link constraints on cad_tracked."""
    root = _expand_urdf("cad_tracked")
    cad = yaml.safe_load(CAD_CFG_PATH.read_text(encoding="utf-8"))
    scfg = yaml.safe_load(SENSORS_CFG_PATH.read_text(encoding="utf-8"))

    _, lidar_xyz, _ = _joint_origin(root, "lidar_link")
    _, gas_xyz, _ = _joint_origin(root, "gas_cluster_link")
    _, temp_xyz, _ = _joint_origin(root, "temp_link")
    _, cam_xyz, cam_rpy = _joint_origin(root, "camera_link")

    # 1. Both frames ON deck: z in [deck_top, scan_plane - 0.015].
    deck_top_z = float(cad["size"]["side_plate_z_top_m"])
    scan_max_z = float(lidar_xyz[2]) - 0.015
    assert deck_top_z - 1e-6 <= gas_xyz[2] <= scan_max_z + 1e-6, (
        f"gas_cluster_link z={gas_xyz[2]:.4f} not in [{deck_top_z:.4f}, {scan_max_z:.4f}]"
   )
    assert deck_top_z - 1e-6 <= temp_xyz[2] <= scan_max_z + 1e-6, (
        f"temp_link z={temp_xyz[2]:.4f} not in [{deck_top_z:.4f}, {scan_max_z:.4f}]"
   )

    # 2. At least 0.10 m apart.
    sep = float(np.linalg.norm(gas_xyz - temp_xyz))
    assert sep >= 0.10 - 1e-6, f"gas_cluster_link and temp_link separation {sep:.4f} m < 0.10 m"

    # 3. Outside camera FOV (70 deg H x ~47 deg V).
    cam_hfov = float(scfg["ov9782"]["hfov_deg"]["value"])
    cam_vfov = cam_hfov * float(scfg["ov9782"]["height_px"]["value"]) / float(scfg["ov9782"]["width_px"]["value"])
    assert not _point_in_sensor_cone(gas_xyz, cam_xyz, cam_rpy, cam_hfov, cam_vfov)
    assert not _point_in_sensor_cone(temp_xyz, cam_xyz, cam_rpy, cam_hfov, cam_vfov)

    # 4. Outside every ToF cone (27 deg H x 27 deg V).
    for tof in scfg["tof_sensors"]:
        tframe = tof["frame"]
        spec_key = tof["spec"]
        hfov = float(scfg[spec_key]["fov_deg"]["value"])
        vfov = max(float(scfg[spec_key]["vfov_deg"]["value"]), hfov)
        _, t_xyz, t_rpy = _joint_origin(root, tframe)
        assert not _point_in_sensor_cone(gas_xyz, t_xyz, t_rpy, hfov, vfov), f"gas_cluster_link inside {tframe} cone"
        assert not _point_in_sensor_cone(temp_xyz, t_xyz, t_rpy, hfov, vfov), f"temp_link inside {tframe} cone"

    # 5. Zero collision geometry on gas_cluster_link and temp_link.
    for lname in ("gas_cluster_link", "temp_link"):
        link_el = root.find(f"link[@name='{lname}']")
        assert link_el is not None, f"{lname} missing from URDF"
        assert link_el.findall("collision") == [], f"{lname} must not have collision geometry"
