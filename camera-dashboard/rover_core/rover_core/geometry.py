"""Small geometry helpers shared by the simulator and the dashboard."""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def range_at(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   angle: float, window_rad: float = math.radians(3),
                   range_min: float = 0.12, range_max: float = 12.0) -> Optional[float]:
    """Median valid range around `angle` (rad, sensor frame). None if no return."""
    if not ranges or angle_increment == 0:
        return None
    n = len(ranges)
    half = max(1, int(abs(window_rad / angle_increment)))
    centre = int(round(wrap(angle - angle_min) / angle_increment)) % n
    vals = []
    for k in range(centre - half, centre + half + 1):
        r = ranges[k % n]
        if r is not None and math.isfinite(r) and range_min <= r <= range_max:
            vals.append(r)
    if not vals:
        return None
    vals.sort()
    return vals[len(vals) // 2]


def project_detection(robot_x: float, robot_y: float, robot_yaw: float,
                      bearing_in_camera: float, range_m: float,
                      camera_yaw_offset: float = 0.0,
                      camera_xy_offset: Tuple[float, float] = (0.0, 0.0)) -> Tuple[float, float]:
    """World (map) xy of a wall point seen at `bearing_in_camera`, `range_m` away."""
    cx = robot_x + camera_xy_offset[0] * math.cos(robot_yaw) - camera_xy_offset[1] * math.sin(robot_yaw)
    cy = robot_y + camera_xy_offset[0] * math.sin(robot_yaw) + camera_xy_offset[1] * math.cos(robot_yaw)
    a = robot_yaw + camera_yaw_offset + bearing_in_camera
    return cx + range_m * math.cos(a), cy + range_m * math.sin(a)
