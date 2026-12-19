"""Pure-logic core for cliff detection and independent velocity guard (no ROS imports).

Coordinate convention (ROS REP-103 base_link):
- +x forward, +y left, +z up.
- Pitch is right-handed rotation about +y:
  +pitch = nose DOWN, -pitch = nose UP.
- Downward ToF mount tilt_rad > 0 pitches the sensor beam downward below +x.
"""

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class CliffSensorMount:
    """Static mounting geometry of one downward-tilted ToF sensor in base_link."""

    name: str
    mount_x_m: float
    mount_y_m: float
    mount_z_m: float
    tilt_rad: float
    vfov_rad: float = 0.0


@dataclass(frozen=True)
class CliffSensorResult:
    """Single-sensor cliff evaluation result."""

    name: str
    is_cliff: bool
    expected_range_m: float
    measured_range_m: float
    hit_x_m: float
    hit_y_m: float
    distance_from_bumper_m: float


@dataclass(frozen=True)
class CliffFusionResult:
    """Fused multi-sensor cliff decision."""

    cliff_detected: bool
    min_distance_m: float
    cliff_points_xy: tuple[tuple[float, float], ...]
    per_sensor: tuple[CliffSensorResult, ...]


def pitch_from_accel(ax: float, ay: float, az: float, max_pitch_rad: float = 0.5236) -> float:
    """Estimate REP-103 body pitch [rad] from 3-axis accelerometer specific force.

    At rest on flat ground: ax=0, ay=0, az=+g -> pitch = 0.
    Nose UP (climbing ramp of angle alpha > 0): ax = +g*sin(alpha), az = +g*cos(alpha) -> pitch = -alpha.
    Nose DOWN (descending ramp of angle alpha > 0): ax = -g*sin(alpha), az = +g*cos(alpha) -> pitch = +alpha.
    """
    denom = math.hypot(ay, az)
    if denom < 1e-6 and abs(ax) < 1e-6:
        return 0.0
    if az < 0.0:
        denom = -denom
    pitch = math.atan2(-ax, denom)
    return max(-max_pitch_rad, min(max_pitch_rad, pitch))


def low_pass_pitch(prev_pitch_rad: float | None, raw_pitch_rad: float, alpha: float) -> float:
    """First-order exponential low-pass filter for pitch."""
    if prev_pitch_rad is None:
        return raw_pitch_rad
    a = max(0.0, min(1.0, alpha))
    return (1.0 - a) * prev_pitch_rad + a * raw_pitch_rad


def effective_depression_rad(tilt_rad: float, vfov_rad: float, use_cone_bottom_ray: bool = True) -> float:
    """Effective downward ray angle in base_link for min-in-cone ToF output."""
    eff = tilt_rad + (0.5 * vfov_rad if use_cone_bottom_ray else 0.0)
    return max(0.05, min(math.pi / 2.0 - 1e-3, eff))


def expected_floor_range(
    mount_z_m: float,
    tilt_rad: float,
    imu_pitch_rad: float,
    vfov_rad: float = 0.0,
    use_cone_bottom_ray: bool = True,
) -> float:
    """Expected ToF slant range [m] to the floor given mount height, tilt, cone VFOV, and IMU pitch.

    On flat ground or on the body of a uniform ramp, the floor is parallel to base_link so
    r_body = mount_z / sin(eff_tilt).
    When pitched nose-up (imu_pitch_rad < 0) approaching a ramp crest transitioning to horizontal,
    the world-frame depression angle shrinks to (eff_tilt + imu_pitch_rad), extending the expected
    range to r_world = (mount_z * cos(imu_pitch_rad)) / sin(eff_tilt + imu_pitch_rad).
    Returning max(r_body, r_world) prevents false cliffs on both ramp bodies and crests while
    keeping full sensitivity to sudden drop-offs on flat ground or slopes.
    """
    eff_tilt = effective_depression_rad(tilt_rad, vfov_rad, use_cone_bottom_ray)
    r_body = mount_z_m / math.sin(eff_tilt)

    world_angle = eff_tilt + imu_pitch_rad
    if imu_pitch_rad < 0.0 and world_angle > 0.15:
        r_world = (mount_z_m * math.cos(imu_pitch_rad)) / math.sin(world_angle)
        return max(r_body, r_world)
    return r_body


def expected_floor_hit_x(
    mount_x_m: float,
    mount_z_m: float,
    tilt_rad: float,
    vfov_rad: float = 0.0,
    use_cone_bottom_ray: bool = True,
) -> float:
    """Nominal floor-hit x position [m] in base_link on flat ground."""
    eff_tilt = effective_depression_rad(tilt_rad, vfov_rad, use_cone_bottom_ray)
    return mount_x_m + mount_z_m / math.tan(eff_tilt)


def evaluate_cliff_sensor(
    mount: CliffSensorMount,
    measured_range_m: float,
    range_min_m: float,
    range_max_m: float,
    imu_pitch_rad: float,
    range_margin_m: float,
    front_bumper_x_m: float,
    use_cone_bottom_ray: bool = True,
) -> CliffSensorResult:
    """Evaluate a single downward ToF reading against pitch-compensated expected floor range."""
    exp_r = expected_floor_range(
        mount_z_m=mount.mount_z_m,
        tilt_rad=mount.tilt_rad,
        imu_pitch_rad=imu_pitch_rad,
        vfov_rad=mount.vfov_rad,
        use_cone_bottom_ray=use_cone_bottom_ray,
   )
    hit_x = expected_floor_hit_x(
        mount_x_m=mount.mount_x_m,
        mount_z_m=mount.mount_z_m,
        tilt_rad=mount.tilt_rad,
        vfov_rad=mount.vfov_rad,
        use_cone_bottom_ray=use_cone_bottom_ray,
   )
    dist_bumper = max(0.0, hit_x - front_bumper_x_m)

    # Too close (-inf or < range_min_m) is NOT a cliff; +inf/nan/>=range_max_m or > exp_r + margin => cliff
    if measured_range_m == float("-inf") or (math.isfinite(measured_range_m) and measured_range_m < range_min_m):
        is_cliff = False
    else:
        no_return = math.isnan(measured_range_m) or (measured_range_m == float("inf")) or (measured_range_m >= range_max_m - 1e-4)
        too_far = math.isfinite(measured_range_m) and (measured_range_m > exp_r + range_margin_m)
        is_cliff = no_return or too_far

    return CliffSensorResult(
        name=mount.name,
        is_cliff=is_cliff,
        expected_range_m=exp_r,
        measured_range_m=measured_range_m,
        hit_x_m=hit_x,
        hit_y_m=mount.mount_y_m,
        distance_from_bumper_m=dist_bumper,
   )


def fuse_cliff_sensors(
    results: Sequence[CliffSensorResult],
    cloud_half_width_y_m: float = 0.08,
    cloud_depth_x_m: float = 0.10,
    cloud_step_m: float = 0.04,
) -> CliffFusionResult:
    """Fuse per-sensor cliff decisions into overall cliff flag, min distance, and lethal floor points."""
    triggered = [r for r in results if r.is_cliff]
    if not triggered:
        return CliffFusionResult(
            cliff_detected=False,
            min_distance_m=float("inf"),
            cliff_points_xy=(),
            per_sensor=tuple(results),
       )

    min_dist = min(r.distance_from_bumper_m for r in triggered)
    pts: list[tuple[float, float]] = []
    step = max(0.01, cloud_step_m)
    nx = max(1, int(round(cloud_depth_x_m / step)) + 1)
    ny = max(1, int(round((2.0 * cloud_half_width_y_m) / step)) + 1)

    for r in triggered:
        for ix in range(nx):
            px = r.hit_x_m + ix * step
            for iy in range(ny):
                py = (r.hit_y_m - cloud_half_width_y_m) + iy * step
                pts.append((px, py))

    return CliffFusionResult(
        cliff_detected=True,
        min_distance_m=min_dist,
        cliff_points_xy=tuple(pts),
        per_sensor=tuple(results),
   )


def compute_stopping_distance(
    v_mps: float,
    latency_s: float,
    a_brake_mps2: float,
    margin_m: float,
) -> float:
    """Compute conservative stopping distance d_stop = v*latency + v^2/(2*a_brake) + margin."""
    v = max(0.0, float(v_mps))
    a = max(1e-6, float(a_brake_mps2))
    return v * float(latency_s) + (v * v) / (2.0 * a) + float(margin_m)


def filter_cmd_vel(
    cmd_vx: float,
    cmd_wz: float,
    cliff_detected: bool,
    cliff_distance_m: float,
    current_v_mps: float,
    latency_s: float,
    a_brake_mps2: float,
    margin_m: float,
    forward_eps_mps: float = 1e-4,
) -> tuple[float, float, bool]:
    """Independent velocity guard filter.

    If a cliff is detected within d_stop(max(cmd_vx, current_v_mps)), forces forward linear
    velocity to 0.0 while allowing reverse (cmd_vx <= 0) and rotate-in-place (cmd_wz).
    Returns (out_vx, out_wz, blocked).
    """
    if not cliff_detected:
        return float(cmd_vx), float(cmd_wz), False

    v_eff = max(0.0, float(cmd_vx), float(current_v_mps))
    d_stop = compute_stopping_distance(v_eff, latency_s, a_brake_mps2, margin_m)
    if math.isfinite(cliff_distance_m) and cliff_distance_m <= d_stop and cmd_vx > forward_eps_mps:
        return 0.0, float(cmd_wz), True
    return float(cmd_vx), float(cmd_wz), False
