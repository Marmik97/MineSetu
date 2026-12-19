"""Pure-logic unit tests for cliff_detector and velocity_guard (no ROS required)."""

import math
from pathlib import Path
import sys

import pytest
import yaml

# Allow running directly without sourcing install/setup.bash
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rover_nav.cliff_logic import (
    CliffSensorMount,
    compute_stopping_distance,
    evaluate_cliff_sensor,
    expected_floor_hit_x,
    expected_floor_range,
    filter_cmd_vel,
    fuse_cliff_sensors,
    low_pass_pitch,
    pitch_from_accel,
)


WS_DIR = Path(__file__).resolve().parents[3]
CLIFF_CFG = yaml.safe_load((WS_DIR / "config" / "cliff_guard.yaml").read_text(encoding="utf-8"))

MOUNT_L = CliffSensorMount("left", 0.2981, 0.11, 0.22, 0.6981, math.radians(27.0))
MOUNT_R = CliffSensorMount("right", 0.2981, -0.11, 0.22, 0.6981, math.radians(27.0))
RANGE_MIN = 0.04
RANGE_MAX = 1.36
RANGE_MARGIN = float(CLIFF_CFG["cliff_detector"]["range_margin_m"])
BUMPER_X = float(CLIFF_CFG["cliff_detector"]["front_bumper_x_m"])


def test_flat_floor_hit_within_045_to_050m() -> None:
    hit_x = expected_floor_hit_x(MOUNT_L.mount_x_m, MOUNT_L.mount_z_m, MOUNT_L.tilt_rad, MOUNT_L.vfov_rad)
    assert 0.45 <= hit_x <= 0.50, f"Flat floor hit x={hit_x:.4f} m outside [0.45, 0.50] m"


def test_pitch_from_accel_sign_convention() -> None:
    g = 9.81
    assert abs(pitch_from_accel(0.0, 0.0, g)) < 1e-6
    # Climbing 15 deg ramp (nose up -> negative REP-103 pitch)
    ang = math.radians(15.0)
    p_up = pitch_from_accel(g * math.sin(ang), 0.0, g * math.cos(ang))
    assert math.isclose(p_up, -ang, abs_tol=1e-4)
    # Descending 15 deg ramp (nose down -> positive REP-103 pitch)
    p_dn = pitch_from_accel(-g * math.sin(ang), 0.0, g * math.cos(ang))
    assert math.isclose(p_dn, ang, abs_tol=1e-4)


def test_low_pass_pitch_converges() -> None:
    p = None
    for _ in range(30):
        p = low_pass_pitch(p, -0.25, 0.25)
    assert p is not None and math.isclose(p, -0.25, abs_tol=1e-3)


def test_flat_ground_and_rubble_no_cliff() -> None:
    r_flat = expected_floor_range(MOUNT_L.mount_z_m, MOUNT_L.tilt_rad, 0.0, MOUNT_L.vfov_rad)
    res_flat = evaluate_cliff_sensor(MOUNT_L, r_flat * 1.01, RANGE_MIN, RANGE_MAX, 0.0, RANGE_MARGIN, BUMPER_X)
    assert not res_flat.is_cliff
    # 0.06 m rubble is closer than floor -> shorter range -> no cliff
    r_rubble = (MOUNT_L.mount_z_m - 0.06) / math.sin(MOUNT_L.tilt_rad + 0.5 * MOUNT_L.vfov_rad)
    res_rubble = evaluate_cliff_sensor(MOUNT_L, r_rubble, RANGE_MIN, RANGE_MAX, 0.0, RANGE_MARGIN, BUMPER_X)
    assert not res_rubble.is_cliff


@pytest.mark.parametrize("angle_deg", [5.0, 10.0, 15.0, 20.0])
def test_ramps_up_and_down_no_false_cliff(angle_deg: float) -> None:
    ang = math.radians(angle_deg)
    eff_tilt = MOUNT_L.tilt_rad + 0.5 * MOUNT_L.vfov_rad
    r_body = MOUNT_L.mount_z_m / math.sin(eff_tilt)

    # 1. On ramp body going UP (imu_pitch = -ang)
    res_up = evaluate_cliff_sensor(MOUNT_L, r_body, RANGE_MIN, RANGE_MAX, -ang, RANGE_MARGIN, BUMPER_X)
    assert not res_up.is_cliff, f"False cliff on ramp_{int(angle_deg)} UP body"

    # 2. At top crest going UP (rover still pitched -ang, flat landing ahead)
    r_crest_up = (MOUNT_L.mount_z_m * math.cos(ang)) / math.sin(eff_tilt - ang)
    res_crest = evaluate_cliff_sensor(MOUNT_L, r_crest_up, RANGE_MIN, RANGE_MAX, -ang, RANGE_MARGIN, BUMPER_X)
    assert not res_crest.is_cliff, f"False cliff on ramp_{int(angle_deg)} UP crest"

    # 3. At top crest entering ramp going DOWN (rover still flat pitch=0, downward slope ahead)
    dx_down = MOUNT_L.mount_z_m / (math.tan(eff_tilt) - math.tan(ang))
    r_entry_down = dx_down / math.cos(eff_tilt)
    res_entry = evaluate_cliff_sensor(MOUNT_L, r_entry_down, RANGE_MIN, RANGE_MAX, 0.0, RANGE_MARGIN, BUMPER_X)
    assert not res_entry.is_cliff, f"False cliff on ramp_{int(angle_deg)} DOWN entry (r={r_entry_down:.3f})"

    # 4. On ramp body going DOWN (imu_pitch = +ang)
    res_dn = evaluate_cliff_sensor(MOUNT_L, r_body, RANGE_MIN, RANGE_MAX, +ang, RANGE_MARGIN, BUMPER_X)
    assert not res_dn.is_cliff, f"False cliff on ramp_{int(angle_deg)} DOWN body"


def test_pit_and_no_return_flag_cliff() -> None:
    # 0.60 m pit -> slant range ~1.08 m
    res_pit = evaluate_cliff_sensor(MOUNT_L, 1.05, RANGE_MIN, RANGE_MAX, 0.0, RANGE_MARGIN, BUMPER_X)
    assert res_pit.is_cliff
    assert 0.15 <= res_pit.distance_from_bumper_m <= 0.25

    # No return (inf) -> cliff
    res_inf = evaluate_cliff_sensor(MOUNT_R, float("inf"), RANGE_MIN, RANGE_MAX, 0.0, RANGE_MARGIN, BUMPER_X)
    assert res_inf.is_cliff

    fused = fuse_cliff_sensors([res_pit, res_inf])
    assert fused.cliff_detected
    assert fused.min_distance_m == pytest.approx(res_pit.distance_from_bumper_m)
    assert len(fused.cliff_points_xy) >= 2


def test_velocity_guard_stopping_distance_and_filtering() -> None:
    vc = CLIFF_CFG["velocity_guard"]
    lat = float(vc["latency_s"])
    ab = float(vc["a_brake_mps2"])
    m = float(vc["margin_m"])

    # Exact formula check: d_stop = v*0.2 + v^2/(2*0.5) + 0.2
    assert compute_stopping_distance(0.15, lat, ab, m) == pytest.approx(0.2525, abs=1e-6)
    assert compute_stopping_distance(0.30, lat, ab, m) == pytest.approx(0.3500, abs=1e-6)

    # No cliff -> pass through forward
    vx, wz, blk = filter_cmd_vel(0.30, 0.20, False, float("inf"), 0.30, lat, ab, m)
    assert (vx, wz, blk) == (0.30, 0.20, False)

    # Cliff within d_stop -> block forward, allow rotate-in-place wz
    vx, wz, blk = filter_cmd_vel(0.30, 0.40, True, 0.19, 0.30, lat, ab, m)
    assert vx == 0.0 and wz == 0.40 and blk is True

    # Cliff within d_stop -> allow reverse
    vx, wz, blk = filter_cmd_vel(-0.15, 0.10, True, 0.19, 0.0, lat, ab, m)
    assert vx == -0.15 and wz == 0.10 and blk is False

    # Cliff far beyond d_stop -> allow forward
    vx, wz, blk = filter_cmd_vel(0.15, 0.0, True, 0.80, 0.15, lat, ab, m)
    assert vx == 0.15 and wz == 0.0 and blk is False
