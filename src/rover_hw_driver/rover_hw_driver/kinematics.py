"""Differential-drive tracked kinematics, velocity clamping, acceleration ramping, and timeout gating."""

from __future__ import annotations

from dataclasses import dataclass
import math


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def ramp_value(current: float, target: float, max_rate_up: float, max_rate_down: float, dt_s: float) -> float:
    """Slew-rate limit `current` toward `target` with separate accel (away from 0) and decel (toward 0) limits."""
    if dt_s <= 0.0:
        return current
    same_sign = (current * target >= 0.0)
    accelerating = same_sign and (abs(target) > abs(current))
    rate = max(1e-6, max_rate_up if accelerating else max_rate_down)
    max_step = rate * dt_s
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


@dataclass
class DiffDriveParams:
    """Physical and effective tracked kinematics parameters."""

    wheel_radius_m: float = 0.063
    effective_track_separation_m: float = 0.564
    counts_per_wheel_rev: float = 1440.0
    max_linear_vel_mps: float = 0.30
    min_linear_vel_mps: float = -0.15
    max_angular_vel_radps: float = 0.60
    max_linear_accel_mps2: float = 0.50
    max_linear_decel_mps2: float = 1.00
    max_angular_accel_radps2: float = 1.20
    max_angular_decel_radps2: float = 2.00
    cmd_timeout_s: float = 0.50
    left_sign: int = 1
    right_sign: int = 1

    @property
    def wheel_circumference_m(self) -> float:
        return 2.0 * math.pi * self.wheel_radius_m

    @property
    def ticks_per_meter(self) -> float:
        return self.counts_per_wheel_rev / max(self.wheel_circumference_m, 1e-9)

    @property
    def meters_per_tick(self) -> float:
        return self.wheel_circumference_m / max(self.counts_per_wheel_rev, 1e-9)


class CommandShaper:
    """Applies clamp, 0.5 s command timeout, arm/estop gate, and acceleration ramp to /cmd_vel_nav."""

    def __init__(self, params: DiffDriveParams) -> None:
        self.params = params
        self._target_vx: float = 0.0
        self._target_wz: float = 0.0
        self._last_cmd_t: float | None = None
        self._current_vx: float = 0.0
        self._current_wz: float = 0.0

    def reset_zero(self) -> None:
        self._target_vx = 0.0
        self._target_wz = 0.0
        self._current_vx = 0.0
        self._current_wz = 0.0

    def update_command(self, vx: float, wz: float, now_s: float) -> tuple[float, float]:
        """Store clamped velocity command and refresh command watchdog timestamp."""
        p = self.params
        if not (math.isfinite(vx) and math.isfinite(wz)):
            vx, wz = 0.0, 0.0
        self._target_vx = clamp(float(vx), p.min_linear_vel_mps, p.max_linear_vel_mps)
        self._target_wz = clamp(float(wz), -p.max_angular_vel_radps, p.max_angular_vel_radps)
        self._last_cmd_t = float(now_s)
        return self._target_vx, self._target_wz

    def is_timed_out(self, now_s: float) -> bool:
        if self._last_cmd_t is None:
            return True
        return (float(now_s) - self._last_cmd_t) > self.params.cmd_timeout_s

    def step(self, now_s: float, dt_s: float, *, armed: bool) -> tuple[float, float, float, float]:
        """Advance ramp by dt_s and return `(ramped_vx, ramped_wz, left_ticks_s, right_ticks_s)`."""
        if not armed:
            self.reset_zero()
            return 0.0, 0.0, 0.0, 0.0

        p = self.params
        if self.is_timed_out(now_s):
            tgt_v, tgt_w = 0.0, 0.0
        else:
            tgt_v, tgt_w = self._target_vx, self._target_wz

        self._current_vx = ramp_value(
            self._current_vx, tgt_v, p.max_linear_accel_mps2, p.max_linear_decel_mps2, dt_s
        )
        self._current_wz = ramp_value(
            self._current_wz, tgt_w, p.max_angular_accel_radps2, p.max_angular_decel_radps2, dt_s
        )
        left_ticks_s, right_ticks_s = twist_to_wheel_ticks(self._current_vx, self._current_wz, p)
        return self._current_vx, self._current_wz, left_ticks_s, right_ticks_s


def twist_to_wheel_ticks(vx_mps: float, wz_radps: float, params: DiffDriveParams) -> tuple[float, float]:
    """Convert body twist (vx [m/s], wz [rad/s]) to (left_ticks_s, right_ticks_s)."""
    half_b = 0.5 * params.effective_track_separation_m
    v_left = vx_mps - wz_radps * half_b
    v_right = vx_mps + wz_radps * half_b
    tpm = params.ticks_per_meter
    return (
        params.left_sign * v_left * tpm,
        params.right_sign * v_right * tpm,
    )


def wheel_ticks_to_twist(left_ticks_s: float, right_ticks_s: float, params: DiffDriveParams) -> tuple[float, float]:
    """Convert measured (left_ticks_s, right_ticks_s) back to body twist (vx [m/s], wz [rad/s])."""
    mpt = params.meters_per_tick
    v_left = (params.left_sign * left_ticks_s) * mpt
    v_right = (params.right_sign * right_ticks_s) * mpt
    vx = 0.5 * (v_left + v_right)
    wz = (v_right - v_left) / max(params.effective_track_separation_m, 1e-9)
    return vx, wz


@dataclass
class WheelOdometryIntegrator:
    """Integrates encoder tick deltas into 2D pose (x, y, yaw) without publishing TF."""

    params: DiffDriveParams
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    _prev_left: int | None = None
    _prev_right: int | None = None

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._prev_left = None
        self._prev_right = None

    def update_counts(self, enc_left: int, enc_right: int) -> tuple[float, float, float]:
        """Update integrated pose from cumulative 32-bit signed encoder counts."""
        if self._prev_left is None or self._prev_right is None:
            self._prev_left = int(enc_left)
            self._prev_right = int(enc_right)
            return self.x, self.y, self.yaw

        dl_ticks = self.params.left_sign * _s32_delta(int(enc_left), self._prev_left)
        dr_ticks = self.params.right_sign * _s32_delta(int(enc_right), self._prev_right)
        self._prev_left = int(enc_left)
        self._prev_right = int(enc_right)

        mpt = self.params.meters_per_tick
        ds_l = dl_ticks * mpt
        ds_r = dr_ticks * mpt
        ds = 0.5 * (ds_l + ds_r)
        dyaw = (ds_r - ds_l) / max(self.params.effective_track_separation_m, 1e-9)

        mid_yaw = self.yaw + 0.5 * dyaw
        self.x += ds * math.cos(mid_yaw)
        self.y += ds * math.sin(mid_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        return self.x, self.y, self.yaw


def _s32_delta(curr: int, prev: int) -> int:
    """Compute signed 32-bit wraparound-safe delta."""
    diff = (curr - prev) & 0xFFFFFFFF
    if diff & 0x80000000:
        diff -= 0x100000000
    return diff
