"""Startup 3-second stationary gyro-bias estimator and runtime zero-velocity stationary detector."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GyroBiasResult:
    """Completed gyro bias estimate in rad/s."""

    ready: bool
    bias_x: float
    bias_y: float
    bias_z: float
    samples: int
    disturbed_resets: int


class StartupGyroBiasEstimator:
    """Collects stationary gyro samples for `duration_s` (3.0 s default) at startup.

    If wheel motion or large rotational disturbance occurs before completion, the accumulation
    window resets automatically. Motors must remain disarmed until `ready` is True.
    """

    def __init__(
        self,
        duration_s: float = 3.0,
        min_samples: int = 50,
        max_raw_gyro_radps: float = 0.12,
        max_wheel_vel_mps: float = 0.005,
        max_gyro_span_radps: float = 0.05,
    ) -> None:
        self.duration_s = max(0.5, float(duration_s))
        self.min_samples = max(5, int(min_samples))
        self.max_raw_gyro_radps = float(max_raw_gyro_radps)
        self.max_wheel_vel_mps = float(max_wheel_vel_mps)
        self.max_gyro_span_radps = float(max_gyro_span_radps)

        self._ready = False
        self._bias = (0.0, 0.0, 0.0)
        self._window_start_s: float | None = None
        self._sum_x = 0.0
        self._sum_y = 0.0
        self._sum_z = 0.0
        self._min_z = float("inf")
        self._max_z = float("-inf")
        self._count = 0
        self._disturbed_resets = 0

    def reset(self) -> None:
        self._ready = False
        self._bias = (0.0, 0.0, 0.0)
        self._reset_window()
        self._disturbed_resets = 0

    def _reset_window(self) -> None:
        self._window_start_s = None
        self._sum_x = 0.0
        self._sum_y = 0.0
        self._sum_z = 0.0
        self._min_z = float("inf")
        self._max_z = float("-inf")
        self._count = 0

    @property
    def ready(self) -> bool:
        return self._ready

    @property
    def bias(self) -> tuple[float, float, float]:
        return self._bias

    @property
    def disturbed_resets(self) -> int:
        return self._disturbed_resets

    def result(self) -> GyroBiasResult:
        return GyroBiasResult(
            ready=self._ready,
            bias_x=self._bias[0],
            bias_y=self._bias[1],
            bias_z=self._bias[2],
            samples=self._count,
            disturbed_resets=self._disturbed_resets,
        )

    def add_sample(
        self,
        now_s: float,
        gx: float,
        gy: float,
        gz: float,
        wheel_vx_mps: float = 0.0,
    ) -> bool:
        """Feed one IMU sample. Returns True at the exact sample that completes calibration."""
        if self._ready:
            return False

        g_norm = math.sqrt(gx * gx + gy * gy + gz * gz)
        if abs(wheel_vx_mps) > self.max_wheel_vel_mps or g_norm > self.max_raw_gyro_radps:
            if self._count > 0:
                self._disturbed_resets += 1
            self._reset_window()
            return False

        if self._window_start_s is None:
            self._window_start_s = float(now_s)

        self._sum_x += float(gx)
        self._sum_y += float(gy)
        self._sum_z += float(gz)
        self._min_z = min(self._min_z, float(gz))
        self._max_z = max(self._max_z, float(gz))
        self._count += 1

        if (self._max_z - self._min_z) > self.max_gyro_span_radps:
            self._disturbed_resets += 1
            self._reset_window()
            return False

        elapsed = float(now_s) - self._window_start_s
        if elapsed >= self.duration_s and self._count >= self.min_samples:
            inv_n = 1.0 / self._count
            self._bias = (self._sum_x * inv_n, self._sum_y * inv_n, self._sum_z * inv_n)
            self._ready = True
            return True

        return False

    def correct(self, gx: float, gy: float, gz: float) -> tuple[float, float, float]:
        """Subtract estimated gyro bias (returns raw values before calibration finishes)."""
        if not self._ready:
            return float(gx), float(gy), float(gz)
        return (
            float(gx) - self._bias[0],
            float(gy) - self._bias[1],
            float(gz) - self._bias[2],
        )


class StationaryDetector:
    """Detects when the rover is genuinely at rest so a zero-velocity measurement can clamp EKF drift."""

    def __init__(
        self,
        window_s: float = 0.25,
        wheel_vel_eps_mps: float = 0.005,
        cmd_vel_eps: float = 0.002,
        gyro_eps_radps: float = 0.015,
    ) -> None:
        self.window_s = max(0.05, float(window_s))
        self.wheel_vel_eps_mps = float(wheel_vel_eps_mps)
        self.cmd_vel_eps = float(cmd_vel_eps)
        self.gyro_eps_radps = float(gyro_eps_radps)
        self._quiet_since_s: float | None = None
        self._recent_gz: deque[float] = deque(maxlen=25)

    def update(
        self,
        now_s: float,
        *,
        wheel_vx_mps: float,
        wheel_wz_radps: float,
        cmd_vx_mps: float,
        cmd_wz_radps: float,
        corr_gx_radps: float,
        corr_gy_radps: float,
        corr_gz_radps: float,
        bias_ready: bool,
    ) -> bool:
        """Return True when all motion indicators have stayed below threshold for `window_s`."""
        if not bias_ready:
            self._quiet_since_s = None
            return False

        g_mag = math.sqrt(
            corr_gx_radps * corr_gx_radps + corr_gy_radps * corr_gy_radps + corr_gz_radps * corr_gz_radps
        )
        quiet = (
            abs(wheel_vx_mps) <= self.wheel_vel_eps_mps
            and abs(wheel_wz_radps * 0.25) <= self.wheel_vel_eps_mps
            and abs(cmd_vx_mps) <= self.cmd_vel_eps
            and abs(cmd_wz_radps) <= self.cmd_vel_eps
            and g_mag <= self.gyro_eps_radps
        )
        if not quiet:
            self._quiet_since_s = None
            self._recent_gz.clear()
            return False

        self._recent_gz.append(corr_gz_radps)
        if self._quiet_since_s is None:
            self._quiet_since_s = float(now_s)
            return False

        return (float(now_s) - self._quiet_since_s) >= self.window_s
