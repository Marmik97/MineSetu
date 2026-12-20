"""MCU-to-Pi clock offset and link latency estimator using a sliding-window min-delay filter."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

_U32_MOD = 1 << 32
_U32_HALF = 1 << 31


@dataclass(frozen=True)
class ClockSyncSample:
    """Single heartbeat round-trip sample."""

    rtt_s: float
    offset_s: float
    rx_host_s: float


class MinDelayClockSync:
    """Estimates host_time_s = mcu_time_s + offset_s via minimum-RTT heartbeat filtering.

    Unwraps 32-bit `mcu_micros` wraparound (~71.58 minutes) into continuous seconds.
    """

    def __init__(self, window_size: int = 20, max_valid_rtt_s: float = 0.150) -> None:
        self._window_size = max(1, int(window_size))
        self._max_valid_rtt_s = float(max_valid_rtt_s)
        self._samples: deque[ClockSyncSample] = deque(maxlen=self._window_size)
        self._last_raw_u32: int | None = None
        self._wrap_epoch_us: int = 0
        self._offset_s: float | None = None
        self._min_rtt_s: float | None = None
        self._latest_rtt_s: float | None = None

    def reset(self) -> None:
        self._samples.clear()
        self._last_raw_u32 = None
        self._wrap_epoch_us = 0
        self._offset_s = None
        self._min_rtt_s = None
        self._latest_rtt_s = None

    def unwrap_mcu_micros(self, raw_u32: int) -> float:
        """Unwrap 32-bit unsigned microsecond timestamp into continuous seconds."""
        u = int(raw_u32) & 0xFFFFFFFF
        if self._last_raw_u32 is not None:
            diff = u - self._last_raw_u32
            if diff < -_U32_HALF:
                self._wrap_epoch_us += _U32_MOD
            elif diff > _U32_HALF and self._wrap_epoch_us >= _U32_MOD:
                self._wrap_epoch_us -= _U32_MOD
        self._last_raw_u32 = u
        return (self._wrap_epoch_us + u) * 1e-6

    def update_from_heartbeat(
        self,
        host_tx_s: float,
        host_rx_s: float,
        mcu_micros: int,
    ) -> bool:
        """Ingest a heartbeat exchange where MCU echoed a packet sent at host_tx_s."""
        rtt_s = float(host_rx_s) - float(host_tx_s)
        t_mcu_s = self.unwrap_mcu_micros(mcu_micros)
        if rtt_s < 0.0 or rtt_s > self._max_valid_rtt_s:
            # Fallback initialization if first packet has no valid echo yet
            if self._offset_s is None:
                self._offset_s = float(host_rx_s) - t_mcu_s
            return False

        midpoint_host_s = float(host_tx_s) + 0.5 * rtt_s
        offset_sample_s = midpoint_host_s - t_mcu_s
        self._samples.append(ClockSyncSample(rtt_s=rtt_s, offset_s=offset_sample_s, rx_host_s=float(host_rx_s)))
        best = min(self._samples, key=lambda s: s.rtt_s)
        self._offset_s = best.offset_s
        self._min_rtt_s = best.rtt_s
        self._latest_rtt_s = rtt_s
        return True

    def mcu_to_host_time_s(self, mcu_micros: int, fallback_host_rx_s: float) -> float:
        """Convert an MCU microsecond timestamp to host monotonic/epoch seconds."""
        t_mcu_s = self.unwrap_mcu_micros(mcu_micros)
        if self._offset_s is None:
            self._offset_s = float(fallback_host_rx_s) - t_mcu_s
        return t_mcu_s + self._offset_s

    @property
    def is_synced(self) -> bool:
        return len(self._samples) > 0

    @property
    def offset_s(self) -> float | None:
        return self._offset_s

    @property
    def min_rtt_ms(self) -> float | None:
        return None if self._min_rtt_s is None else self._min_rtt_s * 1000.0

    @property
    def one_way_latency_ms(self) -> float | None:
        return None if self._min_rtt_s is None else 0.5 * self._min_rtt_s * 1000.0

    @property
    def latest_rtt_ms(self) -> float | None:
        return None if self._latest_rtt_s is None else self._latest_rtt_s * 1000.0
