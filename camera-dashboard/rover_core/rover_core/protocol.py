"""Line protocol between the Raspberry Pi and the ESP32 base controller.

Every frame is one ASCII line:  <TYPE>,<field>,<field>...*<XX>\\n
where XX is the XOR of all bytes between the start of the line and '*',
written as two upper-case hex digits (same idea as NMEA).

Pi -> ESP32
    M,<left_mps>,<right_mps>          wheel speed set-points in m/s
    X                                 emergency stop (motors off until next M)
    P                                 ping (ESP32 answers with H)

ESP32 -> Pi
    E,<t_ms>,<ticks_left>,<ticks_right>          cumulative encoder ticks (~50 Hz)
    S,<t_ms>,<ch4_pct>,<co_ppm>,<o2_pct>,<pm25>,<pm10>,<temp_c>,<hum_pct>   (~2 Hz)
    I,<t_ms>,<heading_deg>                       magnetometer heading (HMC5883L)
    H,<t_ms>,<status_flags>                      heartbeat (~1 Hz)

Keep this file in sync with firmware/esp32_base/esp32_base.ino.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Union


def checksum(body: str) -> str:
    c = 0
    for ch in body.encode("ascii"):
        c ^= ch
    return f"{c:02X}"


def encode(*fields) -> bytes:
    body = ",".join(_fmt(f) for f in fields)
    return f"{body}*{checksum(body)}\n".encode("ascii")


def _fmt(v) -> str:
    if isinstance(v, float):
        return f"{v:.4f}"
    return str(v)


def encode_motor(left_mps: float, right_mps: float) -> bytes:
    return encode("M", float(left_mps), float(right_mps))


def encode_estop() -> bytes:
    return encode("X")


def encode_ping() -> bytes:
    return encode("P")


@dataclass
class EncoderFrame:
    t_ms: int
    ticks_left: int
    ticks_right: int


@dataclass
class SensorFrame:
    t_ms: int
    ch4_pct: float
    co_ppm: float
    o2_pct: float
    pm25: float
    pm10: float
    temp_c: float
    hum_pct: float

    def as_dict(self) -> dict:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


@dataclass
class HeadingFrame:
    t_ms: int
    heading_deg: float


@dataclass
class HeartbeatFrame:
    t_ms: int
    status: int
    flags: dict = field(default_factory=dict)


STATUS_BITS = {
    0: "estop_active",
    1: "motor_fault",
    2: "sensor_fault",
    3: "low_battery",
    4: "cmd_timeout",
}

Frame = Union[EncoderFrame, SensorFrame, HeadingFrame, HeartbeatFrame]


class ProtocolError(ValueError):
    pass


def decode(line: Union[str, bytes]) -> Frame:
    """Parse one line. Raises ProtocolError on any malformed or corrupt frame."""
    if isinstance(line, bytes):
        try:
            line = line.decode("ascii")
        except UnicodeDecodeError as e:
            raise ProtocolError("non-ascii") from e
    line = line.strip()
    if "*" not in line:
        raise ProtocolError("missing checksum")
    body, _, cs = line.rpartition("*")
    if checksum(body) != cs.upper():
        raise ProtocolError(f"bad checksum in {line!r}")
    parts = body.split(",")
    kind, args = parts[0], parts[1:]
    try:
        if kind == "E" and len(args) == 3:
            return EncoderFrame(int(args[0]), int(args[1]), int(args[2]))
        if kind == "S" and len(args) == 8:
            return SensorFrame(int(args[0]), *map(float, args[1:]))
        if kind == "I" and len(args) == 2:
            return HeadingFrame(int(args[0]), float(args[1]))
        if kind == "H" and len(args) == 2:
            st = int(args[1])
            return HeartbeatFrame(int(args[0]), st,
                                  {name: bool(st >> bit & 1) for bit, name in STATUS_BITS.items()})
    except ValueError as e:
        raise ProtocolError(f"bad field in {line!r}") from e
    raise ProtocolError(f"unknown frame {line!r}")


class LineBuffer:
    """Accumulates raw serial bytes and yields decoded frames; drops corrupt lines."""

    def __init__(self, max_len: int = 256):
        self._buf = b""
        self.max_len = max_len
        self.errors = 0

    def feed(self, data: bytes):
        self._buf += data
        out = []
        while b"\n" in self._buf:
            raw, self._buf = self._buf.split(b"\n", 1)
            if not raw.strip():
                continue
            try:
                out.append(decode(raw))
            except ProtocolError:
                self.errors += 1
        if len(self._buf) > self.max_len:  # garbage with no newline
            self._buf = b""
            self.errors += 1
        return out


@dataclass
class DiffDriveOdometry:
    """Integrates encoder ticks into a planar pose (x, y, yaw) in the odom frame."""

    wheel_radius: float
    wheel_base: float
    ticks_per_rev: int
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    _last: Optional[EncoderFrame] = None

    def update(self, f: EncoderFrame):
        import math
        if self._last is None or f.t_ms < self._last.t_ms:     # first frame, or the ESP32 restarted from 0
            self._last = f
            return
        dt = (f.t_ms - self._last.t_ms) / 1000.0
        m_per_tick = 2 * math.pi * self.wheel_radius / self.ticks_per_rev
        dl = (f.ticks_left - self._last.ticks_left) * m_per_tick
        dr = (f.ticks_right - self._last.ticks_right) * m_per_tick
        self._last = f
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.wheel_base
        # midpoint integration
        self.x += ds * math.cos(self.yaw + dth / 2)
        self.y += ds * math.sin(self.yaw + dth / 2)
        self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))
        if dt > 0:
            self.v, self.w = ds / dt, dth / dt


def twist_to_wheels(v: float, w: float, wheel_base: float, max_wheel_mps: float):
    """cmd_vel (m/s, rad/s) -> (left, right) m/s, scaled down together if saturated."""
    left = v - w * wheel_base / 2
    right = v + w * wheel_base / 2
    peak = max(abs(left), abs(right))
    if peak > max_wheel_mps > 0:
        s = max_wheel_mps / peak
        left, right = left * s, right * s
    return left, right
