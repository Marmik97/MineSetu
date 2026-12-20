"""Binary UART protocol v1 between Raspberry Pi 5 and ESP32-S3 microcontrollers.

Wire frame layout (all multi-byte integers and IEEE-754 floats are little-endian):
    [0xAA, 0x55, len, type, seq, payload[0..len-1], crc_lo, crc_hi]

CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000)
is computed over [len, type, seq, payload[0..len-1]].
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
from typing import Any, Sequence

PROTO_VERSION = 1

SYNC0 = 0xAA
SYNC1 = 0x55
MAX_PAYLOAD_LEN = 64
HEADER_LEN = 5
CRC_LEN = 2

# Node identifiers
NODE_PI = 0x00
NODE_BOARD_A_MOTION = 0x01
NODE_BOARD_B_SENSE = 0x02

# Message type identifiers
MSG_HEARTBEAT = 0x01
MSG_CMD = 0x10
MSG_STATE = 0x11
MSG_SENSORS = 0x20
MSG_CONFIG = 0x30
MSG_ARM_ESTOP = 0x40
MSG_FAULT = 0x50

# ARM / ESTOP actions
ACTION_DISARM = 0x00
ACTION_ARM = 0x01
ACTION_ESTOP = 0xFF

# STATE flags bitmask
STATE_FLAG_ARMED = 1 << 0
STATE_FLAG_ESTOP_LATCHED = 1 << 1
STATE_FLAG_WATCHDOG_TIMEOUT = 1 << 2
STATE_FLAG_IMU_OK = 1 << 3
STATE_FLAG_FAULT_ACTIVE = 1 << 4
STATE_FLAG_MOVING = 1 << 5

# SENSORS error flags bitmask
SENS_ERR_ADC_MQ4 = 1 << 0
SENS_ERR_ADC_MQ7 = 1 << 1
SENS_ERR_ADC_MQ136 = 1 << 2
SENS_ERR_ADC_AO03 = 1 << 3
SENS_ERR_MCP9808 = 1 << 4
SENS_ERR_TOF_CLIFF_L = 1 << 5
SENS_ERR_TOF_CLIFF_R = 1 << 6
SENS_ERR_TOF_FWD_L = 1 << 7
SENS_ERR_TOF_FWD_R = 1 << 8
SENS_ERR_I2C_BUS = 1 << 9

# VL53L1X range status codes
TOF_STATUS_VALID = 0
TOF_STATUS_SIGMA_FAIL = 1
TOF_STATUS_SIGNAL_FAIL = 2
TOF_STATUS_OUT_OF_BOUNDS = 4
TOF_STATUS_WRAP_AROUND = 7
TOF_STATUS_TIMEOUT = 0xFE
TOF_STATUS_I2C_ERROR = 0xFF

# FAULT severity and fault code bitmask
FAULT_SEV_WARN = 1
FAULT_SEV_ERROR = 2
FAULT_SEV_CRITICAL = 3

FAULT_CODE_NONE = 0x0000
FAULT_CODE_WATCHDOG = 0x0001
FAULT_CODE_ESTOP = 0x0002
FAULT_CODE_IMU_FAIL = 0x0004
FAULT_CODE_ENCODER_FAIL = 0x0008
FAULT_CODE_UNDERVOLT = 0x0010
FAULT_CODE_I2C_SENSOR = 0x0020
FAULT_CODE_CRC_BURST = 0x0040

TEMP_INVALID_CENTI_C = -32768
TOF_INVALID_MM = 0xFFFF

# Struct definitions (little-endian)
_ST_HEARTBEAT = struct.Struct("<BBII")          # 10 bytes
_ST_CMD = struct.Struct("<ff")                  # 8 bytes
_ST_STATE = struct.Struct("<Iii8fHH")           # 48 bytes
_ST_SENSORS = struct.Struct("<I4H4Hh4H4BH")     # 36 bytes
_ST_CONFIG = struct.Struct("<5fHBB")            # 24 bytes
_ST_ARM_ESTOP = struct.Struct("<BB")            # 2 bytes
_ST_FAULT = struct.Struct("<BBHHI")             # 10 bytes

EXPECTED_PAYLOAD_LEN: dict[int, int] = {
    MSG_HEARTBEAT: _ST_HEARTBEAT.size,
    MSG_CMD: _ST_CMD.size,
    MSG_STATE: _ST_STATE.size,
    MSG_SENSORS: _ST_SENSORS.size,
    MSG_CONFIG: _ST_CONFIG.size,
    MSG_ARM_ESTOP: _ST_ARM_ESTOP.size,
    MSG_FAULT: _ST_FAULT.size,
}


def crc16_ccitt_false(data: bytes | bytearray | memoryview) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= (byte & 0xFF) << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class RawFrame:
    """Decoded raw wire frame."""

    msg_type: int
    seq: int
    payload: bytes


def encode_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    """Wrap payload bytes in a version-1 framed packet with CRC-16."""
    plen = len(payload)
    if plen > MAX_PAYLOAD_LEN:
        raise ValueError(f"Payload length {plen} exceeds MAX_PAYLOAD_LEN={MAX_PAYLOAD_LEN}")
    body = bytes((plen & 0xFF, msg_type & 0xFF, seq & 0xFF)) + bytes(payload)
    crc = crc16_ccitt_false(body)
    return bytes((SYNC0, SYNC1)) + body + struct.pack("<H", crc)


class FrameParser:
    """Streaming byte-by-byte UART frame parser with resync and error counters."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok: int = 0
        self.crc_errors: int = 0
        self.length_errors: int = 0
        self.resync_bytes: int = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes | bytearray) -> list[RawFrame]:
        """Feed arbitrary byte chunk and return all valid decoded frames."""
        if not chunk:
            return []
        self._buf.extend(chunk)
        out: list[RawFrame] = []

        while len(self._buf) >= 2:
            if self._buf[0] != SYNC0:
                del self._buf[0]
                self.resync_bytes += 1
                continue
            if self._buf[1] != SYNC1:
                del self._buf[0]
                self.resync_bytes += 1
                continue

            if len(self._buf) < HEADER_LEN:
                break

            plen = self._buf[2]
            mtype = self._buf[3]
            expected_len = EXPECTED_PAYLOAD_LEN.get(mtype)
            if plen > MAX_PAYLOAD_LEN or (expected_len is not None and plen != expected_len):
                self.length_errors += 1
                # Drop sync byte and search for next 0xAA 0x55 header in stream
                del self._buf[0]
                continue

            total_len = HEADER_LEN + plen + CRC_LEN
            if len(self._buf) < total_len:
                break

            seq = self._buf[4]
            payload = bytes(self._buf[HEADER_LEN : HEADER_LEN + plen])
            rx_crc = struct.unpack_from("<H", self._buf, HEADER_LEN + plen)[0]
            calc_crc = crc16_ccitt_false(memoryview(self._buf)[2 : HEADER_LEN + plen])

            if rx_crc != calc_crc:
                self.crc_errors += 1
                del self._buf[0]
                continue

            del self._buf[:total_len]
            self.frames_ok += 1
            out.append(RawFrame(msg_type=mtype, seq=seq, payload=payload))

        return out


@dataclass(frozen=True)
class HeartbeatMsg:
    version: int
    node_id: int
    sender_micros: int
    echo_micros: int

    def pack(self) -> bytes:
        return _ST_HEARTBEAT.pack(
            self.version & 0xFF,
            self.node_id & 0xFF,
            self.sender_micros & 0xFFFFFFFF,
            self.echo_micros & 0xFFFFFFFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> HeartbeatMsg:
        ver, nid, s_us, e_us = _ST_HEARTBEAT.unpack(payload)
        return cls(version=ver, node_id=nid, sender_micros=s_us, echo_micros=e_us)


@dataclass(frozen=True)
class CmdMsg:
    """Wheel velocity command in encoder counts/s (ticks/s)."""

    left_ticks_s: float
    right_ticks_s: float

    def pack(self) -> bytes:
        if not (math.isfinite(self.left_ticks_s) and math.isfinite(self.right_ticks_s)):
            raise ValueError("CMD wheel targets must be finite floats")
        return _ST_CMD.pack(float(self.left_ticks_s), float(self.right_ticks_s))

    @classmethod
    def unpack(cls, payload: bytes) -> CmdMsg:
        vl, vr = _ST_CMD.unpack(payload)
        return cls(left_ticks_s=float(vl), right_ticks_s=float(vr))


@dataclass(frozen=True)
class StateMsg:
    """Board A motion state telemetry (50 Hz)."""

    mcu_micros: int
    enc_left: int
    enc_right: int
    vel_left_ticks_s: float
    vel_right_ticks_s: float
    gyro_x_rad_s: float
    gyro_y_rad_s: float
    gyro_z_rad_s: float
    accel_x_mps2: float
    accel_y_mps2: float
    accel_z_mps2: float
    flags: int
    battery_mv: int

    @property
    def battery_v(self) -> float:
        return self.battery_mv * 0.001

    def pack(self) -> bytes:
        return _ST_STATE.pack(
            self.mcu_micros & 0xFFFFFFFF,
            int(self.enc_left),
            int(self.enc_right),
            float(self.vel_left_ticks_s),
            float(self.vel_right_ticks_s),
            float(self.gyro_x_rad_s),
            float(self.gyro_y_rad_s),
            float(self.gyro_z_rad_s),
            float(self.accel_x_mps2),
            float(self.accel_y_mps2),
            float(self.accel_z_mps2),
            self.flags & 0xFFFF,
            self.battery_mv & 0xFFFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> StateMsg:
        vals = _ST_STATE.unpack(payload)
        return cls(
            mcu_micros=vals[0],
            enc_left=vals[1],
            enc_right=vals[2],
            vel_left_ticks_s=float(vals[3]),
            vel_right_ticks_s=float(vals[4]),
            gyro_x_rad_s=float(vals[5]),
            gyro_y_rad_s=float(vals[6]),
            gyro_z_rad_s=float(vals[7]),
            accel_x_mps2=float(vals[8]),
            accel_y_mps2=float(vals[9]),
            accel_z_mps2=float(vals[10]),
            flags=vals[11],
            battery_mv=vals[12],
        )


@dataclass(frozen=True)
class SensorsMsg:
    """Board B gas, temperature, and 4x VL53L1X ToF telemetry (20 Hz).

    Gas ADC channel order: [0=MQ-4, 1=MQ-7, 2=MQ-136, 3=AO-03].
    ToF channel order: [0=cliff_left, 1=cliff_right, 2=fwd_left, 3=fwd_right].
    """

    mcu_micros: int
    adc_raw: tuple[int, int, int, int]
    adc_mv: tuple[int, int, int, int]
    temp_centi_c: int
    tof_range_mm: tuple[int, int, int, int]
    tof_status: tuple[int, int, int, int]
    sensor_flags: int

    @property
    def temp_c(self) -> float:
        if self.temp_centi_c == TEMP_INVALID_CENTI_C:
            return float("nan")
        return self.temp_centi_c * 0.01

    def pack(self) -> bytes:
        if len(self.adc_raw) != 4 or len(self.adc_mv) != 4 or len(self.tof_range_mm) != 4 or len(self.tof_status) != 4:
            raise ValueError("SensorsMsg requires 4 gas channels and 4 ToF channels")
        return _ST_SENSORS.pack(
            self.mcu_micros & 0xFFFFFFFF,
            *(int(x) & 0xFFFF for x in self.adc_raw),
            *(int(x) & 0xFFFF for x in self.adc_mv),
            int(self.temp_centi_c),
            *(int(x) & 0xFFFF for x in self.tof_range_mm),
            *(int(x) & 0xFF for x in self.tof_status),
            self.sensor_flags & 0xFFFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> SensorsMsg:
        v = _ST_SENSORS.unpack(payload)
        return cls(
            mcu_micros=v[0],
            adc_raw=(v[1], v[2], v[3], v[4]),
            adc_mv=(v[5], v[6], v[7], v[8]),
            temp_centi_c=v[9],
            tof_range_mm=(v[10], v[11], v[12], v[13]),
            tof_status=(v[14], v[15], v[16], v[17]),
            sensor_flags=v[18],
        )


@dataclass(frozen=True)
class ConfigMsg:
    """Board A closed-loop PI + feedforward + watchdog configuration."""

    kp: float
    ki: float
    kf: float
    max_accel_ticks_s2: float
    deadband_pwm: float
    watchdog_timeout_ms: int
    enable_closed_loop: bool
    reserved: int = 0

    def pack(self) -> bytes:
        return _ST_CONFIG.pack(
            float(self.kp),
            float(self.ki),
            float(self.kf),
            float(self.max_accel_ticks_s2),
            float(self.deadband_pwm),
            int(self.watchdog_timeout_ms) & 0xFFFF,
            1 if self.enable_closed_loop else 0,
            int(self.reserved) & 0xFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> ConfigMsg:
        v = _ST_CONFIG.unpack(payload)
        return cls(
            kp=float(v[0]),
            ki=float(v[1]),
            kf=float(v[2]),
            max_accel_ticks_s2=float(v[3]),
            deadband_pwm=float(v[4]),
            watchdog_timeout_ms=int(v[5]),
            enable_closed_loop=bool(v[6]),
            reserved=int(v[7]),
        )


@dataclass(frozen=True)
class ArmEstopMsg:
    """Arm, disarm, or latch software e-stop on Board A."""

    action: int
    clear_latched: bool = False

    def pack(self) -> bytes:
        return _ST_ARM_ESTOP.pack(self.action & 0xFF, 1 if self.clear_latched else 0)

    @classmethod
    def unpack(cls, payload: bytes) -> ArmEstopMsg:
        act, clr = _ST_ARM_ESTOP.unpack(payload)
        return cls(action=act, clear_latched=bool(clr))


@dataclass(frozen=True)
class FaultMsg:
    """MCU fault report."""

    node_id: int
    severity: int
    fault_code: int
    detail: int
    mcu_micros: int

    def pack(self) -> bytes:
        return _ST_FAULT.pack(
            self.node_id & 0xFF,
            self.severity & 0xFF,
            self.fault_code & 0xFFFF,
            self.detail & 0xFFFF,
            self.mcu_micros & 0xFFFFFFFF,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> FaultMsg:
        nid, sev, code, det, us = _ST_FAULT.unpack(payload)
        return cls(node_id=nid, severity=sev, fault_code=code, detail=det, mcu_micros=us)


def decode_typed_message(frame: RawFrame) -> Any:
    """Dispatch a RawFrame into its typed message dataclass."""
    t = frame.msg_type
    if t == MSG_HEARTBEAT:
        return HeartbeatMsg.unpack(frame.payload)
    if t == MSG_CMD:
        return CmdMsg.unpack(frame.payload)
    if t == MSG_STATE:
        return StateMsg.unpack(frame.payload)
    if t == MSG_SENSORS:
        return SensorsMsg.unpack(frame.payload)
    if t == MSG_CONFIG:
        return ConfigMsg.unpack(frame.payload)
    if t == MSG_ARM_ESTOP:
        return ArmEstopMsg.unpack(frame.payload)
    if t == MSG_FAULT:
        return FaultMsg.unpack(frame.payload)
    raise ValueError(f"Unknown message type 0x{t:02X}")


def generate_golden_vectors() -> dict[str, Any]:
    """Generate deterministic golden test vectors shared by Python and C++ firmware tests."""
    hb = HeartbeatMsg(version=PROTO_VERSION, node_id=NODE_BOARD_A_MOTION, sender_micros=123456789, echo_micros=123455500)
    cmd = CmdMsg(left_ticks_s=725.5, right_ticks_s=-362.75)
    state = StateMsg(
        mcu_micros=987654321,
        enc_left=14400,
        enc_right=-7200,
        vel_left_ticks_s=720.0,
        vel_right_ticks_s=-360.0,
        gyro_x_rad_s=0.0125,
        gyro_y_rad_s=-0.005,
        gyro_z_rad_s=0.45,
        accel_x_mps2=0.12,
        accel_y_mps2=-0.04,
        accel_z_mps2=9.81,
        flags=STATE_FLAG_ARMED | STATE_FLAG_IMU_OK | STATE_FLAG_MOVING,
        battery_mv=12450,
    )
    sensors = SensorsMsg(
        mcu_micros=555666777,
        adc_raw=(745, 620, 810, 1480),
        adc_mv=(600, 500, 652, 1192),
        temp_centi_c=2375,
        tof_range_mm=(274, 278, 845, 1120),
        tof_status=(0, 0, 0, 0),
        sensor_flags=0,
    )
    cfg = ConfigMsg(
        kp=0.45,
        ki=1.20,
        kf=0.80,
        max_accel_ticks_s2=3600.0,
        deadband_pwm=0.06,
        watchdog_timeout_ms=250,
        enable_closed_loop=True,
        reserved=0,
    )
    arm = ArmEstopMsg(action=ACTION_ARM, clear_latched=True)
    estop = ArmEstopMsg(action=ACTION_ESTOP, clear_latched=False)
    fault = FaultMsg(
        node_id=NODE_BOARD_A_MOTION,
        severity=FAULT_SEV_CRITICAL,
        fault_code=FAULT_CODE_WATCHDOG,
        detail=250,
        mcu_micros=987904321,
    )

    cases: list[tuple[str, int, int, Any, dict[str, Any]]] = [
        (
            "heartbeat_board_a",
            MSG_HEARTBEAT,
            1,
            hb,
            {
                "version": hb.version,
                "node_id": hb.node_id,
                "sender_micros": hb.sender_micros,
                "echo_micros": hb.echo_micros,
            },
        ),
        (
            "cmd_turn_right",
            MSG_CMD,
            42,
            cmd,
            {
                "left_ticks_s": cmd.left_ticks_s,
                "right_ticks_s": cmd.right_ticks_s,
            },
        ),
        (
            "state_armed_moving",
            MSG_STATE,
            100,
            state,
            {
                "mcu_micros": state.mcu_micros,
                "enc_left": state.enc_left,
                "enc_right": state.enc_right,
                "vel_left_ticks_s": state.vel_left_ticks_s,
                "vel_right_ticks_s": state.vel_right_ticks_s,
                "gyro_x_rad_s": state.gyro_x_rad_s,
                "gyro_y_rad_s": state.gyro_y_rad_s,
                "gyro_z_rad_s": state.gyro_z_rad_s,
                "accel_x_mps2": state.accel_x_mps2,
                "accel_y_mps2": state.accel_y_mps2,
                "accel_z_mps2": state.accel_z_mps2,
                "flags": state.flags,
                "battery_mv": state.battery_mv,
            },
        ),
        (
            "sensors_nominal",
            MSG_SENSORS,
            17,
            sensors,
            {
                "mcu_micros": sensors.mcu_micros,
                "adc_raw": list(sensors.adc_raw),
                "adc_mv": list(sensors.adc_mv),
                "temp_centi_c": sensors.temp_centi_c,
                "tof_range_mm": list(sensors.tof_range_mm),
                "tof_status": list(sensors.tof_status),
                "sensor_flags": sensors.sensor_flags,
            },
        ),
        (
            "config_default_pi",
            MSG_CONFIG,
            3,
            cfg,
            {
                "kp": cfg.kp,
                "ki": cfg.ki,
                "kf": cfg.kf,
                "max_accel_ticks_s2": cfg.max_accel_ticks_s2,
                "deadband_pwm": cfg.deadband_pwm,
                "watchdog_timeout_ms": cfg.watchdog_timeout_ms,
                "enable_closed_loop": 1 if cfg.enable_closed_loop else 0,
                "reserved": cfg.reserved,
            },
        ),
        (
            "arm_clear_latch",
            MSG_ARM_ESTOP,
            8,
            arm,
            {
                "action": arm.action,
                "clear_latched": 1,
            },
        ),
        (
            "estop_trigger",
            MSG_ARM_ESTOP,
            9,
            estop,
            {
                "action": estop.action,
                "clear_latched": 0,
            },
        ),
        (
            "fault_watchdog",
            MSG_FAULT,
            255,
            fault,
            {
                "node_id": fault.node_id,
                "severity": fault.severity,
                "fault_code": fault.fault_code,
                "detail": fault.detail,
                "mcu_micros": fault.mcu_micros,
            },
        ),
    ]

    vectors: list[dict[str, Any]] = []
    for name, mtype, seq, msg_obj, fields in cases:
        payload = msg_obj.pack()
        wire = encode_frame(mtype, seq, payload)
        crc = struct.unpack_from("<H", wire, len(wire) - 2)[0]
        vectors.append(
            {
                "name": name,
                "msg_type": mtype,
                "seq": seq,
                "payload_len": len(payload),
                "crc16": crc,
                "payload_hex": payload.hex(),
                "frame_hex": wire.hex(),
                "fields": fields,
            }
        )

    # Bad frames for negative parser tests
    valid_cmd_wire = bytearray(encode_frame(MSG_CMD, 5, cmd.pack()))
    bad_crc_wire = bytearray(valid_cmd_wire)
    bad_crc_wire[-1] ^= 0xFF

    bad_len_wire = bytes([SYNC0, SYNC1, 99, MSG_CMD, 5]) + b"\x00" * 10
    bad_type_len_wire = encode_frame(MSG_CMD, 5, b"\x01\x02\x03")

    return {
        "protocol_version": PROTO_VERSION,
        "crc_algorithm": "CRC-16/CCITT-FALSE",
        "crc_check_123456789": crc16_ccitt_false(b"123456789"),
        "vectors": vectors,
        "invalid_frames": [
            {
                "name": "corrupted_crc_last_byte",
                "frame_hex": bytes(bad_crc_wire).hex(),
                "expected_error": "crc",
            },
            {
                "name": "oversized_payload_len",
                "frame_hex": bad_len_wire.hex(),
                "expected_error": "length",
            },
            {
                "name": "wrong_len_for_msg_cmd",
                "frame_hex": bad_type_len_wire.hex(),
                "expected_error": "length",
            },
        ],
    }
