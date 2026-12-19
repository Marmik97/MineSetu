#!/usr/bin/env python3
"""Terminal ANSI Gas & Exploration HUD for screen recordings (ROS 2, use_sim_time).

Subscribes ONLY to sensor-derived and mission-state topics (from src/rover_gas,
docs/GAS.md, and frontier_explorer_node):
  - /gas/flags            (std_msgs/msg/String, JSON)
  - /gas/temp             (sensor_msgs/msg/Temperature)
  - /gas/mq4_v            (std_msgs/msg/Float32)
  - /gas/mq7_v            (std_msgs/msg/Float32)
  - /gas/mq136_v          (std_msgs/msg/Float32)
  - /gas/ao03_ma          (std_msgs/msg/Float32)
  - /exploration/state    (std_msgs/msg/String)

Never subscribes to any ground-truth topic. Missing topics display "no data".
Refreshes in place at ~2 Hz with ANSI colours and a large readable layout.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from typing import Any


# ANSI escape helpers
RESET = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"
GREEN = "\033[1;32m"
AMBER = "\033[1;33m"
RED = "\033[1;31m"
CYAN = "\033[1;36m"
WHITE = "\033[1;37m"
CLEAR_HOME = "\033[2J\033[H"

DISCLAIMER_LINE = "SCREENING FLAGS, NOT CERTIFIED MEASUREMENTS"

TOPICS = {
    "flags": "/gas/flags",
    "temp": "/gas/temp",
    "mq4_raw": "/gas/mq4_v",
    "mq7_raw": "/gas/mq7_v",
    "mq136_raw": "/gas/mq136_v",
    "ao03_raw": "/gas/ao03_ma",
    "exploration_state": "/exploration/state",
}


def level_color(level: int, max_level: int, valid: bool) -> str:
    """Map screening-flag level to green / amber / red ANSI colour."""
    if not valid:
        return DIM
    if level <= 0:
        return GREEN
    if max_level <= 1 or level >= 2:
        return RED
    return AMBER


def format_hud_frame(
    *,
    sim_time_s: float | None,
    exploration_state: str | None,
    flags_payload: dict[str, Any] | None,
    temp_c: float | None,
    raw_readings: dict[str, float | None],
    use_ansi: bool = True,
) -> str:
    """Render a large, readable ANSI terminal HUD frame."""
    c_reset = RESET if use_ansi else ""
    c_bold = BOLD if use_ansi else ""
    c_dim = DIM if use_ansi else ""
    c_cyan = CYAN if use_ansi else ""
    c_white = WHITE if use_ansi else ""
    c_amber = AMBER if use_ansi else ""
    c_red = RED if use_ansi else ""
    c_green = GREEN if use_ansi else ""

    sim_str = f"{sim_time_s:8.2f} s" if sim_time_s is not None else "no data"
    exp_str = exploration_state if exploration_state else "no data"
    profile_str = "no data"
    overall_str = "no data"
    overall_col = c_dim

    gases_dict: dict[str, Any] = {}
    if isinstance(flags_payload, dict):
        profile_str = str(flags_payload.get("profile") or "no data")
        gases_dict = flags_payload.get("gases") if isinstance(flags_payload.get("gases"), dict) else {}
        active = flags_payload.get("active_flags")
        max_lvl = int(flags_payload.get("max_level", 0) or 0)
        any_flagged = bool(flags_payload.get("any_flagged", False))
        if isinstance(active, list) and active:
            overall_str = "FLAGGED: " + ", ".join(str(x) for x in active)
            overall_col = c_red if max_lvl >= 2 else c_amber
        elif any_flagged:
            overall_str = "FLAGGED"
            overall_col = c_red if max_lvl >= 2 else c_amber
        else:
            overall_str = "CLEAR"
            overall_col = c_green

    sep = "=" * 74
    thin = "-" * 74
    lines: list[str] = [
        f"{c_cyan}{sep}{c_reset}",
        f"{c_bold}{c_white}  MINE ROVER SIMULATION — GAS & EXPLORATION HUD{c_reset}",
        f"{c_cyan}{sep}{c_reset}",
        f"  {c_bold}SIM TIME:{c_reset}   {c_white}{sim_str:<16}{c_reset}  "
        f"{c_bold}EXPLORATION:{c_reset} {c_cyan}{exp_str}{c_reset}",
        f"  {c_bold}PROFILE:{c_reset}    {c_white}{profile_str:<16}{c_reset}  "
        f"{c_bold}STATUS:{c_reset}      {overall_col}{overall_str}{c_reset}",
        thin,
        f"  {c_bold}{'SPECIES':<10} {'READING':<18} {'RAW':<14} {'SCREENING FLAG'}{c_reset}",
        thin,
    ]

    gas_rows = [
        ("CH4", "ch4", "mq4_raw", "V"),
        ("CO", "co", "mq7_raw", "V"),
        ("H2S", "h2s", "mq136_raw", "V"),
        ("O2", "o2", "ao03_raw", "mA"),
    ]
    for label, key, raw_key, raw_unit in gas_rows:
        ginfo = gases_dict.get(key) if isinstance(gases_dict, dict) else None
        raw_val = raw_readings.get(raw_key)
        raw_str = f"{raw_val:.3f} {raw_unit}" if (raw_val is not None and not math.isnan(raw_val)) else "no data"
        if isinstance(ginfo, dict):
            valid = bool(ginfo.get("valid", False))
            val = ginfo.get("value")
            unit = str(ginfo.get("unit", ""))
            lvl = int(ginfo.get("level", 0) or 0)
            max_lvl = int(ginfo.get("max_level", 2) or 2)
            flag_lbl = str(ginfo.get("label") or ("CLEAR" if lvl == 0 else f"L{lvl}"))
            col = level_color(lvl, max_lvl, valid) if use_ansi else ""
            if valid and val is not None and not math.isnan(float(val)):
                val_str = f"{float(val):.2f} {unit}".strip()
            else:
                val_str = "no data"
                flag_lbl = "INVALID/WARMUP"
            lines.append(f"  {c_bold}{label:<10}{c_reset} {val_str:<18} {raw_str:<14} {col}{flag_lbl}{c_reset}")
        else:
            lines.append(f"  {c_bold}{label:<10}{c_reset} {'no data':<18} {raw_str:<14} {c_dim}no data{c_reset}")

    if temp_c is not None and not math.isnan(temp_c):
        temp_str = f"{temp_c:.2f} degC"
        temp_col = c_red if temp_c >= 45.0 else (c_amber if temp_c >= 35.0 else c_green)
        temp_flag = "HIGH" if temp_c >= 45.0 else ("ELEVATED" if temp_c >= 35.0 else "NORMAL")
    else:
        temp_str = "no data"
        temp_col = c_dim
        temp_flag = "no data"
    lines.append(f"  {c_bold}{'TEMP':<10}{c_reset} {temp_str:<18} {'MCP9808':<14} {temp_col}{temp_flag}{c_reset}")

    lines.append(thin)
    lines.append(f"  {c_amber}{DISCLAIMER_LINE}{c_reset}")
    lines.append(f"{c_cyan}{sep}{c_reset}")
    return "\n".join(lines) + "\n"


def _build_hud_node_class() -> type:
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Temperature
    from std_msgs.msg import Float32, String

    class GasHudNode(Node):
        def __init__(self) -> None:
            super().__init__(
                "gas_hud",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
           )
            self.exploration_state: str | None = None
            self.flags_payload: dict[str, Any] | None = None
            self.temp_c: float | None = None
            self.raw_readings: dict[str, float | None] = {
                "mq4_raw": None,
                "mq7_raw": None,
                "mq136_raw": None,
                "ao03_raw": None,
            }

            # Sensor-derived & mission topics ONLY (no ground-truth topics)
            self._sub_flags = self.create_subscription(String, TOPICS["flags"], self._on_flags, 10)
            self._sub_temp = self.create_subscription(Temperature, TOPICS["temp"], self._on_temp, 10)
            self._sub_mq4 = self.create_subscription(Float32, TOPICS["mq4_raw"], self._on_mq4, 10)
            self._sub_mq7 = self.create_subscription(Float32, TOPICS["mq7_raw"], self._on_mq7, 10)
            self._sub_mq136 = self.create_subscription(Float32, TOPICS["mq136_raw"], self._on_mq136, 10)
            self._sub_ao03 = self.create_subscription(Float32, TOPICS["ao03_raw"], self._on_ao03, 10)
            self._sub_exp = self.create_subscription(
                String, TOPICS["exploration_state"], self._on_exp_state, 10
           )

        def _on_flags(self, msg: String) -> None:
            try:
                parsed = json.loads(str(msg.data))
                if isinstance(parsed, dict):
                    self.flags_payload = parsed
            except Exception:
                self.flags_payload = {"profile": "unknown", "any_flagged": True, "active_flags": [str(msg.data)]}

        def _on_temp(self, msg: Temperature) -> None:
            self.temp_c = float(msg.temperature)

        def _on_mq4(self, msg: Float32) -> None:
            self.raw_readings["mq4_raw"] = float(msg.data)

        def _on_mq7(self, msg: Float32) -> None:
            self.raw_readings["mq7_raw"] = float(msg.data)

        def _on_mq136(self, msg: Float32) -> None:
            self.raw_readings["mq136_raw"] = float(msg.data)

        def _on_ao03(self, msg: Float32) -> None:
            self.raw_readings["ao03_raw"] = float(msg.data)

        def _on_exp_state(self, msg: String) -> None:
            text = str(msg.data).strip()
            self.exploration_state = text if text else None

        def render_current(self, use_ansi: bool = True) -> str:
            ns = self.get_clock().now().nanoseconds
            sim_t = (ns * 1e-9) if ns > 0 else None
            return format_hud_frame(
                sim_time_s=sim_t,
                exploration_state=self.exploration_state,
                flags_payload=self.flags_payload,
                temp_c=self.temp_c,
                raw_readings=self.raw_readings,
                use_ansi=use_ansi,
           )

    return GasHudNode


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Terminal ANSI Gas & Exploration HUD (ROS 2, use_sim_time).")
    parser.add_argument("--hz", type=float, default=2.0, help="Refresh rate in Hz (default: 2.0).")
    parser.add_argument("--no-clear", action="store_true", help="Do not emit ANSI clear-screen escapes.")
    parser.add_argument("--no-ansi", action="store_true", help="Disable ANSI colour escapes.")
    parser.add_argument("--duration", type=float, default=0.0, help="Optional wall-clock run duration (seconds).")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    period_s = 1.0 / max(0.2, float(args.hz))
    use_ansi = not args.no_ansi
    clear_screen = (not args.no_clear) and use_ansi

    import rclpy
    from rclpy.executors import ExternalShutdownException

    stop_requested = False

    def _handle_sig(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(args=None)
    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    node_cls = _build_hud_node_class()
    node = node_cls()
    start_wall = time.monotonic()
    next_draw = 0.0

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_draw:
                frame = node.render_current(use_ansi=use_ansi)
                if clear_screen:
                    sys.stdout.write(CLEAR_HOME)
                sys.stdout.write(frame)
                sys.stdout.flush()
                next_draw = now + period_s
            if args.duration > 0.0 and (now - start_wall) >= args.duration:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
