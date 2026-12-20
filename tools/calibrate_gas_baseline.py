#!/usr/bin/env python3
"""Clean-air gas sensor baseline calibration tool.

Place the rover in fresh, well-ventilated outdoor or clean air after sensors have warmed up
(>= 120 s; 24 h initial burn-in recommended for new MQ sensors). Collects /hw/gas_raw samples,
computes clean-air R0 [kOhm] for MQ-4, MQ-7 (constant 5 V), and MQ-136 plus 20.9% O2 reference
current [mA] for AO-03, triggers /gas/calibrate_baseline if gas_adapter is running, and optionally
writes a baseline YAML file.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import yaml

WS_DIR = Path(__file__).resolve().parents[1]
DRV_SRC = WS_DIR / "src" / "rover_hw_driver"
if str(DRV_SRC) not in sys.path:
    sys.path.insert(0, str(DRV_SRC))

from rover_hw_driver.gas_adapter_node import GasConversionEngine, load_hw_gas_config  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Calibrate clean-air R0 and O2 baseline from /hw/gas_raw.")
    parser.add_argument("--config", default=str(WS_DIR / "config" / "hw" / "gas_sensors.yaml"))
    parser.add_argument("--samples", type=int, default=40, help="Number of 20 Hz /hw/gas_raw samples to average.")
    parser.add_argument("--out", default="", help="Optional output YAML path for baseline_override_file.")
    args = parser.parse_args()

    hw_cfg = load_hw_gas_config(args.config)
    engine = GasConversionEngine(hw_cfg, prewarmed=True)

    import rclpy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    rclpy.init()
    node = rclpy.create_node("calibrate_gas_baseline")
    collected = 0

    def _on_raw(msg: String) -> None:
        nonlocal collected
        data = json.loads(msg.data)
        adc_mv = tuple(float(x) for x in data["adc_mv"])
        sflags = int(data.get("sensor_flags", 0))
        engine.process_sample(time.monotonic(), adc_mv, sensor_flags=sflags)
        collected += 1

    node.create_subscription(String, "/hw/gas_raw", _on_raw, 20)
    cal_cli = node.create_client(Trigger, "/gas/calibrate_baseline")

    deadline = time.monotonic() + max(5.0, args.samples * 0.15 + 3.0)
    while time.monotonic() < deadline and collected < args.samples:
        rclpy.spin_once(node, timeout_sec=0.05)

    ok, msg, updated = engine.calibrate_clean_air_baseline(min_samples=min(5, args.samples))
    if not ok:
        print(f"ERROR: {msg} (collected {collected} /hw/gas_raw messages).", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    if cal_cli.service_is_ready():
        fut = cal_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)

    print(f"Clean-air baseline computed from {collected} samples:")
    print(yaml.safe_dump(updated, sort_keys=True).strip())
    print("\n# Update config/hw/gas_sensors.yaml:")
    print(f"  mq4.r0_clean_air_kohm: {updated['mq4_r0_kohm']}")
    print(f"  mq7.r0_clean_air_kohm: {updated['mq7_r0_kohm']}")
    print(f"  mq136.r0_clean_air_kohm: {updated['mq136_r0_kohm']}")
    print(f"  ao03.ma_clean_air_20_9pct: {updated['ao03_ma_clean_air']}")

    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(yaml.safe_dump(updated, sort_keys=True), encoding="utf-8")
        print(f"Wrote baseline override file to {out_p}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
