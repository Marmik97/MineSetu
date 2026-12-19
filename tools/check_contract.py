#!/usr/bin/env python3
"""Validate rover simulation contract (config/contract.yaml) offline or against a live ROS 2 graph."""

import argparse
from pathlib import Path
import re
import sys
import time
from typing import Any

import yaml

ROS_MSG_TYPE_RE = re.compile(r"^[a-z][a-z0-9_]*/msg/[A-Z][A-Za-z0-9_]*$")
REQUIRED_TOPIC_KEYS = ("topic", "type", "rate_hz", "frame", "record")
REQUIRED_TF_CHAIN = ["map", "odom", "base_link"]
REQUIRED_LAUNCH_ARGS = ("sim", "world_id", "world_seed", "gui")
RATE_TOLERANCE_FRAC = 0.20


def default_contract_path() -> Path:
    return Path(__file__).resolve().parent.parent / "config" / "contract.yaml"


def default_sensors_path() -> Path:
    return Path(__file__).resolve().parent.parent / "config" / "sensors.yaml"


def default_rover_path() -> Path:
    return Path(__file__).resolve().parent.parent / "config" / "rover.yaml"


def validate_sensors_sync(contract: dict[str, Any], sensors: dict[str, Any], rover: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    tof_list = sensors.get("tof_sensors")
    if not isinstance(tof_list, list) or not tof_list:
        return ["sensors.yaml missing non-empty 'tof_sensors' list"]
    sensor_frames = set(contract.get("frames", {}).get("sensor_frames", []))
    poses = rover.get("sensors", {}).get("poses", {})
    topics_by_name = {t.get("topic"): t for t in contract.get("topics", []) if isinstance(t, dict)}
    for idx, entry in enumerate(tof_list):
        if not isinstance(entry, dict):
            errors.append(f"sensors.tof_sensors[{idx}] must be a mapping")
            continue
        spec_name = entry.get("spec")
        topic = entry.get("topic")
        frame = entry.get("frame")
        if spec_name not in sensors:
            errors.append(f"sensors.tof_sensors[{idx}] unknown spec '{spec_name}'")
            continue
        spec = sensors[spec_name]
        if frame not in sensor_frames:
            errors.append(f"sensors.tof_sensors[{idx}] frame '{frame}' missing from contract.frames.sensor_frames")
        if frame not in poses:
            errors.append(f"sensors.tof_sensors[{idx}] frame '{frame}' missing from rover.sensors.poses")
        t_entry = topics_by_name.get(topic)
        if t_entry is None:
            errors.append(f"sensors.tof_sensors[{idx}] topic '{topic}' missing from contract.topics")
        else:
            if t_entry.get("type") != "sensor_msgs/msg/Range":
                errors.append(f"contract topic '{topic}' must have type 'sensor_msgs/msg/Range'")
            if t_entry.get("frame") != frame:
                errors.append(f"contract topic '{topic}' frame '{t_entry.get('frame')}' != '{frame}'")
            exp_rate = float(spec["rate_hz"]["value"])
            if abs(float(t_entry.get("rate_hz", -1)) - exp_rate) > 1e-6:
                errors.append(f"contract topic '{topic}' rate_hz {t_entry.get('rate_hz')} != {exp_rate}")
    return errors


def load_contract(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise FileNotFoundError(f"Contract file not found: {path}")
    with path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError("Contract root must be a YAML mapping")
    return data


def validate_offline(contract: dict[str, Any]) -> list[str]:
    errors: list[str] = []

    if not isinstance(contract.get("version"), str) or not contract["version"].strip():
        errors.append("Missing or invalid top-level 'version' string")

    frames_cfg = contract.get("frames")
    declared_frames: set[str] = set()
    if not isinstance(frames_cfg, dict):
        errors.append("Missing or invalid top-level 'frames' mapping")
    else:
        tf_chain = frames_cfg.get("tf_chain")
        if tf_chain != REQUIRED_TF_CHAIN:
            errors.append(f"frames.tf_chain must be {REQUIRED_TF_CHAIN}, got {tf_chain!r}")
        else:
            declared_frames.update(tf_chain)

        if not isinstance(frames_cfg.get("base_link_definition"), str) or not frames_cfg["base_link_definition"].strip():
            errors.append("frames.base_link_definition must be a non-empty string")

        sensor_frames = frames_cfg.get("sensor_frames")
        if not isinstance(sensor_frames, list) or not all(isinstance(f, str) and f for f in sensor_frames):
            errors.append("frames.sensor_frames must be a list of non-empty strings")
        else:
            declared_frames.update(sensor_frames)

    run_control = contract.get("run_control")
    if not isinstance(run_control, dict):
        errors.append("Missing or invalid top-level 'run_control' mapping")
    else:
        launch_args = run_control.get("launch_args")
        if not isinstance(launch_args, dict):
            errors.append("run_control.launch_args must be a mapping")
        else:
            for arg in REQUIRED_LAUNCH_ARGS:
                if arg not in launch_args:
                    errors.append(f"run_control.launch_args missing required arg '{arg}'")
            sim_arg = launch_args.get("sim", {})
            allowed_sims = sim_arg.get("allowed") if isinstance(sim_arg, dict) else None
            if not isinstance(allowed_sims, list) or not {"gz", "mujoco", "hw"}.issubset(set(allowed_sims)):
                errors.append("run_control.launch_args.sim.allowed must include 'gz', 'mujoco', and 'hw'")

        services = run_control.get("services")
        if not isinstance(services, dict) or "reset" not in services:
            errors.append("run_control.services must declare a 'reset' service")

    topics = contract.get("topics")
    seen_topics: set[str] = set()
    if not isinstance(topics, list) or len(topics) == 0:
        errors.append("Top-level 'topics' must be a non-empty list")
    else:
        for idx, entry in enumerate(topics):
            prefix = f"topics[{idx}]"
            if not isinstance(entry, dict):
                errors.append(f"{prefix} must be a mapping")
                continue

            for key in REQUIRED_TOPIC_KEYS:
                if key not in entry:
                    errors.append(f"{prefix} missing required key '{key}'")

            topic_name = entry.get("topic")
            if not isinstance(topic_name, str) or not topic_name.startswith("/"):
                errors.append(f"{prefix}.topic must be a string starting with '/' (got {topic_name!r})")
            elif topic_name in seen_topics:
                errors.append(f"Duplicate topic '{topic_name}'")
            else:
                seen_topics.add(topic_name)

            msg_type = entry.get("type")
            if not isinstance(msg_type, str) or not ROS_MSG_TYPE_RE.match(msg_type):
                errors.append(f"{prefix}.type must match 'pkg/msg/Type' (got {msg_type!r})")

            rate_hz = entry.get("rate_hz")
            if not isinstance(rate_hz, (int, float)) or isinstance(rate_hz, bool) or rate_hz < 0:
                errors.append(f"{prefix}.rate_hz must be a non-negative number (got {rate_hz!r})")

            frame = entry.get("frame")
            if not isinstance(frame, str):
                errors.append(f"{prefix}.frame must be a string (got {frame!r})")
            elif frame and declared_frames and frame not in declared_frames:
                errors.append(f"{prefix}.frame '{frame}' is not declared in frames")

            record = entry.get("record")
            if not isinstance(record, bool):
                errors.append(f"{prefix}.record must be a boolean (got {record!r})")

    reserved = contract.get("reserved_topics")
    if not isinstance(reserved, list):
        errors.append("Top-level 'reserved_topics' must be a list")
    else:
        for idx, entry in enumerate(reserved):
            prefix = f"reserved_topics[{idx}]"
            if not isinstance(entry, dict):
                errors.append(f"{prefix} must be a mapping")
                continue
            for key in REQUIRED_TOPIC_KEYS:
                if key not in entry:
                    errors.append(f"{prefix} missing required key '{key}'")
            topic_name = entry.get("topic")
            if not isinstance(topic_name, str) or not topic_name.startswith("/"):
                errors.append(f"{prefix}.topic must be a string starting with '/'")
            record = entry.get("record")
            if not isinstance(record, bool):
                errors.append(f"{prefix}.record must be a boolean")

    return errors


def validate_live(contract: dict[str, Any], window_sec: float) -> tuple[list[str], dict[str, Any]]:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from rosidl_runtime_py.utilities import get_message

    errors: list[str] = []
    stats: dict[str, Any] = {"checked": 0, "skipped": [], "rates": {}, "rtf": None}
    rclpy.init()
    node = Node("contract_checker")
    try:
        # Allow DDS discovery to settle briefly.
        discovery_deadline = time.monotonic() + 2.5
        while time.monotonic() < discovery_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        graph_topics = dict(node.get_topic_names_and_types())
        counts: dict[str, int] = {}
        rate_targets: dict[str, float] = {}
        subs = []
        clock_times: list[float] = []

        def _clock_cb(msg: Clock) -> None:
            t_sim = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
            clock_times.append(t_sim)
            if "/clock" in counts:
                counts["/clock"] += 1

        if "/clock" in graph_topics:
            subs.append(node.create_subscription(Clock, "/clock", _clock_cb, qos_profile_sensor_data))

        for entry in contract["topics"]:
            topic = entry["topic"]
            if not entry.get("implemented", True):
                stats["skipped"].append(topic)
                continue
            if entry.get("optional", False) and topic not in graph_topics:
                stats["skipped"].append(f"{topic}(optional)")
                continue

            stats["checked"] += 1
            expected_type = entry["type"]
            rate_hz = float(entry["rate_hz"])
            check_rate = bool(entry.get("check_rate", True))

            if topic not in graph_topics:
                errors.append(f"Missing topic: {topic}")
                continue

            actual_types = graph_topics[topic]
            if expected_type not in actual_types:
                errors.append(f"Type mismatch on {topic}: expected {expected_type}, got {actual_types}")
                continue

            if rate_hz > 0.0 and check_rate:
                counts[topic] = 0
                rate_targets[topic] = rate_hz
                if topic != "/clock":
                    msg_cls = get_message(expected_type)
                    pub_infos = node.get_publishers_info_by_topic(topic)
                    if pub_infos and all(
                        p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pub_infos
                   ):
                        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
                    else:
                        qos = qos_profile_sensor_data

                    def _make_cb(name: str):
                        def _cb(_msg: Any) -> None:
                            counts[name] += 1
                        return _cb

                    subs.append(
                        node.create_subscription(msg_cls, topic, _make_cb(topic), qos, raw=True)
                   )

        if rate_targets:
            clock_times.clear()
            for k in counts:
                counts[k] = 0
            start = time.monotonic()
            end = start + window_sec
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            wall_elapsed = max(time.monotonic() - start, 1e-6)

            sim_elapsed = 0.0
            if len(clock_times) >= 2:
                sim_elapsed = clock_times[-1] - clock_times[0]
            if sim_elapsed > 0.0:
                stats["rtf"] = sim_elapsed / wall_elapsed

            denom = sim_elapsed if sim_elapsed > 0.1 else wall_elapsed
            for topic, expected_hz in rate_targets.items():
                measured_hz = counts[topic] / denom
                wall_hz = counts[topic] / wall_elapsed
                stats["rates"][topic] = {
                    "count": counts[topic],
                    "sim_hz": measured_hz,
                    "wall_hz": wall_hz,
                    "expected_hz": expected_hz,
                }
                lo = expected_hz * (1.0 - RATE_TOLERANCE_FRAC)
                hi = expected_hz * (1.0 + RATE_TOLERANCE_FRAC)
                if not (lo <= measured_hz <= hi):
                    errors.append(
                        f"Rate out of bounds on {topic}: measured {measured_hz:.2f} Hz "
                        f"(wall {wall_hz:.2f} Hz), expected {expected_hz:.2f} Hz (+/-20%: [{lo:.2f}, {hi:.2f}])"
                   )
        _ = subs
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return errors, stats


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate rover simulation contract.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true", help="Validate contract.yaml schema offline.")
    mode.add_argument("--live", action="store_true", help="Validate live ROS 2 topics, types, and rates.")
    parser.add_argument(
        "--contract",
        type=Path,
        default=default_contract_path(),
        help="Path to contract.yaml (default: config/contract.yaml).",
   )
    parser.add_argument(
        "--sensors",
        type=Path,
        default=default_sensors_path(),
        help="Path to sensors.yaml (default: config/sensors.yaml).",
   )
    parser.add_argument(
        "--rover",
        type=Path,
        default=default_rover_path(),
        help="Path to rover.yaml (default: config/rover.yaml).",
   )
    parser.add_argument(
        "--window",
        type=float,
        default=5.0,
        help="Measurement window in seconds for --live rate checks (default: 5.0).",
   )
    args = parser.parse_args()

    try:
        contract = load_contract(args.contract)
        sensors = load_contract(args.sensors)
        rover = load_contract(args.rover)
    except Exception as exc:
        print(f"FAIL: could not load config: {exc}", file=sys.stderr)
        return 1

    offline_errors = validate_offline(contract) + validate_sensors_sync(contract, sensors, rover)
    if offline_errors:
        for err in offline_errors:
            print(f"ERROR: {err}", file=sys.stderr)
        print(f"FAIL: offline validation failed with {len(offline_errors)} error(s).", file=sys.stderr)
        return 1

    if args.offline:
        print(
            f"OK: offline contract valid ({len(contract['topics'])} topics, "
            f"{len(contract['reserved_topics'])} reserved, "
            f"{len(contract['frames']['tf_chain']) + len(contract['frames']['sensor_frames'])} frames)"
       )
        return 0

    live_errors, stats = validate_live(contract, args.window)
    for topic, r in stats["rates"].items():
        print(
            f"  {topic:24s} sim={r['sim_hz']:7.2f} Hz  wall={r['wall_hz']:7.2f} Hz  "
            f"expected={r['expected_hz']:6.2f} Hz  (n={r['count']})"
       )
    if stats["rtf"] is not None:
        print(f"  RTF: {stats['rtf']:.3f}")
    if stats["skipped"]:
        print(f"  Skipped (unimplemented): {', '.join(stats['skipped'])}")
    if live_errors:
        for err in live_errors:
            print(f"ERROR: {err}", file=sys.stderr)
        print(f"FAIL: live validation failed with {len(live_errors)} error(s).", file=sys.stderr)
        return 1

    print(
        f"OK: live contract valid ({stats['checked']} implemented topics checked over {args.window:.1f}s, "
        f"{len(stats['skipped'])} unimplemented skipped)"
   )
    return 0


if __name__ == "__main__":
    sys.exit(main())
