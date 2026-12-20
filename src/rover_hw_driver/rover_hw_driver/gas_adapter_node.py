"""Hardware gas_adapter node: raw Board B ADC mV -> datasheet power-law screening flags and hazard maps.

IMPORTANT:
  - All sensor curves in config/hw/gas_sensors.yaml are assumed values to be calibrated on hardware.
  - MQ-7 operates at constant 5 V (no 5 V / 1.4 V heater cycle), so its output is CO / reducing-gas
    screening only.
  - Outputs are strictly "screening flags", never certified concentrations.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Mapping

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rover_gas.alarms import AlarmEvaluator, load_gas_config
from rover_gas.gas_sim_node import SeverityGrid
from rover_interfaces.msg import GasReading
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
import tf2_ros
import yaml

from rover_hw_driver.protocol import (
    SENS_ERR_ADC_AO03,
    SENS_ERR_ADC_MQ136,
    SENS_ERR_ADC_MQ4,
    SENS_ERR_ADC_MQ7,
)


def load_hw_gas_config(path: str | Path) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict) or "gas_sensors" not in data:
        raise ValueError(f"Invalid hardware gas config: {path}")
    return data


@dataclass(frozen=True)
class ConvertedChannel:
    """Converted hardware gas channel result."""

    sensor: str
    species: str
    pin_mv: float
    sensor_raw: float
    raw_unit: str
    est_value: float
    est_unit: str
    valid: bool
    warmed_up: bool
    reason: str


class GasConversionEngine:
    """Pure-Python ADC-to-screening converter with power-law curves, baseline R0 calibration, and warm-up gating."""

    def __init__(self, hw_cfg: Mapping[str, Any], *, prewarmed: bool | None = None) -> None:
        gcfg = hw_cfg["gas_sensors"]
        self._cfg = gcfg
        self._prewarmed = bool(gcfg.get("prewarmed_default", False) if prewarmed is None else prewarmed)
        self._start_t_s: float | None = None

        # Mutable clean-air baselines (loaded from config, updatable via clean-air calibration)
        self.r0_kohm: dict[str, float] = {
            name: float(gcfg[name]["r0_clean_air_kohm"])
            for name in ("mq4", "mq7", "mq136")
        }
        self.ao03_ma_clean_air: float = float(gcfg["ao03"]["ma_clean_air_20_9pct"])

        self._recent_rs: dict[str, list[float]] = {"mq4": [], "mq7": [], "mq136": []}
        self._recent_ao03_ma: list[float] = []
        self._max_cal_history = int(gcfg.get("baseline_calibration_samples", 40))

    def pin_mv_to_sensor_volts(self, sensor: str, pin_mv: float) -> float:
        scfg = self._cfg[sensor]
        ratio = float(scfg["voltage_divider_ratio"])
        return max(0.0, (float(pin_mv) * 0.001) * ratio)

    def mq_volts_to_rs_kohm(self, sensor: str, v_sensor: float) -> float:
        scfg = self._cfg[sensor]
        v_sup = float(scfg["supply_voltage_v"])
        r_load = float(scfg["load_resistance_kohm"])
        v_clamped = min(max(v_sensor, 1e-3), v_sup - 1e-3)
        return r_load * (v_sup - v_clamped) / v_clamped

    def convert_mq(self, sensor: str, pin_mv: float, warmed_up: bool, hw_err: bool) -> ConvertedChannel:
        scfg = self._cfg[sensor]
        species = str(scfg["species"])
        v_sensor = self.pin_mv_to_sensor_volts(sensor, pin_mv)

        min_mv = float(scfg.get("adc_fault_min_mv", 15.0))
        max_mv = float(scfg.get("adc_fault_max_mv", 3250.0))
        if hw_err or pin_mv < min_mv or pin_mv > max_mv:
            return ConvertedChannel(
                sensor=sensor,
                species=species,
                pin_mv=pin_mv,
                sensor_raw=v_sensor,
                raw_unit="V",
                est_value=float("nan"),
                est_unit="ppm",
                valid=False,
                warmed_up=warmed_up,
                reason="adc_fault",
            )

        rs_kohm = self.mq_volts_to_rs_kohm(sensor, v_sensor)
        if warmed_up:
            hist = self._recent_rs[sensor]
            hist.append(rs_kohm)
            if len(hist) > self._max_cal_history:
                del hist[0]

        r0 = max(self.r0_kohm[sensor], 1e-6)
        rs_r0 = max(rs_kohm / r0, 1e-6)
        # Datasheet power law: ppm = coeff_a * (Rs / R0) ^ exponent_b (exponent_b < 0)
        coeff_a = float(scfg["power_law_a"])
        exp_b = float(scfg["power_law_b"])
        raw_ppm = coeff_a * (rs_r0 ** exp_b)
        max_ppm = float(scfg["range_max_ppm"])
        deadzone_ratio = float(scfg.get("clean_air_rs_r0_ratio", 1.0)) * 0.96
        if rs_r0 >= deadzone_ratio:
            est_ppm = 0.0
        else:
            est_ppm = min(max(raw_ppm, 0.0), max_ppm)

        reason = (
            ("ok_constant_5v_screening" if sensor == "mq7" else "ok")
            if warmed_up
            else "warming_up"
        )
        return ConvertedChannel(
            sensor=sensor,
            species=species,
            pin_mv=pin_mv,
            sensor_raw=v_sensor,
            raw_unit="V",
            est_value=est_ppm,
            est_unit="ppm",
            valid=warmed_up,
            warmed_up=warmed_up,
            reason=reason,
        )

    def convert_ao03(self, pin_mv: float, warmed_up: bool, hw_err: bool) -> ConvertedChannel:
        scfg = self._cfg["ao03"]
        v_sensor = self.pin_mv_to_sensor_volts("ao03", pin_mv)
        min_mv = float(scfg.get("adc_fault_min_mv", 10.0))
        max_mv = float(scfg.get("adc_fault_max_mv", 3250.0))
        if hw_err or pin_mv < min_mv or pin_mv > max_mv:
            return ConvertedChannel(
                sensor="ao03",
                species="o2",
                pin_mv=pin_mv,
                sensor_raw=float("nan"),
                raw_unit="mA",
                est_value=float("nan"),
                est_unit="%vol",
                valid=False,
                warmed_up=warmed_up,
                reason="adc_fault",
            )

        gain_v_per_ma = max(float(scfg["tia_gain_v_per_ma"]), 1e-6)
        offset_v = float(scfg.get("amp_offset_v", 0.0))
        raw_ma = max(0.0, (v_sensor - offset_v) / gain_v_per_ma)
        if warmed_up:
            self._recent_ao03_ma.append(raw_ma)
            if len(self._recent_ao03_ma) > self._max_cal_history:
                del self._recent_ao03_ma[0]

        clean_ma = max(self.ao03_ma_clean_air, 1e-6)
        o2_pct = 20.9 * (raw_ma / clean_ma)
        o2_clamped = min(max(o2_pct, 0.0), float(scfg["range_max_pct"]))
        return ConvertedChannel(
            sensor="ao03",
            species="o2",
            pin_mv=pin_mv,
            sensor_raw=raw_ma,
            raw_unit="mA",
            est_value=o2_clamped,
            est_unit="%vol",
            valid=warmed_up,
            warmed_up=warmed_up,
            reason="ok" if warmed_up else "warming_up",
        )

    def process_sample(
        self,
        now_s: float,
        adc_mv: tuple[float, float, float, float],
        sensor_flags: int = 0,
    ) -> dict[str, ConvertedChannel]:
        if self._start_t_s is None:
            self._start_t_s = float(now_s)
        elapsed_s = max(0.0, float(now_s) - self._start_t_s)

        def _is_warm(name: str) -> bool:
            return self._prewarmed or (elapsed_s >= float(self._cfg[name]["warmup_s"]) - 1e-9)

        return {
            "mq4": self.convert_mq("mq4", adc_mv[0], _is_warm("mq4"), bool(sensor_flags & SENS_ERR_ADC_MQ4)),
            "mq7": self.convert_mq("mq7", adc_mv[1], _is_warm("mq7"), bool(sensor_flags & SENS_ERR_ADC_MQ7)),
            "mq136": self.convert_mq("mq136", adc_mv[2], _is_warm("mq136"), bool(sensor_flags & SENS_ERR_ADC_MQ136)),
            "ao03": self.convert_ao03(adc_mv[3], _is_warm("ao03"), bool(sensor_flags & SENS_ERR_ADC_AO03)),
        }

    def calibrate_clean_air_baseline(self, min_samples: int = 5) -> tuple[bool, str, dict[str, float]]:
        """Compute new clean-air R0 [kOhm] and AO-03 clean-air mA from recent warmed-up samples."""
        need = max(1, int(min_samples))
        for name in ("mq4", "mq7", "mq136"):
            if len(self._recent_rs[name]) < need:
                return False, f"insufficient warmed-up samples for {name} ({len(self._recent_rs[name])}/{need})", {}
        if len(self._recent_ao03_ma) < need:
            return False, f"insufficient warmed-up samples for ao03 ({len(self._recent_ao03_ma)}/{need})", {}

        updated: dict[str, float] = {}
        for name in ("mq4", "mq7", "mq136"):
            mean_rs = sum(self._recent_rs[name]) / len(self._recent_rs[name])
            clean_ratio = float(self._cfg[name]["clean_air_rs_r0_ratio"])
            self.r0_kohm[name] = mean_rs / max(clean_ratio, 1e-6)
            updated[f"{name}_r0_kohm"] = round(self.r0_kohm[name], 4)

        self.ao03_ma_clean_air = sum(self._recent_ao03_ma) / len(self._recent_ao03_ma)
        updated["ao03_ma_clean_air"] = round(self.ao03_ma_clean_air, 6)
        return True, "clean-air baseline updated", updated


def _resolve_file(arg: str, rel_path: str) -> Path:
    if arg:
        p = Path(arg)
        if p.is_file():
            return p
    for cand in [
        Path.cwd() / rel_path,
        *(par / rel_path for par in Path(__file__).resolve().parents),
    ]:
        if cand.is_file():
            return cand
    raise FileNotFoundError(f"Could not locate {rel_path}")


class GasAdapterNode(Node):
    """Converts Board B raw ADC readings into contract gas topics, screening flags, and hazard grids."""

    def __init__(self) -> None:
        super().__init__("gas_adapter")
        self.declare_parameter("hw_gas_config", "")
        self.declare_parameter("alarm_gas_config", "")
        self.declare_parameter("alarm_profile", "")
        self.declare_parameter("prewarmed", False)
        self.declare_parameter("baseline_override_file", "")

        hw_cfg_path = _resolve_file(
            self.get_parameter("hw_gas_config").get_parameter_value().string_value.strip(),
            "config/hw/gas_sensors.yaml",
        )
        alarm_cfg_path = _resolve_file(
            self.get_parameter("alarm_gas_config").get_parameter_value().string_value.strip(),
            "config/gas.yaml",
        )

        self.hw_cfg = load_hw_gas_config(hw_cfg_path)
        self.alarm_cfg = load_gas_config(alarm_cfg_path)
        prewarmed = bool(self.get_parameter("prewarmed").value)
        profile_arg = self.get_parameter("alarm_profile").get_parameter_value().string_value.strip()
        profile = profile_arg or str(self.hw_cfg["gas_sensors"].get("alarm_profile", "NIOSH_OSHA"))

        self.engine = GasConversionEngine(self.hw_cfg, prewarmed=prewarmed)
        self.evaluator = AlarmEvaluator(self.alarm_cfg, profile=profile)

        bl_file = self.get_parameter("baseline_override_file").get_parameter_value().string_value.strip()
        if bl_file and Path(bl_file).is_file():
            bl = yaml.safe_load(Path(bl_file).read_text(encoding="utf-8")) or {}
            for name in ("mq4", "mq7", "mq136"):
                if f"{name}_r0_kohm" in bl:
                    self.engine.r0_kohm[name] = float(bl[f"{name}_r0_kohm"])
            if "ao03_ma_clean_air" in bl:
                self.engine.ao03_ma_clean_air = float(bl["ao03_ma_clean_air"])

        ncfg = self.alarm_cfg["node"]
        topics = ncfg["topics"]
        self._map_frame = str(ncfg["map_frame"])
        self._base_frame = str(ncfg["base_frame"])

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._pub_mq4 = self.create_publisher(Float32, str(topics["mq4_raw"]), 10)
        self._pub_mq7 = self.create_publisher(Float32, str(topics["mq7_raw"]), 10)
        self._pub_mq136 = self.create_publisher(Float32, str(topics["mq136_raw"]), 10)
        self._pub_ao03 = self.create_publisher(Float32, str(topics["ao03_raw"]), 10)
        self._pub_flags = self.create_publisher(String, str(topics["flags"]), 10)
        self._pub_readings = {
            sp: self.create_publisher(GasReading, f"/gas/readings/{sp}", 10)
            for sp in ("ch4", "co", "h2s", "o2")
        }

        self._grids: dict[str, SeverityGrid] = {}
        self._map_pubs: dict[str, Any] = {}
        for gas in ("ch4", "co", "h2s", "o2"):
            self._grids[gas] = SeverityGrid(
                resolution_m=float(ncfg["grid_resolution_m"]),
                width_m=float(ncfg["grid_width_m"]),
                height_m=float(ncfg["grid_height_m"]),
                origin_x_m=float(ncfg["grid_origin_x_m"]),
                origin_y_m=float(ncfg["grid_origin_y_m"]),
            )
            self._map_pubs[gas] = self.create_publisher(OccupancyGrid, str(topics[f"map_{gas}"]), 10)

        self.create_subscription(String, "/hw/gas_raw", self._on_gas_raw, 10)
        self._srv_cal = self.create_service(Trigger, "/gas/calibrate_baseline", self._on_calibrate_srv)
        self.create_timer(1.0 / max(float(ncfg["map_rate_hz"]), 0.2), self._publish_maps)

    def _on_calibrate_srv(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg, updated = self.engine.calibrate_clean_air_baseline()
        resp.success = ok
        resp.message = f"{msg}: {json.dumps(updated, sort_keys=True)}" if updated else msg
        return resp

    def _on_gas_raw(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            adc_mv = tuple(float(x) for x in data["adc_mv"])
            sflags = int(data.get("sensor_flags", 0))
        except Exception as exc:
            self.get_logger().warn(f"Malformed /hw/gas_raw message: {exc}")
            return

        now_s = self.get_clock().now().nanoseconds * 1e-9
        stamp = self.get_clock().now().to_msg()
        channels = self.engine.process_sample(now_s, adc_mv, sensor_flags=sflags)

        if not math.isnan(channels["mq4"].sensor_raw):
            self._pub_mq4.publish(Float32(data=float(channels["mq4"].sensor_raw)))
        if not math.isnan(channels["mq7"].sensor_raw):
            self._pub_mq7.publish(Float32(data=float(channels["mq7"].sensor_raw)))
        if not math.isnan(channels["mq136"].sensor_raw):
            self._pub_mq136.publish(Float32(data=float(channels["mq136"].sensor_raw)))
        if not math.isnan(channels["ao03"].sensor_raw):
            self._pub_ao03.publish(Float32(data=float(channels["ao03"].sensor_raw)))

        for ch in channels.values():
            gr = GasReading()
            gr.stamp = stamp
            gr.species = ch.species
            gr.value = 0.0 if math.isnan(ch.est_value) else float(ch.est_value)
            gr.unit = ch.est_unit
            gr.valid = bool(ch.valid)
            self._pub_readings[ch.species].publish(gr)

        flag_res = self.evaluator.evaluate(
            ch4_ppm=channels["mq4"].est_value,
            co_ppm=channels["mq7"].est_value,
            h2s_ppm=channels["mq136"].est_value,
            o2_pct=channels["ao03"].est_value,
            validity={
                "ch4": channels["mq4"].valid,
                "co": channels["mq7"].valid,
                "h2s": channels["mq136"].valid,
                "o2": channels["ao03"].valid,
            },
        )
        payload = flag_res.to_dict()
        payload["sim_only"] = False
        payload["mq7_mode"] = "constant_5v_reducing_gas_screening_only"
        payload["sensors"] = {
            name: {
                "pin_mv": round(ch.pin_mv, 1),
                "raw_value": None if math.isnan(ch.sensor_raw) else round(ch.sensor_raw, 4),
                "raw_unit": ch.raw_unit,
                "valid": ch.valid,
                "warmed_up": ch.warmed_up,
                "reason": ch.reason,
            }
            for name, ch in channels.items()
        }
        self._pub_flags.publish(String(data=json.dumps(payload, sort_keys=True)))

        # Update per-gas OccupancyGrid using SLAM/EKF map -> base_link TF (zero ground truth)
        try:
            tf_msg = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, Time())
            x_est = float(tf_msg.transform.translation.x)
            y_est = float(tf_msg.transform.translation.y)
            for gas in ("ch4", "co", "h2s", "o2"):
                gflag = flag_res.per_gas[gas]
                if gflag.valid:
                    self._grids[gas].update(x_est, y_est, gflag.severity_0_100)
        except Exception:
            pass

    def _publish_maps(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for gas, grid in self._grids.items():
            self._map_pubs[gas].publish(grid.to_msg(stamp, self._map_frame))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GasAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
