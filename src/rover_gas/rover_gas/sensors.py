"""Gas and temperature sensor models (pure Python, no Gazebo/ROS dependency).

All constants are loaded from config/gas.yaml and are assumed values, to be calibrated on hardware
vs manufacturer datasheets.

Raw output units:
  - MQ-4 (CH4), MQ-7 (CO), MQ-136 (H2S): Volts (V)
  - AO-03 (O2): milliamps (mA)
  - MCP9808 (Temperature): degC
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping

import numpy as np

from rover_gas.field import FieldSample


def _first_order_alpha(dt_s: float, t90_s: float) -> float:
    """Return discrete first-order lag factor for a 90% step time T90."""
    if dt_s <= 0.0:
        return 0.0
    if t90_s <= 0.0:
        return 1.0
    tau = t90_s / math.log(10.0)
    return 1.0 - math.exp(-dt_s / tau)


@dataclass(frozen=True)
class SensorReading:
    """Single sensor output sample."""

    sensor: str
    species: str
    raw_value: float
    raw_unit: str
    est_value: float
    est_unit: str
    valid: bool
    warmed_up: bool
    dropped_out: bool
    reason: str = "ok"


class _BaseSensor:
    """Shared warm-up, dropout, and deterministic RNG plumbing."""

    def __init__(
        self,
        name: str,
        species: str,
        raw_unit: str,
        est_unit: str,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
   ) -> None:
        self.name = name
        self.species = species
        self.raw_unit = raw_unit
        self.est_unit = est_unit
        self.cfg = scfg
        self.warmup_s = float(scfg["warmup_s"])
        self.prewarmed = bool(defaults["prewarmed"] if prewarmed is None else prewarmed)
        self.dropout_prob = float(defaults["dropout_prob"] if dropout_prob is None else dropout_prob)
        self.supply_v = float(defaults.get("supply_v", 5.0))
        self.elapsed_s = self.warmup_s if self.prewarmed else 0.0
        self.rng = np.random.default_rng(int(seed))

    def _advance_clock(self, dt_s: float) -> tuple[bool, bool]:
        """Advance elapsed time and draw dropout state. Returns (warmed_up, dropped_out)."""
        self.elapsed_s += max(0.0, float(dt_s))
        warmed_up = self.prewarmed or (self.elapsed_s >= self.warmup_s - 1e-9)
        dropped_out = bool(self.rng.random() < self.dropout_prob) if self.dropout_prob > 0.0 else False
        return warmed_up, dropped_out

    def _dropout_reading(self, warmed_up: bool) -> SensorReading:
        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=float("nan"),
            raw_unit=self.raw_unit,
            est_value=float("nan"),
            est_unit=self.est_unit,
            valid=False,
            warmed_up=warmed_up,
            dropped_out=True,
            reason="dropout",
       )


def _mq_conc_to_volts(conc_ppm: float, cfg: Mapping[str, Any], supply_v: float) -> float:
    v_zero = float(cfg["v_zero"])
    v_full = float(cfg["v_full"])
    c_max = float(cfg["range_max_ppm"])
    exp = float(cfg["curve_exponent"])
    frac = min(max(conc_ppm / max(c_max, 1e-9), 0.0), 1.0)
    v = v_zero + (v_full - v_zero) * (frac**exp)
    return min(max(v, 0.0), supply_v)


def _mq_volts_to_conc(volts: float, cfg: Mapping[str, Any]) -> float:
    v_zero = float(cfg["v_zero"])
    v_full = float(cfg["v_full"])
    c_max = float(cfg["range_max_ppm"])
    exp = float(cfg["curve_exponent"])
    frac = min(max((volts - v_zero) / max(v_full - v_zero, 1e-9), 0.0), 1.0)
    return c_max * (frac ** (1.0 / max(exp, 1e-9)))


class MQ4Sensor(_BaseSensor):
    """MQ-4 CH4 sensor (300-10000 ppm, T90 10 s, recovery 30 s,  cross-sensitivity)."""

    def __init__(
        self,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
   ) -> None:
        super().__init__("mq4", "ch4", str(scfg["raw_unit"]), "ppm", scfg, defaults, seed, prewarmed, dropout_prob)
        self.state_ppm = 0.0

    def step(self, dt_s: float, ch4_ppm: float, h2_ppm: float = 0.0) -> SensorReading:
        warmed_up, dropped_out = self._advance_clock(dt_s)
        eff_target = max(0.0, float(ch4_ppm) + float(self.cfg["h2_cross_sensitivity"]) * max(0.0, float(h2_ppm)))
        eff_target = min(eff_target, float(self.cfg["range_max_ppm"]))

        t90 = float(self.cfg["t90_s"]) if eff_target >= self.state_ppm else float(self.cfg["recovery_t90_s"])
        alpha = _first_order_alpha(dt_s, t90)
        self.state_ppm += alpha * (eff_target - self.state_ppm)

        if dropped_out:
            return self._dropout_reading(warmed_up)

        v_clean = _mq_conc_to_volts(self.state_ppm, self.cfg, self.supply_v)
        noise = float(self.rng.normal(0.0, float(self.cfg["noise_v_std"])))
        raw_v = min(max(v_clean + noise, 0.0), self.supply_v)
        est_ppm = _mq_volts_to_conc(raw_v, self.cfg)
        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=raw_v,
            raw_unit=self.raw_unit,
            est_value=est_ppm,
            est_unit=self.est_unit,
            valid=warmed_up,
            warmed_up=warmed_up,
            dropped_out=False,
            reason="ok" if warmed_up else "warming_up",
       )


class MQ7Sensor(_BaseSensor):
    """MQ-7 CO sensor (20-2000 ppm).

    Modes (config/gas.yaml `sensors.mq7.mq7_mode`):
      - `constant_5v` (default): continuous 5 V screening mode (no heater cycle,
        no invalid cycle-phase flags, slower baseline settling, higher CH4//alcohol
        cross-sensitivity; off-spec vs datasheet).
      - `cycled`: 60 s @ 5 V purge then 90 s @ 1.4 V sense, latched at end of 90 s phase.
    """

    def __init__(
        self,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
   ) -> None:
        super().__init__("mq7", "co", str(scfg["raw_unit"]), "ppm", scfg, defaults, seed, prewarmed, dropout_prob)
        self.mode = str(scfg.get("mq7_mode", "constant_5v"))
        if self.mode not in ("constant_5v", "cycled"):
            raise ValueError(f"Unsupported mq7_mode '{self.mode}'; expected 'constant_5v' or 'cycled'")
        self.heater_high_s = float(scfg["heater_high_s"])
        self.heater_low_s = float(scfg["heater_low_s"])
        self.cycle_s = self.heater_high_s + self.heater_low_s
        self.state_ppm = 0.0
        self.cycle_phase_s = 0.0
        self.latched_raw_v = float(scfg["v_zero"])
        self.latched_est_ppm = 0.0
        self.has_latched = False

    @property
    def heater_voltage_v(self) -> float:
        """Current heater drive voltage (constant 5.0 V or cycled 5.0 V / 1.4 V)."""
        if self.mode == "constant_5v":
            return float(self.cfg["heater_high_v"])
        if self.cycle_phase_s < self.heater_high_s:
            return float(self.cfg["heater_high_v"])
        return float(self.cfg["heater_low_v"])

    def step(
        self,
        dt_s: float,
        co_ppm: float,
        ch4_ppm: float = 0.0,
        h2_ppm: float = 0.0,
        alcohol_ppm: float = 0.0,
   ) -> SensorReading:
        dt = max(0.0, float(dt_s))
        warmed_up, dropped_out = self._advance_clock(dt)

        if self.mode == "constant_5v":
            eff = (
                max(0.0, float(co_ppm))
                + float(self.cfg.get("constant_5v_ch4_cross_sensitivity", 0.0)) * max(0.0, float(ch4_ppm))
                + float(self.cfg.get("constant_5v_h2_cross_sensitivity", 0.0)) * max(0.0, float(h2_ppm))
                + float(self.cfg.get("constant_5v_alcohol_cross_sensitivity", 0.0)) * max(0.0, float(alcohol_ppm))
           )
            target = min(max(0.0, eff), float(self.cfg["range_max_ppm"]))
            t90 = (
                float(self.cfg.get("constant_5v_t90_s", self.cfg["t90_s"]))
                if target >= self.state_ppm
                else float(self.cfg.get("constant_5v_recovery_t90_s", self.cfg["recovery_t90_s"]))
           )
            alpha = _first_order_alpha(dt, t90)
            self.state_ppm += alpha * (target - self.state_ppm)

            if dropped_out:
                return self._dropout_reading(warmed_up)

            v_clean = _mq_conc_to_volts(self.state_ppm, self.cfg, self.supply_v)
            noise = float(self.rng.normal(0.0, float(self.cfg["noise_v_std"])))
            raw_v = min(max(v_clean + noise, 0.0), self.supply_v)
            est_ppm = _mq_volts_to_conc(raw_v, self.cfg)
            return SensorReading(
                sensor=self.name,
                species=self.species,
                raw_value=raw_v,
                raw_unit=self.raw_unit,
                est_value=est_ppm,
                est_unit=self.est_unit,
                valid=warmed_up,
                warmed_up=warmed_up,
                dropped_out=False,
                reason="ok_constant_5v" if warmed_up else "warming_up",
           )

        target = min(max(0.0, float(co_ppm)), float(self.cfg["range_max_ppm"]))
        t90 = float(self.cfg["t90_s"]) if target >= self.state_ppm else float(self.cfg["recovery_t90_s"])
        alpha = _first_order_alpha(dt, t90)
        self.state_ppm += alpha * (target - self.state_ppm)

        prev_phase = self.cycle_phase_s
        next_phase = prev_phase + dt
        crossed_latch = next_phase >= self.cycle_s - 1e-9
        self.cycle_phase_s = next_phase % self.cycle_s if self.cycle_s > 0.0 else 0.0

        if dropped_out:
            return self._dropout_reading(warmed_up)

        v_clean = _mq_conc_to_volts(self.state_ppm, self.cfg, self.supply_v)
        noise = float(self.rng.normal(0.0, float(self.cfg["noise_v_std"])))
        raw_v = min(max(v_clean + noise, 0.0), self.supply_v)
        est_ppm = _mq_volts_to_conc(raw_v, self.cfg)

        if crossed_latch:
            self.latched_raw_v = raw_v
            self.latched_est_ppm = est_ppm
            self.has_latched = True
            valid = warmed_up
            reason = "latched" if warmed_up else "warming_up"
            return SensorReading(
                sensor=self.name,
                species=self.species,
                raw_value=self.latched_raw_v,
                raw_unit=self.raw_unit,
                est_value=self.latched_est_ppm,
                est_unit=self.est_unit,
                valid=valid,
                warmed_up=warmed_up,
                dropped_out=False,
                reason=reason,
           )

        in_high_phase = self.cycle_phase_s < self.heater_high_s
        reason = "warming_up" if not warmed_up else ("heater_high_5v" if in_high_phase else "heater_low_1_4v_unlatched")
        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=raw_v,
            raw_unit=self.raw_unit,
            est_value=est_ppm,
            est_unit=self.est_unit,
            valid=False,
            warmed_up=warmed_up,
            dropped_out=False,
            reason=reason,
       )


class MQ136Sensor(_BaseSensor):
    """MQ-136 H2S sensor (1-100 ppm, slower recovery after high conc, CO cross-sensitivity)."""

    def __init__(
        self,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
   ) -> None:
        super().__init__("mq136", "h2s", str(scfg["raw_unit"]), "ppm", scfg, defaults, seed, prewarmed, dropout_prob)
        self.state_ppm = 0.0
        self.slow_recovery_active = False

    def step(self, dt_s: float, h2s_ppm: float, co_ppm: float = 0.0) -> SensorReading:
        warmed_up, dropped_out = self._advance_clock(dt_s)
        eff_target = max(0.0, float(h2s_ppm) + float(self.cfg["co_cross_sensitivity"]) * max(0.0, float(co_ppm)))
        eff_target = min(eff_target, float(self.cfg["range_max_ppm"]))

        high_thresh = float(self.cfg["high_conc_ppm"])
        if self.state_ppm >= high_thresh or eff_target >= high_thresh:
            self.slow_recovery_active = True

        if eff_target >= self.state_ppm:
            t90 = float(self.cfg["t90_s"])
        else:
            base_rec = float(self.cfg["recovery_t90_s"])
            t90 = base_rec * float(self.cfg["high_conc_recovery_multiplier"]) if self.slow_recovery_active else base_rec

        alpha = _first_order_alpha(dt_s, t90)
        self.state_ppm += alpha * (eff_target - self.state_ppm)
        if self.state_ppm < 0.25 * high_thresh:
            self.slow_recovery_active = False

        if dropped_out:
            return self._dropout_reading(warmed_up)

        v_clean = _mq_conc_to_volts(self.state_ppm, self.cfg, self.supply_v)
        noise = float(self.rng.normal(0.0, float(self.cfg["noise_v_std"])))
        raw_v = min(max(v_clean + noise, 0.0), self.supply_v)
        est_ppm = _mq_volts_to_conc(raw_v, self.cfg)
        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=raw_v,
            raw_unit=self.raw_unit,
            est_value=est_ppm,
            est_unit=self.est_unit,
            valid=warmed_up,
            warmed_up=warmed_up,
            dropped_out=False,
            reason="ok" if warmed_up else "warming_up",
       )


class AO03Sensor(_BaseSensor):
    """AO-03 electrochemical O2 sensor (1-25 %vol, T90 15 s, raw output mA)."""

    def __init__(
        self,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
        initial_o2_pct: float = 20.9,
   ) -> None:
        super().__init__("ao03", "o2", str(scfg["raw_unit"]), "%vol", scfg, defaults, seed, prewarmed, dropout_prob)
        self.state_pct = float(initial_o2_pct)

    def step(self, dt_s: float, o2_pct: float) -> SensorReading:
        warmed_up, dropped_out = self._advance_clock(dt_s)
        target = min(max(float(o2_pct), float(self.cfg["range_min_pct"])), float(self.cfg["range_max_pct"]))
        t90 = float(self.cfg["t90_s"]) if target >= self.state_pct else float(self.cfg["recovery_t90_s"])
        alpha = _first_order_alpha(dt_s, t90)
        self.state_pct += alpha * (target - self.state_pct)

        if dropped_out:
            return self._dropout_reading(warmed_up)

        ma_zero = float(self.cfg["ma_zero"])
        ma_per_pct = float(self.cfg["ma_per_pct"])
        raw_ma = max(0.0, ma_zero + ma_per_pct * self.state_pct + float(self.rng.normal(0.0, float(self.cfg["noise_ma_std"]))))
        est_pct = min(max((raw_ma - ma_zero) / max(ma_per_pct, 1e-9), 0.0), float(self.cfg["range_max_pct"]))
        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=raw_ma,
            raw_unit=self.raw_unit,
            est_value=est_pct,
            est_unit=self.est_unit,
            valid=warmed_up,
            warmed_up=warmed_up,
            dropped_out=False,
            reason="ok" if warmed_up else "warming_up",
       )


class MCP9808Sensor(_BaseSensor):
    """MCP9808 temperature sensor (12-bit 0.0625 degC quantisation, 0.25 degC noise, 250 ms conversion)."""

    def __init__(
        self,
        scfg: Mapping[str, Any],
        defaults: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
        initial_temp_c: float = 22.0,
   ) -> None:
        super().__init__("mcp9808", "temp", str(scfg["raw_unit"]), "degC", scfg, defaults, seed, prewarmed, dropout_prob)
        self.state_c = float(initial_temp_c)
        self.resolution_c = float(scfg["resolution_c"])
        self.conversion_period_s = float(scfg["conversion_period_s"])
        self._conv_accum_s = self.conversion_period_s
        self._last_quant_c = self._quantize(self.state_c)

    def _quantize(self, val_c: float) -> float:
        clamped = min(max(val_c, float(self.cfg["range_min_c"])), float(self.cfg["range_max_c"]))
        return round(clamped / self.resolution_c) * self.resolution_c

    def step(self, dt_s: float, temp_c: float) -> SensorReading:
        dt = max(0.0, float(dt_s))
        warmed_up, dropped_out = self._advance_clock(dt)
        alpha = _first_order_alpha(dt, float(self.cfg["t90_s"]))
        self.state_c += alpha * (float(temp_c) - self.state_c)

        self._conv_accum_s += dt
        if self._conv_accum_s >= self.conversion_period_s - 1e-9:
            self._conv_accum_s %= self.conversion_period_s
            noisy = self.state_c + float(self.rng.normal(0.0, float(self.cfg["noise_c_std"])))
            self._last_quant_c = self._quantize(noisy)

        if dropped_out:
            return self._dropout_reading(warmed_up)

        return SensorReading(
            sensor=self.name,
            species=self.species,
            raw_value=self._last_quant_c,
            raw_unit=self.raw_unit,
            est_value=self._last_quant_c,
            est_unit=self.est_unit,
            valid=warmed_up,
            warmed_up=warmed_up,
            dropped_out=False,
            reason="ok" if warmed_up else "warming_up",
       )


class SensorSuite:
    """Convenience container for all 5 rover gas/temperature sensors with deterministic sub-seeds."""

    def __init__(
        self,
        config: Mapping[str, Any],
        seed: int = 0,
        prewarmed: bool | None = None,
        dropout_prob: float | None = None,
   ) -> None:
        scfg = config["sensors"]
        defaults = scfg["defaults"]
        ambient = config["field"]["ambient"]
        ss = np.random.SeedSequence(int(seed))
        child_seeds = [int(s.generate_state(1)[0]) for s in ss.spawn(5)]

        self.mq4 = MQ4Sensor(scfg["mq4"], defaults, child_seeds[0], prewarmed, dropout_prob)
        self.mq7 = MQ7Sensor(scfg["mq7"], defaults, child_seeds[1], prewarmed, dropout_prob)
        self.mq136 = MQ136Sensor(scfg["mq136"], defaults, child_seeds[2], prewarmed, dropout_prob)
        self.ao03 = AO03Sensor(
            scfg["ao03"], defaults, child_seeds[3], prewarmed, dropout_prob, initial_o2_pct=float(ambient["o2_pct"])
       )
        self.mcp9808 = MCP9808Sensor(
            scfg["mcp9808"], defaults, child_seeds[4], prewarmed, dropout_prob, initial_temp_c=float(ambient["temp_c"])
       )

    def step(
        self,
        dt_s: float,
        gas_sample: FieldSample,
        temp_sample: FieldSample | None = None,
   ) -> dict[str, SensorReading]:
        """Step all 5 sensors using gas_cluster_link sample and temp_link sample."""
        t_sample = gas_sample if temp_sample is None else temp_sample
        return {
            "mq4": self.mq4.step(dt_s, gas_sample.ch4_ppm, gas_sample.h2_ppm),
            "mq7": self.mq7.step(dt_s, gas_sample.co_ppm, ch4_ppm=gas_sample.ch4_ppm, h2_ppm=gas_sample.h2_ppm),
            "mq136": self.mq136.step(dt_s, gas_sample.h2s_ppm, gas_sample.co_ppm),
            "ao03": self.ao03.step(dt_s, gas_sample.o2_pct),
            "mcp9808": self.mcp9808.step(dt_s, t_sample.temp_c),
        }
