"""Screening-flag alarm evaluator for NIOSH_OSHA and DGMS_CMR profiles.

IMPORTANT:
  - Thresholds in config/gas.yaml are assumed values, to be calibrated on hardware and have
    NOT been checked against official regulation texts.
  - All outputs are "screening flags" only (never mg/m3 or certification).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Mapping

import yaml


def load_gas_config(path: str | Path) -> dict[str, Any]:
    """Load config/gas.yaml from disk."""
    with Path(path).open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError(f"Expected mapping in gas config: {path}")
    return data


@dataclass(frozen=True)
class GasFlag:
    """Screening flag outcome for a single gas species."""

    species: str
    level: int
    max_level: int
    label: str
    valid: bool
    value: float | None
    unit: str

    @property
    def severity_0_100(self) -> int:
        """Map screening flag level onto OccupancyGrid [0, 100] scale."""
        if not self.valid:
            return -1
        if self.level <= 0 or self.max_level <= 0:
            return 0
        return int(round(100.0 * min(self.level, self.max_level) / self.max_level))

    def to_dict(self) -> dict[str, Any]:
        return {
            "species": self.species,
            "level": self.level,
            "max_level": self.max_level,
            "label": self.label,
            "valid": self.valid,
            "value": None if (self.value is None or math.isnan(self.value)) else round(self.value, 4),
            "unit": self.unit,
            "severity_0_100": self.severity_0_100,
        }


@dataclass(frozen=True)
class ScreeningFlagResult:
    """Aggregated screening flags across all monitored gases."""

    profile: str
    per_gas: dict[str, GasFlag]
    max_level: int
    any_flagged: bool
    active_flags: list[str]
    disclaimer: str = "Screening flags only; assumed values, to be calibrated on hardware."

    def to_dict(self) -> dict[str, Any]:
        return {
            "profile": self.profile,
            "terminology": "screening_flags",
            "disclaimer": self.disclaimer,
            "any_flagged": self.any_flagged,
            "max_level": self.max_level,
            "active_flags": list(self.active_flags),
            "gases": {k: v.to_dict() for k, v in self.per_gas.items()},
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True)


class AlarmEvaluator:
    """Evaluates screening flags from gas concentrations under a selected profile."""

    def __init__(self, config: Mapping[str, Any], profile: str | None = None) -> None:
        alarms_cfg = config["alarms"]
        self.profile_name = str(profile or alarms_cfg["default_profile"])
        profiles = alarms_cfg["profiles"]
        if self.profile_name not in profiles:
            raise ValueError(f"Unknown alarm profile '{self.profile_name}'. Available: {sorted(profiles.keys())}")
        self.profile = profiles[self.profile_name]

    def _eval_high(
        self,
        species: str,
        value: float | None,
        unit: str,
        rules: list[Mapping[str, Any]],
        valid: bool,
   ) -> GasFlag:
        max_level = max((int(r["level"]) for r in rules), default=1)
        if not valid or value is None or math.isnan(value):
            return GasFlag(species=species, level=0, max_level=max_level, label="INVALID", valid=False, value=value, unit=unit)

        best_level = 0
        best_label = "OK"
        for rule in sorted(rules, key=lambda r: float(r["threshold"])):
            if value >= float(rule["threshold"]):
                best_level = int(rule["level"])
                best_label = str(rule["label"])
        return GasFlag(species=species, level=best_level, max_level=max_level, label=best_label, valid=True, value=value, unit=unit)

    def _eval_o2(self, o2_pct: float | None, valid: bool) -> GasFlag:
        low_rules = list(self.profile.get("o2_low_pct_vol", []))
        high_rules = list(self.profile.get("o2_high_pct_vol", []))
        all_rules = low_rules + high_rules
        max_level = max((int(r["level"]) for r in all_rules), default=2)
        if not valid or o2_pct is None or math.isnan(o2_pct):
            return GasFlag(species="o2", level=0, max_level=max_level, label="INVALID", valid=False, value=o2_pct, unit="%vol")

        best_level = 0
        best_label = "OK"
        for rule in sorted(low_rules, key=lambda r: float(r["threshold"]), reverse=True):
            if o2_pct < float(rule["threshold"]):
                if int(rule["level"]) >= best_level:
                    best_level = int(rule["level"])
                    best_label = str(rule["label"])
        for rule in sorted(high_rules, key=lambda r: float(r["threshold"])):
            if o2_pct > float(rule["threshold"]):
                if int(rule["level"]) >= best_level:
                    best_level = int(rule["level"])
                    best_label = str(rule["label"])
        return GasFlag(species="o2", level=best_level, max_level=max_level, label=best_label, valid=True, value=o2_pct, unit="%vol")

    def evaluate(
        self,
        ch4_ppm: float | None = None,
        co_ppm: float | None = None,
        h2s_ppm: float | None = None,
        o2_pct: float | None = None,
        validity: Mapping[str, bool] | None = None,
   ) -> ScreeningFlagResult:
        """Compute screening flags for CH4, CO, H2S, and O2."""
        val = validity or {}
        ch4_pct = None if (ch4_ppm is None or math.isnan(ch4_ppm)) else float(ch4_ppm) / 10000.0
        per_gas = {
            "ch4": self._eval_high("ch4", ch4_pct, "%vol", list(self.profile["ch4_pct_vol"]), bool(val.get("ch4", True))),
            "co": self._eval_high("co", co_ppm, "ppm", list(self.profile["co_ppm"]), bool(val.get("co", True))),
            "h2s": self._eval_high("h2s", h2s_ppm, "ppm", list(self.profile["h2s_ppm"]), bool(val.get("h2s", True))),
            "o2": self._eval_o2(o2_pct, bool(val.get("o2", True))),
        }
        active = [f.label for f in per_gas.values() if f.valid and f.level > 0]
        max_level = max((f.level for f in per_gas.values() if f.valid), default=0)
        return ScreeningFlagResult(
            profile=self.profile_name,
            per_gas=per_gas,
            max_level=max_level,
            any_flagged=len(active) > 0,
            active_flags=active,
       )
