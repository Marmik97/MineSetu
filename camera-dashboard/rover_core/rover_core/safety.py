"""Environmental thresholds for alarms on the dashboard and in mission reports.

DEFAULTS ONLY. Confirm each limit against the current DGMS circulars / Coal
Mines Regulations 2017 with your mentor before quoting them in a report.
"""
from __future__ import annotations

DEFAULT_LIMITS = {
    # key: (warn, danger, direction)   direction "high" = bad when above
    "ch4_pct": (1.0, 1.25, "high"),    # MQ-4: methane, % by volume
    "co_ppm":  (25.0, 50.0, "high"),   # MQ-7: carbon monoxide, ppm
    "o2_pct":  (19.5, 19.0, "low"),    # AO-03: oxygen, % by volume
    "h2s_ppm": (10.0, 20.0, "high"),   # MQ-136: hydrogen sulfide, ppm
    "temp_c":  (33.5, 37.0, "high"),   # MCP9808: ambient temperature, deg C
    # Legacy channels from earlier sensor plan (kept for backward-compat assessment)
    "pm25":    (60.0, 150.0, "high"),  # ug/m3
    "pm10":    (100.0, 250.0, "high"), # ug/m3
}

# Authoritative post-blast gas + temperature sensor channels on the rover.
GAS_CHANNELS = {
    "ch4_pct": {"label": "Methane (CH4)", "unit": "%", "sensor": "MQ-4"},
    "co_ppm":  {"label": "Carbon Monoxide (CO)", "unit": "ppm", "sensor": "MQ-7"},
    "o2_pct":  {"label": "Oxygen (O2)", "unit": "%", "sensor": "AO-03"},
    "h2s_ppm": {"label": "Hydrogen Sulfide (H2S)", "unit": "ppm", "sensor": "MQ-136"},
    "temp_c":  {"label": "Temperature", "unit": "°C", "sensor": "MCP9808"},
}


def level(key: str, value: float, limits=DEFAULT_LIMITS) -> str:
    if key not in limits or value is None:
        return "ok"
    warn, danger, direction = limits[key]
    if direction == "high":
        return "danger" if value >= danger else "warn" if value >= warn else "ok"
    return "danger" if value <= danger else "warn" if value <= warn else "ok"


def assess(reading: dict, limits=DEFAULT_LIMITS) -> dict:
    """{key: level} plus 'overall' = worst level."""
    order = {"ok": 0, "warn": 1, "danger": 2}
    out = {k: level(k, v, limits) for k, v in reading.items() if k in limits and v is not None}
    out["overall"] = max(out.values(), key=order.get, default="ok")
    return out
