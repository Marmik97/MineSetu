#!/usr/bin/env python3
"""Fill a mission that has NO gas readings with made-up healthy ones, for demos.

    python scripts/add_simulated_gas.py missions/<run>            # add
    python scripts/add_simulated_gas.py missions/<run> --remove   # take them out again

The mission is marked `env_simulated` in mission.json, and the dashboard, 3D view and
report all say so. Real readings are never overwritten.
"""
import argparse
import csv
import json
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rover_core"))
from rover_core.mission import ENV_FIELDS, MissionReader   # noqa: E402

# key: (middle, slow drift, noise, decimals) -- all well inside DEFAULT_LIMITS
HEALTHY = {"ch4_pct": (0.08, 0.03, 0.008, 3), "co_ppm": (3.0, 1.0, 0.3, 1), "o2_pct": (20.8, 0.08, 0.02, 2),
           "h2s_ppm": (0.4, 0.2, 0.05, 2), "temp_c": (26.5, 0.8, 0.1, 1)}


def write_env(d, rows):
    with open(d / "env.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", *ENV_FIELDS, "level"])
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mission", type=Path)
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args()
    r = MissionReader(a.mission)
    meta, simulated = r.meta, r.meta.get("env_simulated", False)
    if a.remove and not simulated:
        sys.exit("This mission has no simulated readings.")
    if r.env() and not simulated:
        sys.exit("This mission has real gas readings; not touching them.")
    rows = []
    if not a.remove:
        path = r.path()
        if not path:
            sys.exit("This mission has no route to put readings on.")
        rng = random.Random(a.mission.name)
        phase = {k: rng.uniform(0, 2 * math.pi) for k in HEALTHY}
        for i, p in enumerate(path):
            s = 2 * math.pi * i / max(1, len(path) - 1)
            v = {k: round(max(0.0, m + drift * math.sin(s * 1.5 + phase[k]) + rng.gauss(0, noise)), dp)
                 for k, (m, drift, noise, dp) in HEALTHY.items()}
            rows.append([p["t"], p["x"], p["y"], *[v.get(k, "") for k in ENV_FIELDS], "ok"])
    write_env(a.mission, rows)
    if a.remove:
        meta.pop("env_simulated")
    else:
        meta["env_simulated"] = True
    meta.setdefault("summary", {})["worst_env_level"] = "not recorded" if a.remove else "simulated"
    (a.mission / "mission.json").write_text(json.dumps(meta, indent=2))
    if a.remove:
        for png in a.mission.glob("gas_heatmap*.png"):
            png.unlink()
    print("Removed the simulated readings." if a.remove else f"Added {len(rows)} simulated healthy readings.")


if __name__ == "__main__":
    main()
