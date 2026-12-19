#!/usr/bin/env python3
"""Offline  gas simulation scorer and heatmap generator.

Reads one or more CSV logs produced by gas_sim_node (across seeds), recomputes
reference screening flags from the true field with the same alarm profile, and
reports per-sensor precision, recall, F1, miss rate, false-alarm rate,
detection latency, and uptime/valid fraction.

Outputs a markdown score table and one spatial max-severity heatmap PNG per gas.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Any, Mapping, Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Allow running directly from repo root without colcon install
_REPO_ROOT = Path(__file__).resolve().parents[1]
_PKG_SRC = _REPO_ROOT / "src" / "rover_gas"
if str(_PKG_SRC) not in sys.path:
    sys.path.insert(0, str(_PKG_SRC))

from rover_gas.alarms import AlarmEvaluator, load_gas_config
from rover_gas.field import GasField
from rover_gas.sensors import SensorSuite

CAVEAT_LINE = (
    "Caveat: scores reflect the configured noise/fault settings and pipeline placement, "
    "not real sensor reliability."
)

GAS_SPECS = [
    ("mq4", "ch4", "ch4_true_ppm", "ch4_est_ppm", "mq4_valid", "ch4_flag_level", "CH4 (MQ-4)"),
    ("mq7", "co", "co_true_ppm", "co_est_ppm", "mq7_valid", "co_flag_level", "CO (MQ-7)"),
    ("mq136", "h2s", "h2s_true_ppm", "h2s_est_ppm", "mq136_valid", "h2s_flag_level", "H2S (MQ-136)"),
    ("ao03", "o2", "o2_true_pct", "o2_est_pct", "ao03_valid", "o2_flag_level", "O2 (AO-03)"),
]


@dataclass
class SensorMetrics:
    """Aggregated screening-flag metrics for one gas sensor across seeds."""

    sensor: str
    species: str
    display_name: str
    tp: int
    fp: int
    fn: int
    tn: int
    valid_count: int
    total_count: int
    latencies_s: list[float]

    @property
    def precision(self) -> float | None:
        denom = self.tp + self.fp
        return (self.tp / denom) if denom > 0 else None

    @property
    def recall(self) -> float | None:
        denom = self.tp + self.fn
        return (self.tp / denom) if denom > 0 else None

    @property
    def f1(self) -> float | None:
        p, r = self.precision, self.recall
        if p is None or r is None or (p + r) == 0.0:
            return None
        return 2.0 * p * r / (p + r)

    @property
    def miss_rate(self) -> float | None:
        denom = self.tp + self.fn
        return (self.fn / denom) if denom > 0 else None

    @property
    def false_alarm_rate(self) -> float | None:
        denom = self.fp + self.tn
        return (self.fp / denom) if denom > 0 else None

    @property
    def mean_latency_s(self) -> float | None:
        return (sum(self.latencies_s) / len(self.latencies_s)) if self.latencies_s else None

    @property
    def uptime_frac(self) -> float:
        return (self.valid_count / self.total_count) if self.total_count > 0 else 0.0


def _parse_float(val: str | None) -> float:
    if val is None or val == "":
        return float("nan")
    try:
        return float(val)
    except ValueError:
        return float("nan")


def _fmt_opt(val: float | None, fmt: str = ".3f") -> str:
    return "n/a" if val is None else format(val, fmt)


def load_csv_rows(path: Path) -> list[dict[str, str]]:
    """Read all rows from a gas_sim_node CSV log."""
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def score_logs(
    csv_paths: Sequence[Path],
    config: Mapping[str, Any],
    profile: str | None = None,
) -> tuple[list[SensorMetrics], dict[str, list[tuple[float, float, int]]], float, str]:
    """Score one or more seed CSV logs against true-field screening flags.

    Returns (metrics_list, heatmap_points_by_gas, temp_uptime_frac, profile_name).
    """
    evaluator = AlarmEvaluator(config, profile=profile)
    agg: dict[str, dict[str, Any]] = {}
    heatmap_pts: dict[str, list[tuple[float, float, int]]] = {g: [] for _, g, *_ in GAS_SPECS}
    for sensor, species, _, _, _, _, disp in GAS_SPECS:
        agg[species] = {
            "sensor": sensor,
            "species": species,
            "display_name": disp,
            "tp": 0,
            "fp": 0,
            "fn": 0,
            "tn": 0,
            "valid": 0,
            "total": 0,
            "latencies": [],
        }

    temp_valid = 0
    temp_total = 0

    for path in csv_paths:
        rows = load_csv_rows(path)
        in_episode = {g: False for _, g, *_ in GAS_SPECS}
        episode_start_t = {g: 0.0 for _, g, *_ in GAS_SPECS}
        episode_detected = {g: False for _, g, *_ in GAS_SPECS}

        for row in rows:
            t_s = _parse_float(row.get("time_s"))
            ch4_true = _parse_float(row.get("ch4_true_ppm"))
            co_true = _parse_float(row.get("co_true_ppm"))
            h2s_true = _parse_float(row.get("h2s_true_ppm"))
            o2_true = _parse_float(row.get("o2_true_pct"))

            true_res = evaluator.evaluate(ch4_ppm=ch4_true, co_ppm=co_true, h2s_ppm=h2s_true, o2_pct=o2_true)

            ch4_est = _parse_float(row.get("ch4_est_ppm"))
            co_est = _parse_float(row.get("co_est_ppm"))
            h2s_est = _parse_float(row.get("h2s_est_ppm"))
            o2_est = _parse_float(row.get("o2_est_pct"))
            validity = {
                "ch4": bool(int(row.get("mq4_valid", "0"))),
                "co": bool(int(row.get("mq7_valid", "0"))),
                "h2s": bool(int(row.get("mq136_valid", "0"))),
                "o2": bool(int(row.get("ao03_valid", "0"))),
            }
            sensor_res = evaluator.evaluate(
                ch4_ppm=ch4_est, co_ppm=co_est, h2s_ppm=h2s_est, o2_pct=o2_est, validity=validity
           )

            temp_total += 1
            if bool(int(row.get("mcp9808_valid", "0"))):
                temp_valid += 1

            x_plot = _parse_float(row.get("x_est"))
            y_plot = _parse_float(row.get("y_est"))
            if math.isnan(x_plot) or math.isnan(y_plot):
                x_plot = _parse_float(row.get("x_true"))
                y_plot = _parse_float(row.get("y_true"))

            for _, species, *_ in GAS_SPECS:
                st = agg[species]
                st["total"] += 1
                is_valid = validity[species]
                if is_valid:
                    st["valid"] += 1

                true_pos = true_res.per_gas[species].level > 0
                pred_pos = is_valid and (sensor_res.per_gas[species].level > 0)

                if true_pos and pred_pos:
                    st["tp"] += 1
                elif (not true_pos) and pred_pos:
                    st["fp"] += 1
                elif true_pos and (not pred_pos):
                    st["fn"] += 1
                else:
                    st["tn"] += 1

                if true_pos and not in_episode[species]:
                    in_episode[species] = True
                    episode_start_t[species] = t_s
                    episode_detected[species] = False
                if in_episode[species] and pred_pos and not episode_detected[species]:
                    episode_detected[species] = True
                    if not math.isnan(t_s) and not math.isnan(episode_start_t[species]):
                        st["latencies"].append(max(0.0, t_s - episode_start_t[species]))
                if not true_pos:
                    in_episode[species] = False

                if is_valid and not math.isnan(x_plot) and not math.isnan(y_plot):
                    sev = sensor_res.per_gas[species].severity_0_100
                    heatmap_pts[species].append((x_plot, y_plot, sev))

    metrics = [
        SensorMetrics(
            sensor=agg[g]["sensor"],
            species=g,
            display_name=agg[g]["display_name"],
            tp=agg[g]["tp"],
            fp=agg[g]["fp"],
            fn=agg[g]["fn"],
            tn=agg[g]["tn"],
            valid_count=agg[g]["valid"],
            total_count=agg[g]["total"],
            latencies_s=agg[g]["latencies"],
       )
        for _, g, *_ in GAS_SPECS
    ]
    temp_uptime = (temp_valid / temp_total) if temp_total > 0 else 0.0
    return metrics, heatmap_pts, temp_uptime, evaluator.profile_name


def format_markdown_table(
    metrics: Sequence[SensorMetrics],
    temp_uptime: float,
    profile_name: str,
    num_logs: int,
) -> str:
    """Format screening-flag metrics as a GitHub-flavored markdown table with required caveat."""
    lines = [
        f"###  Gas Screening-Flag Scores (`{profile_name}`, {num_logs} log(s))",
        "",
        "| Sensor | Precision | Recall | F1 | Miss Rate | False-Alarm Rate | Detection Latency (s) | Uptime / Valid |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for m in metrics:
        lines.append(
            f"| {m.display_name} | {_fmt_opt(m.precision)} | {_fmt_opt(m.recall)} | {_fmt_opt(m.f1)} "
            f"| {_fmt_opt(m.miss_rate)} | {_fmt_opt(m.false_alarm_rate)} "
            f"| {_fmt_opt(m.mean_latency_s, '.2f')} | {m.uptime_frac:.3f} |"
       )
    lines.append(
        f"| Temp (MCP9808) | n/a | n/a | n/a | n/a | n/a | n/a | {temp_uptime:.3f} |"
   )
    lines.append("")
    lines.append(CAVEAT_LINE)
    return "\n".join(lines) + "\n"


def render_heatmaps(
    heatmap_pts: Mapping[str, Sequence[tuple[float, float, int]]],
    out_dir: Path,
    profile_name: str,
    resolution_m: float = 0.25,
) -> list[Path]:
    """Render one 2D max-severity heatmap PNG per gas."""
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for _, species, _, _, _, _, disp in GAS_SPECS:
        pts = heatmap_pts.get(species, [])
        out_path = out_dir / f"heatmap_{species}.png"
        fig, ax = plt.subplots(figsize=(8.0, 3.8), dpi=140)
        if pts:
            xs = np.array([p[0] for p in pts], dtype=float)
            ys = np.array([p[1] for p in pts], dtype=float)
            sevs = np.array([p[2] for p in pts], dtype=float)
            x_min = math.floor(float(xs.min()) / resolution_m) * resolution_m - resolution_m
            x_max = math.ceil(float(xs.max()) / resolution_m) * resolution_m + resolution_m
            y_min = math.floor(float(ys.min()) / resolution_m) * resolution_m - resolution_m
            y_max = math.ceil(float(ys.max()) / resolution_m) * resolution_m + resolution_m
            nx = max(2, int(round((x_max - x_min) / resolution_m)))
            ny = max(2, int(round((y_max - y_min) / resolution_m)))
            grid = np.full((ny, nx), np.nan, dtype=float)
            for x, y, s in zip(xs, ys, sevs):
                ix = min(max(int(math.floor((x - x_min) / resolution_m)), 0), nx - 1)
                iy = min(max(int(math.floor((y - y_min) / resolution_m)), 0), ny - 1)
                if np.isnan(grid[iy, ix]) or s > grid[iy, ix]:
                    grid[iy, ix] = s
            cmap = plt.get_cmap("inferno").copy()
            cmap.set_bad(color="#e5e7eb")
            im = ax.imshow(
                grid,
                origin="lower",
                extent=[x_min, x_max, y_min, y_max],
                vmin=0.0,
                vmax=100.0,
                aspect="auto",
                cmap=cmap,
           )
            cbar = fig.colorbar(im, ax=ax, pad=0.02)
            cbar.set_label("Max Screening Severity (0-100)")
        else:
            ax.text(0.5, 0.5, "No valid samples", ha="center", va="center", transform=ax.transAxes)
        ax.set_title(f"{disp} Max Screening Severity Heatmap ({profile_name}, {resolution_m:.2f} m cells)")
        ax.set_xlabel("Map X (m)")
        ax.set_ylabel("Map Y (m)")
        fig.text(0.5, 0.01, CAVEAT_LINE, ha="center", fontsize=7.5, color="#374151")
        fig.tight_layout(rect=[0.0, 0.04, 1.0, 1.0])
        fig.savefig(out_path)
        plt.close(fig)
        written.append(out_path)
    return written


CSV_COLUMNS = [
    "time_s",
    "x_est",
    "y_est",
    "x_true",
    "y_true",
    "z_gas_true",
    "z_temp_true",
    "ch4_true_ppm",
    "co_true_ppm",
    "h2s_true_ppm",
    "o2_true_pct",
    "temp_true_c",
    "mq4_raw_v",
    "mq7_raw_v",
    "mq136_raw_v",
    "ao03_raw_ma",
    "mcp9808_raw_c",
    "ch4_est_ppm",
    "co_est_ppm",
    "h2s_est_ppm",
    "o2_est_pct",
    "temp_est_c",
    "mq4_valid",
    "mq7_valid",
    "mq136_valid",
    "ao03_valid",
    "mcp9808_valid",
    "ch4_flag_level",
    "co_flag_level",
    "h2s_flag_level",
    "o2_flag_level",
    "ch4_flag_label",
    "co_flag_label",
    "h2s_flag_label",
    "o2_flag_label",
    "ch4_true_level",
    "co_true_level",
    "h2s_true_level",
    "o2_true_level",
    "profile",
]


def generate_synthetic_logs(
    config: Mapping[str, Any],
    out_dir: Path,
    seeds: Sequence[int],
    world_id: str = "mine_combined",
    profile: str | None = None,
    duration_s: float = 360.0,
    dt_s: float = 0.25,
    prewarmed: bool = True,
    sensor_z_m: float = 1.6,
) -> list[Path]:
    """Generate deterministic multi-seed synthetic traverse CSV logs (no Gazebo/ROS required)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    evaluator = AlarmEvaluator(config, profile=profile)
    wcfg = config["field"]["worlds"].get(world_id, config["field"]["worlds"]["default"])
    x_end, y_end = float(wcfg["working_face_xy"][0]), float(wcfg["working_face_xy"][1])
    x_start, y_start = float(wcfg["ventilated_end_xy"][0]), float(wcfg["ventilated_end_xy"][1])

    paths: list[Path] = []
    n_steps = int(round(duration_s / dt_s))
    for seed in seeds:
        field = GasField(config, world_id=world_id, seed=seed)
        suite = SensorSuite(config, seed=seed, prewarmed=prewarmed)
        csv_path = out_dir / f"gas_seed_{seed}.csv"
        with csv_path.open("w", encoding="utf-8", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=CSV_COLUMNS)
            writer.writeheader()
            for i in range(n_steps):
                t_s = i * dt_s
                # Out-and-back sinusoidal traverse from ventilated entrance to working face
                frac = 0.5 * (1.0 - math.cos(2.0 * math.pi * t_s / max(duration_s, 1.0)))
                x = x_start + frac * (x_end - x_start)
                y = y_start + frac * (y_end - y_start) + 0.3 * math.sin(0.05 * t_s)
                true_s = field.sample(x, y, sensor_z_m, t_s=t_s)
                readings = suite.step(dt_s, true_s, true_s)
                s_flags = evaluator.evaluate(
                    ch4_ppm=readings["mq4"].est_value,
                    co_ppm=readings["mq7"].est_value,
                    h2s_ppm=readings["mq136"].est_value,
                    o2_pct=readings["ao03"].est_value,
                    validity={
                        "ch4": readings["mq4"].valid,
                        "co": readings["mq7"].valid,
                        "h2s": readings["mq136"].valid,
                        "o2": readings["ao03"].valid,
                    },
               )
                t_flags = evaluator.evaluate(
                    ch4_ppm=true_s.ch4_ppm,
                    co_ppm=true_s.co_ppm,
                    h2s_ppm=true_s.h2s_ppm,
                    o2_pct=true_s.o2_pct,
               )
                writer.writerow(
                    {
                        "time_s": f"{t_s:.3f}",
                        "x_est": f"{x:.4f}",
                        "y_est": f"{y:.4f}",
                        "x_true": f"{x:.4f}",
                        "y_true": f"{y:.4f}",
                        "z_gas_true": f"{sensor_z_m:.4f}",
                        "z_temp_true": f"{sensor_z_m:.4f}",
                        "ch4_true_ppm": f"{true_s.ch4_ppm:.4f}",
                        "co_true_ppm": f"{true_s.co_ppm:.4f}",
                        "h2s_true_ppm": f"{true_s.h2s_ppm:.4f}",
                        "o2_true_pct": f"{true_s.o2_pct:.4f}",
                        "temp_true_c": f"{true_s.temp_c:.4f}",
                        "mq4_raw_v": f"{readings['mq4'].raw_value:.5f}",
                        "mq7_raw_v": f"{readings['mq7'].raw_value:.5f}",
                        "mq136_raw_v": f"{readings['mq136'].raw_value:.5f}",
                        "ao03_raw_ma": f"{readings['ao03'].raw_value:.6f}",
                        "mcp9808_raw_c": f"{readings['mcp9808'].raw_value:.4f}",
                        "ch4_est_ppm": f"{readings['mq4'].est_value:.4f}",
                        "co_est_ppm": f"{readings['mq7'].est_value:.4f}",
                        "h2s_est_ppm": f"{readings['mq136'].est_value:.4f}",
                        "o2_est_pct": f"{readings['ao03'].est_value:.4f}",
                        "temp_est_c": f"{readings['mcp9808'].est_value:.4f}",
                        "mq4_valid": int(readings["mq4"].valid),
                        "mq7_valid": int(readings["mq7"].valid),
                        "mq136_valid": int(readings["mq136"].valid),
                        "ao03_valid": int(readings["ao03"].valid),
                        "mcp9808_valid": int(readings["mcp9808"].valid),
                        "ch4_flag_level": s_flags.per_gas["ch4"].level,
                        "co_flag_level": s_flags.per_gas["co"].level,
                        "h2s_flag_level": s_flags.per_gas["h2s"].level,
                        "o2_flag_level": s_flags.per_gas["o2"].level,
                        "ch4_flag_label": s_flags.per_gas["ch4"].label,
                        "co_flag_label": s_flags.per_gas["co"].label,
                        "h2s_flag_label": s_flags.per_gas["h2s"].label,
                        "o2_flag_label": s_flags.per_gas["o2"].label,
                        "ch4_true_level": t_flags.per_gas["ch4"].level,
                        "co_true_level": t_flags.per_gas["co"].level,
                        "h2s_true_level": t_flags.per_gas["h2s"].level,
                        "o2_true_level": t_flags.per_gas["o2"].level,
                        "profile": evaluator.profile_name,
                    }
               )
        paths.append(csv_path)
    return paths


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Score  gas simulation CSV logs and render per-gas heatmaps.")
    parser.add_argument("--config", type=Path, default=_REPO_ROOT / "config" / "gas.yaml", help="Path to config/gas.yaml")
    parser.add_argument("--csv", type=Path, nargs="*", default=[], help="Input gas_sim_node CSV log files")
    parser.add_argument("--profile", type=str, default=None, help="Alarm profile (NIOSH_OSHA or DGMS_CMR)")
    parser.add_argument("--out-dir", type=Path, default=_REPO_ROOT / "logs" / "gas_scores", help="Output directory")
    parser.add_argument("--out-md", type=Path, default=None, help="Markdown table output path (default: <out-dir>/score_table.md)")
    parser.add_argument("--simulate-seeds", type=int, nargs="*", default=[], help="Generate synthetic logs for given seeds")
    parser.add_argument("--world", type=str, default="mine_combined", help="World ID when using --simulate-seeds")
    parser.add_argument("--prewarmed", action="store_true", help="Use prewarmed sensors when using --simulate-seeds")
    args = parser.parse_args(argv)

    cfg = load_gas_config(args.config)
    csv_paths = [Path(p) for p in args.csv]
    if args.simulate_seeds:
        csv_paths.extend(
            generate_synthetic_logs(
                cfg,
                args.out_dir / "sim_csv",
                seeds=args.simulate_seeds,
                world_id=args.world,
                profile=args.profile,
                prewarmed=args.prewarmed,
           )
       )
    if not csv_paths:
        parser.error("Provide at least one --csv file or --simulate-seeds.")

    metrics, heatmap_pts, temp_uptime, profile_name = score_logs(csv_paths, cfg, profile=args.profile)
    md = format_markdown_table(metrics, temp_uptime, profile_name, len(csv_paths))
    out_md = args.out_md or (args.out_dir / "score_table.md")
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(md, encoding="utf-8")

    res_m = float(cfg["node"]["grid_resolution_m"])
    pngs = render_heatmaps(heatmap_pts, args.out_dir, profile_name, resolution_m=res_m)

    print(md)
    print(f"Wrote score table: {out_md}")
    for p in pngs:
        print(f"Wrote heatmap: {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
