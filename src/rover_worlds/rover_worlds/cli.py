"""CLI entry point: ros2 run rover_worlds gen_world --id <id> --seed <seed> --out <dir>."""

import argparse
from pathlib import Path
import sys

from rover_worlds.ground_truth import write_ground_truth
from rover_worlds.spec import (
    compute_free_space,
    load_worlds_config,
    make_world,
    render_world_preview,
    write_world_metadata,
    write_world_yaml,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate seeded tunnel world, GT map, hazard layer, and SDF.")
    parser.add_argument(
        "--id",
        dest="world_id",
        required=True,
        help="World generator ID (corridor_long, zigzag, loop, climb, ramp_5, ramp_10, ramp_15, ramp_20, mine_combined).",
   )
    parser.add_argument("--seed", type=int, required=True, help="Deterministic integer RNG seed.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory.")
    parser.add_argument("--width", type=float, default=None, help="Optional corridor width override (m).")
    parser.add_argument("--height", type=float, default=None, help="Optional ceiling height override (m).")
    parser.add_argument("--wall-roughness", type=float, default=None, help="Max wall protrusion in m (0 = off).")
    parser.add_argument("--wall-roughness-seed", type=int, default=None, help="Optional separate RNG seed for wall roughness.")
    parser.add_argument("--ramp-pair", dest="ramp_pair", action="store_true", default=None, help="Enable ramp pair in mine_combined.")
    parser.add_argument("--no-ramp-pair", dest="ramp_pair", action="store_false", help="Disable ramp pair in mine_combined.")
    parser.add_argument("--ramp-angle", type=float, default=None, help="Ramp angle in degrees (5, 10, 15, 20).")
    parser.add_argument("--rockfall", choices=("none", "partial", "full"), default=None, help="Rockfall event variant.")
    parser.add_argument("--rockfall-time", type=float, default=None, help="Rockfall spawn time in sim seconds.")
    parser.add_argument("--rubble-height-max", type=float, default=None, help="Per-world max rubble height override (m).")
    parser.add_argument("--preview-png", type=Path, default=None, help="Optional path to save top-down matplotlib preview PNG.")
    parser.add_argument("--config", type=Path, default=None, help="Path to config/worlds.yaml.")
    parser.add_argument("--no-sdf", action="store_true", help="Skip Gazebo Fortress SDF export.")
    args = parser.parse_args(argv)

    params = {}
    if args.width is not None:
        params["width"] = args.width
    if args.height is not None:
        params["height"] = args.height
    if args.wall_roughness is not None:
        params["wall_roughness"] = args.wall_roughness
    if args.wall_roughness_seed is not None:
        params["wall_roughness_seed"] = args.wall_roughness_seed
    if args.ramp_pair is not None:
        params["ramp_pair"] = args.ramp_pair
    if args.ramp_angle is not None:
        params["ramp_angle_deg"] = args.ramp_angle
    if args.rockfall is not None:
        params["rockfall"] = args.rockfall
    if args.rockfall_time is not None:
        params["rockfall_t_spawn"] = args.rockfall_time
    if args.rubble_height_max is not None:
        params["rubble_height_max"] = args.rubble_height_max

    cfg = load_worlds_config(args.config)
    spec = make_world(args.world_id, args.seed, params=params, config_path=args.config)
    free_poly = compute_free_space(spec)

    prefix = f"{args.world_id}_s{args.seed}"
    args.out.mkdir(parents=True, exist_ok=True)

    world_yaml_path = write_world_yaml(spec, args.out / f"{prefix}.world.yaml")
    meta_json_path = write_world_metadata(spec, args.out / f"{prefix}_meta.json")
    gt_paths = write_ground_truth(spec, free_poly, cfg, args.out, prefix)

    outputs = [world_yaml_path, meta_json_path, gt_paths["gt_map_pgm"], gt_paths["gt_map_yaml"], gt_paths["hazards_yaml"]]

    if not args.no_sdf:
        from sim_gz.sdf_gen import write_sdf

        sdf_path = write_sdf(spec, free_poly, cfg, args.out / f"{prefix}.sdf")
        outputs.append(sdf_path)

    if args.preview_png is not None:
        render_world_preview(spec, free_poly, args.preview_png)
        outputs.append(args.preview_png)

    print(f"Generated {prefix} -> {', '.join(str(p) for p in outputs)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
