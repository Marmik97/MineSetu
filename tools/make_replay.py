#!/usr/bin/env python3
"""Render a 10x-speed top-down MP4 replay (or Pillow GIF fallback) from a nav_test.py run dir."""

import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from score_map import load_occupancy_map


def _footprint_poly_world(x: float, y: float, yaw: float, half_l: float, half_w: float) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w)]
    return [(x + c * lx - s * ly, y + s * lx + c * ly) for lx, ly in corners]


def render_replay(run_dir: Path, speed_x: float = 10.0, fps: int = 20) -> Path:
    npz_path = run_dir / "replay.npz"
    if not npz_path.is_file():
        raise FileNotFoundError(f"Missing {npz_path}")
    data = np.load(npz_path, allow_pickle=True)

    ws_dir = Path(__file__).resolve().parents[1]
    world_id = str(data["world_id"].item())
    world_seed = int(data["world_seed"].item())
    controller = str(data["controller"].item())
    half_l = float(data["chassis_l"].item()) / 2.0
    half_w = float(data["chassis_w"].item()) / 2.0

    gt_yaml = ws_dir / "worlds" / f"{world_id}_s{world_seed}_gt_map.yaml"
    gt = load_occupancy_map(gt_yaml)
    h_gt, w_gt = gt.occ.shape

    # Scale map cleanly to ~900px wide (even dimensions for libx264)
    scale = max(2, min(6, int(round(900.0 / max(w_gt, 1)))))
    img_w = (w_gt * scale) // 2 * 2
    img_h = ((h_gt * scale) + 44) // 2 * 2
    map_h_px = img_h - 44

    # Base RGB map image (dark walls, light gray free space)
    base_rgb = np.zeros((h_gt, w_gt, 3), dtype=np.uint8)
    base_rgb[gt.free] = (235, 235, 235)
    base_rgb[gt.occ] = (45, 45, 50)
    base_rgb[gt.unknown] = (140, 140, 145)
    base_pil = Image.fromarray(base_rgb, mode="RGB").resize((img_w, map_h_px), resample=Image.NEAREST)

    gt_t = data["gt_t"]
    gt_x = data["gt_x"]
    gt_y = data["gt_y"]
    gt_yaw = data["gt_yaw"]
    gt_goal_idx = data["gt_goal_idx"]
    gt_touch = data["gt_touch"]
    gt_clr_mm = data["gt_clr_mm"]

    trace_t = data["trace_t"]
    trace_v = data["trace_v"]
    trace_w = data["trace_w"]
    trace_recov = data["trace_recov"]

    goals_world = data["goals_world"]
    plans_t = data["plans_t"]
    plans_offsets = data["plans_offsets"]
    plans_xy = data["plans_xy"]

    if gt_t.size == 0:
        raise RuntimeError("replay.npz has no GT pose samples")

    def world_to_px(wx: float, wy: float) -> tuple[int, int]:
        col_f = (wx - gt.origin_x) / gt.resolution
        row_f = (h_gt - 1) - ((wy - gt.origin_y) / gt.resolution)
        px = int(round(col_f * (img_w / float(w_gt))))
        py = int(round(row_f * (map_h_px / float(h_gt)))) + 44
        return px, py

    t0 = float(gt_t[0])
    t1 = float(gt_t[-1])
    dt_sim = speed_x / float(fps)  # e.g. 10x / 20fps = 0.5 s sim per frame
    frame_times = np.arange(t0, t1 + 1e-6, dt_sim)
    if frame_times.size < 2:
        frame_times = np.array([t0, t1])

    has_ffmpeg = shutil.which("ffmpeg") is not None
    out_path = run_dir / ("replay.mp4" if has_ffmpeg else "replay.gif")

    ffmpeg_proc = None
    gif_frames: list[Image.Image] = []
    if has_ffmpeg:
        ffmpeg_proc = subprocess.Popen(
            [
                "ffmpeg", "-y", "-loglevel", "error",
                "-f", "rawvideo", "-vcodec", "rawvideo",
                "-pix_fmt", "rgb24", "-s", f"{img_w}x{img_h}",
                "-r", str(fps), "-i", "-",
                "-c:v", "libx264", "-preset", "fast", "-crf", "22",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(out_path),
            ],
            stdin=subprocess.PIPE,
       )

    trail_pts: list[tuple[int, int]] = []
    last_gt_idx = 0

    try:
        for ft in frame_times:
            idx = int(np.searchsorted(gt_t, ft, side="right")) - 1
            idx = max(0, min(int(gt_t.size - 1), idx))

            # Advance trail
            for k in range(last_gt_idx, idx + 1, max(1, (idx - last_gt_idx) // 8 + 1)):
                pt = world_to_px(float(gt_x[k]), float(gt_y[k]))
                if not trail_pts or abs(pt[0] - trail_pts[-1][0]) + abs(pt[1] - trail_pts[-1][1]) >= 2:
                    trail_pts.append(pt)
            last_gt_idx = idx

            frame = Image.new("RGB", (img_w, img_h), (24, 24, 28))
            frame.paste(base_pil, (0, 44))
            draw = ImageDraw.Draw(frame)

            # Draw all goals
            cur_g = int(gt_goal_idx[idx])
            for gi in range(goals_world.shape[0]):
                gx, gy = float(goals_world[gi, 0]), float(goals_world[gi, 1])
                px, py = world_to_px(gx, gy)
                is_cur = (gi + 1) == cur_g
                r = 6 if is_cur else 4
                col = (255, 165, 0) if is_cur else (120, 180, 120)
                draw.ellipse((px - r, py - r, px + r, py + r), fill=col, outline=(0, 0, 0))
                draw.text((px + 6, py - 6), f"G{gi + 1}", fill=(20, 20, 20))

            # Draw latest global plan
            if plans_t.size > 0:
                pidx = int(np.searchsorted(plans_t, ft, side="right")) - 1
                if pidx >= 0:
                    s0 = int(plans_offsets[pidx])
                    s1 = int(plans_offsets[pidx + 1])
                    if s1 - s0 >= 2:
                        p_pts = [world_to_px(float(plans_xy[j, 0]), float(plans_xy[j, 1])) for j in range(s0, s1)]
                        draw.line(p_pts, fill=(0, 190, 60), width=2)

            # Draw trail
            if len(trail_pts) >= 2:
                draw.line(trail_pts, fill=(30, 110, 220), width=2)

            # Draw true rotated footprint
            rx, ry, ryaw = float(gt_x[idx]), float(gt_y[idx]), float(gt_yaw[idx])
            touch = bool(gt_touch[idx])
            clr_mm = float(gt_clr_mm[idx])
            poly_px = [world_to_px(wx, wy) for wx, wy in _footprint_poly_world(rx, ry, ryaw, half_l, half_w)]
            fill_c = (230, 40, 40) if touch else (0, 180, 230)
            draw.polygon(poly_px, fill=fill_c, outline=(0, 0, 0))
            # Heading arrow
            c_px = world_to_px(rx, ry)
            h_px = world_to_px(rx + 0.45 * math.cos(ryaw), ry + 0.45 * math.sin(ryaw))
            draw.line([c_px, h_px], fill=(255, 255, 0), width=2)

            # Lookup 10 Hz cmd_vel & recovery count
            v_val, w_val, rec_val = 0.0, 0.0, 0
            if trace_t.size > 0:
                tidx = max(0, min(int(trace_t.size - 1), int(np.searchsorted(trace_t, ft, side="right")) - 1))
                v_val = float(trace_v[tidx])
                w_val = float(trace_w[tidx])
                rec_val = int(trace_recov[tidx])

            touch_txt = "TOUCH!" if touch else "ok"
            header = (
                f"{world_id}_s{world_seed} [{controller}] {speed_x:.0f}x | "
                f"t={ft - t0:6.1f}s | G{cur_g}/{goals_world.shape[0]} | "
                f"v={v_val:+.2f} w={w_val:+.2f} | recov={rec_val} | "
                f"clr={clr_mm:5.0f}mm [{touch_txt}]"
           )
            draw.text((10, 14), header, fill=(255, 90, 90) if touch else (240, 240, 240))

            if ffmpeg_proc is not None and ffmpeg_proc.stdin is not None:
                ffmpeg_proc.stdin.write(frame.tobytes())
            else:
                gif_frames.append(frame)

        if ffmpeg_proc is not None:
            assert ffmpeg_proc.stdin is not None
            ffmpeg_proc.stdin.close()
            rc = ffmpeg_proc.wait(timeout=30)
            if rc != 0:
                raise RuntimeError(f"ffmpeg exited with code {rc}")
        elif gif_frames:
            gif_frames[0].save(
                out_path,
                save_all=True,
                append_images=gif_frames[1:],
                duration=int(round(1000.0 / fps)),
                loop=0,
           )
    finally:
        if ffmpeg_proc is not None and ffmpeg_proc.poll() is None:
            ffmpeg_proc.kill()

    return out_path


def main() -> int:
    parser = argparse.ArgumentParser(description="Render 10x top-down replay MP4 from a nav_test.py run dir.")
    parser.add_argument("run_dir", type=Path, help="Run directory containing replay.npz")
    parser.add_argument("--speed", type=float, default=10.0, help="Playback speedup factor (default 10x)")
    parser.add_argument("--fps", type=int, default=20, help="Output video FPS (default 20)")
    args = parser.parse_args()
    out = render_replay(args.run_dir.resolve(), speed_x=args.speed, fps=args.fps)
    print(f"REPLAY_OK: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
