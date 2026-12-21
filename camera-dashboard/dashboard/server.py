



"""Operator dashboard.

Live mode (on the rover's Raspberry Pi; records to the SD card):
    python3 -m dashboard.server --live --missions missions [--record]
Review mode (any laptop, after copying the missions folder off the rover):
    python3 -m dashboard.server --missions ./missions
Open http://<host>:8080
"""
import argparse
import asyncio
import base64
import json
import os
import signal
import sys
from pathlib import Path

import cv2
import numpy as np
import uvicorn
import yaml
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "rover_core"))
from rover_core.mapdiff import PlanSpec, compare        # noqa: E402
from rover_core.mission import MissionReader, list_plans, plan_dir  # noqa: E402
from rover_core.recorder import FRAMES, SENSORS, SYSTEM, VIDEO  # noqa: E402
from rover_core.safety import DEFAULT_LIMITS             # noqa: E402
from rover_core.skeleton3d import occupancy_skeleton_segments  # noqa: E402
from rover_core.debrief import write_report_bundle       # noqa: E402
from rover_core.debrief_html import render_html           # noqa: E402
from rover_core.env import load_env                       # noqa: E402

load_env(ROOT)

UNKNOWN_RGB, FREE_RGB, OCC_RGB = (16, 16, 18), (58, 58, 65), (232, 232, 234)     # app.js looks for UNKNOWN_RGB


def render_grid(grid: np.ndarray) -> bytes:
    img = np.empty(grid.shape + (3,), np.uint8)
    img[:] = UNKNOWN_RGB
    img[(grid >= 0) & (grid < 50)] = FREE_RGB
    img[grid >= 50] = OCC_RGB
    img = np.flipud(img)[..., ::-1]          # map row 0 is bottom; RGB->BGR for imencode
    return cv2.imencode(".png", img)[1].tobytes()


NO_CACHE = {"Cache-Control": "no-cache"}     # browsers must check for updates, or a page is half old, half new


class FreshStaticFiles(StaticFiles):
    def file_response(self, *args, **kwargs):
        res = super().file_response(*args, **kwargs)
        res.headers.update(NO_CACHE)
        return res


def create_app(missions_root: str, live: bool, default_plan: str = "", replay: str = "", speed: float = 4.0,
               autorecord: bool = False):
    app = FastAPI(title="RAW mine rover")
    bridge = None
    sys.path.insert(0, str(ROOT.parent))
    if replay:
        from dashboard import replay_bridge
        bridge = replay_bridge.start(replay, speed)
        live = True
    elif live:
        from dashboard import rover_bridge
        bridge = rover_bridge.start(missions_root, autorecord)
    app.state.bridge = bridge
    cache = {"map_version": -1, "png": None}
    from dashboard.video_jobs import MAX_BYTES, VIDEO_TYPES, VideoJobs
    videos = VideoJobs(missions_root)
    can_upload = bool(replay) or not live       # never load the rover's own computer while it drives

    # ------------------------------------------------------------------ common
    @app.get("/")
    def index():
        return FileResponse(ROOT / "static" / "index.html", headers=NO_CACHE)

    @app.get("/api/config")
    def config():
        return {"live": live, "replay": bool(replay), "limits": DEFAULT_LIMITS, "missions_root": str(missions_root),
                "can_upload": can_upload, "can_explore": bool(replay), "default_hfov": float(os.getenv("CAMERA_HFOV_DEG", "66.0"))}

    # ------------------------------------------------------------------ live
    if live:
        @app.get("/api/live/map.png")
        def live_map():
            with bridge.lock:
                if bridge.grid is None:
                    raise HTTPException(404, "no map yet")
                if cache["map_version"] != bridge.map_version:
                    cache["png"], cache["map_version"] = render_grid(bridge.grid), bridge.map_version
            return Response(cache["png"], media_type="image/png", headers={"Cache-Control": "no-store"})

        @app.get("/api/live/camera.mjpg")
        async def camera():
            async def gen():
                last = None
                while True:
                    jpg = bridge.camera_jpg
                    if jpg is not None and jpg is not last:
                        last = jpg
                        yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                    await asyncio.sleep(0.1)
            return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")

        @app.get("/api/live/detection/{idx}.jpg")
        def live_det(idx: int):
            dets = list(bridge.detections)
            if idx >= len(dets) or not dets[idx].get("overlay_jpg_b64"):
                raise HTTPException(404)
            return Response(base64.b64decode(dets[idx]["overlay_jpg_b64"]), media_type="image/jpeg")

        @app.post("/api/live/cmd")
        def live_cmd(body: dict):
            if not bridge.command(body.get("action", ""), body.get("arg", "")):
                raise HTTPException(400, "unknown action")
            return {"ok": True}

        @app.websocket("/ws/live")
        async def ws_live(ws: WebSocket):
            await ws.accept()

            async def rx():
                while True:
                    m = json.loads(await ws.receive_text())
                    if m.get("type") == "teleop":
                        bridge.teleop(m.get("v", 0.0), m.get("w", 0.0))
            task = asyncio.create_task(rx())
            try:
                while not task.done():
                    await ws.send_text(json.dumps(bridge.snapshot(), default=float))
                    await asyncio.sleep(0.25)
            except (WebSocketDisconnect, RuntimeError):
                pass
            finally:
                task.cancel()

    # ------------------------------------------------------------------ video upload
    def map_args(req, hfov, camera_height, path_length, cracks):
        if not can_upload:
            raise HTTPException(403, "video mapping is off while connected to the rover; use a laptop")
        if req.headers.get("x-upload") != "1":
            raise HTTPException(400, "missing X-Upload header")
        if not 10 < hfov < 170 or not 0 <= camera_height < 100 or not 0 <= path_length < 100000:
            raise HTTPException(400, "the measurement or lens angle is out of range")
        if camera_height and path_length:
            raise HTTPException(400, "give one measurement, not two")
        return ["--hfov", str(hfov), *(["--camera-height", str(camera_height)] if camera_height else []),
                *(["--path-length", str(path_length)] if path_length else []), *([] if cracks else ["--no-cracks"])]

    @app.post("/api/video")
    async def upload_video(req: Request, name: str, hfov: float, camera_height: float = 0.0,
                           path_length: float = 0.0, cracks: bool = True, title: str = ""):
        """The request body is the raw video file. The X-Upload header stops other web
        pages from posting here through the operator's browser."""
        args = map_args(req, hfov, camera_height, path_length, cracks)
        if Path(name).suffix.lower() not in VIDEO_TYPES:
            raise HTTPException(400, "not a video file (" + ", ".join(sorted(VIDEO_TYPES)) + ")")
        out = videos.claim(Path(name.replace("\\", "/")).name, title.strip()[:80])
        if out is None:
            raise HTTPException(409, "another video is being processed; wait for it or cancel it")
        size, ok = 0, False
        try:
            with open(out, "wb") as f:
                async for chunk in req.stream():
                    size += len(chunk)
                    if size > MAX_BYTES:
                        raise HTTPException(413, "the video is larger than 2 GB")
                    await asyncio.to_thread(f.write, chunk)
            if not size:
                raise HTTPException(400, "the file is empty")
            ok = True
        finally:
            if not ok:                          # too big, or the browser went away
                out.unlink(missing_ok=True)
                videos.fail("the upload did not finish")
        await asyncio.to_thread(videos.start, out, args)
        return videos.job

    @app.get("/api/video")
    def video_job():
        return videos.job

    @app.post("/api/video/cancel")
    def cancel_video():
        return {"ok": videos.cancel()}

    # ------------------------------------------------------------------ review
    def mission_dir(mid: str) -> Path:
        p = (Path(missions_root) / mid).resolve()
        if Path(missions_root).resolve() not in p.parents or not (p / "mission.json").exists():
            raise HTTPException(404, "mission not found")
        return p

    @app.get("/api/missions")
    def missions():
        out = []
        for p in MissionReader.list(missions_root):
            try:
                m = json.loads((p / "mission.json").read_text())
            except ValueError:
                continue
            out.append({"id": p.name, **m})
        return out

    @app.get("/api/missions/{mid}")
    def mission(mid: str):
        d = mission_dir(mid)
        r = MissionReader(d)
        grid, info = r.map()
        plans, comparisons = [], {}
        for name, sheet_dir in list_plans(d):
            spec_d = yaml.safe_load((sheet_dir / "plan.yaml").read_text())
            rel = sheet_dir.relative_to(d)
            img_rel = spec_d["image"] if rel == Path(".") else str(rel / spec_d["image"])
            plans.append({"name": name, **spec_d, "image": img_rel if spec_d.get("image") else None})
            cmp_json = sheet_dir / "comparison.json"
            if cmp_json.exists():
                comparisons[name] = json.loads(cmp_json.read_text())
        return {"id": mid, "meta": r.meta, "path": r.path(), "env": r.env(), "detections": r.detections(),
                "map_info": info and info.__dict__, "has_voxels": (d / "voxels.json").is_file(),
                "files": [n for n in (VIDEO, SENSORS, SYSTEM, FRAMES) if (d / n).is_file()],
                "max_cpu_temp_c": max((s["cpu_temp_c"] for s in r.system() if isinstance(s.get("cpu_temp_c"), float)), default=None),
                "plans": plans, "comparisons": comparisons}

    @app.post("/api/missions/{mid}/map")
    def map_recording(mid: str, req: Request, hfov: float, camera_height: float = 0.0,
                      path_length: float = 0.0, cracks: bool = True, title: str = ""):
        """Make a 3D map mission from a run the rover recorded. The recording itself is kept as it is."""
        args, d = map_args(req, hfov, camera_height, path_length, cracks), mission_dir(mid)
        if not (d / VIDEO).is_file():
            raise HTTPException(400, "this mission has no recorded video")
        if videos.claim(VIDEO, title.strip()[:80] or f"{mid} 3D") is None:
            raise HTTPException(409, "another video is being processed; wait for it or cancel it")
        videos.start(d / VIDEO, args, recording=d)
        return videos.job

    @app.get("/api/missions/{mid}/map.png")
    def mission_map(mid: str):
        grid, _ = MissionReader(mission_dir(mid)).map()
        if grid is None:
            raise HTTPException(404, "no map saved")
        return Response(render_grid(grid), media_type="image/png")

    @app.get("/api/missions/{mid}/file/{name:path}")
    def mission_file(mid: str, name: str):
        d = mission_dir(mid)
        p = (d / name).resolve()
        if d not in p.parents or not p.is_file():
            raise HTTPException(404)
        return FileResponse(p)

    @app.post("/api/missions/{mid}/compare")
    def run_compare(mid: str, body: dict):
        """body: {name?, image_b64?, resolution?, start_px?, start_yaw_deg?, tolerance_m?}
        A mine is usually surveyed on more than one sheet (per level/section),
        so `name` picks which plan sheet this compares against/saves as --
        defaults to the first sheet already stored with the mission, or
        "default" for a brand-new one. Without image_b64 that sheet's own
        stored image (or --plan) is used."""
        d = mission_dir(mid)
        r = MissionReader(d)
        grid, info = r.map()
        if grid is None:
            raise HTTPException(400, "this mission has no saved map")
        existing = dict(list_plans(d))
        name = body.get("name") or (next(iter(existing), None)) or "default"
        # new sheets always go under plans/<name>/; only a mission that already
        # has a bare, pre-multi-sheet plan.yaml at its root keeps using that.
        sheet_dir = existing.get(name) or plan_dir(d, name, create=True)
        spec_d = {}
        if (sheet_dir / "plan.yaml").exists():
            spec_d = yaml.safe_load((sheet_dir / "plan.yaml").read_text())
        elif not existing and default_plan:
            spec_d = yaml.safe_load(open(default_plan))
            spec_d["_dir"] = os.path.dirname(os.path.abspath(default_plan))
        if body.get("image_b64"):
            raw = base64.b64decode(body["image_b64"].split(",")[-1])
            plan_img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_GRAYSCALE)
            if plan_img is None:
                raise HTTPException(400, "could not read the plan image")
            cv2.imwrite(str(sheet_dir / "plan.png"), plan_img)
            spec_d["image"] = "plan.png"
            spec_d.pop("_dir", None)
        else:
            if not spec_d.get("image"):
                raise HTTPException(400, "upload the pre-blast plan image first")
            plan_img = cv2.imread(os.path.join(spec_d.get("_dir", str(sheet_dir)), spec_d["image"]), cv2.IMREAD_GRAYSCALE)
            if plan_img is None:
                raise HTTPException(400, "plan image missing")
            if "_dir" in spec_d:
                cv2.imwrite(str(sheet_dir / "plan.png"), plan_img)
                spec_d["image"] = "plan.png"
                spec_d.pop("_dir")
        for k in ("resolution", "start_px", "start_yaw_deg"):
            if body.get(k) is not None:
                spec_d[k] = body[k]
        if "resolution" not in spec_d or "start_px" not in spec_d:
            raise HTTPException(400, "need plan resolution and the rover start position on the plan")
        spec = PlanSpec(float(spec_d["resolution"]), tuple(map(float, spec_d["start_px"])),
                        float(spec_d.get("start_yaw_deg", 0.0)))
        rep, overlay, _ = compare(plan_img, spec, grid, info, tolerance_m=float(body.get("tolerance_m", 0.3)))
        cv2.imwrite(str(sheet_dir / "comparison.png"), overlay)
        out = json.loads(json.dumps(rep.as_dict(), default=float))
        out["name"] = name
        (sheet_dir / "comparison.json").write_text(json.dumps(out, indent=2))
        (sheet_dir / "plan.yaml").write_text(yaml.safe_dump(spec_d))
        return JSONResponse(out)

    @app.get("/api/missions/{mid}/report", response_class=HTMLResponse)
    def report(mid: str):
        return build_report(mission_dir(mid))

    @app.get("/api/missions/{mid}/report.json")
    def report_json(mid: str):
        d = mission_dir(mid)
        rep = write_report_bundle(d, plan_path=default_plan or None)
        return JSONResponse(json.loads(json.dumps(rep, default=str)))

    @app.get("/api/missions/{mid}/grid.json")
    def mission_grid(mid: str):
        """Compact occupancy grid for the 3D viewer -- avoids re-decoding a PNG
        pixel by pixel in JS. -1 unknown, 0 free, 100 occupied, row-major."""
        grid, info = MissionReader(mission_dir(mid)).map()
        if grid is None:
            raise HTTPException(404, "no map saved")
        return JSONResponse({
            "resolution": info.resolution, "origin_x": info.origin_x, "origin_y": info.origin_y,
            "width": info.width, "height": info.height,
            "cells_b64": base64.b64encode(grid.astype(np.int8).tobytes()).decode(),
        })

    @app.get("/api/missions/{mid}/skeleton.json")
    def mission_skeleton(mid: str):
        """Centerline of the post-blast map's free space, in world metres --
        a quicker way to read the layout than full wall geometry (see the 3D
        viewer's "Skeleton" mode)."""
        grid, info = MissionReader(mission_dir(mid)).map()
        if grid is None:
            raise HTTPException(404, "no map saved")
        segs = occupancy_skeleton_segments(grid, info)
        return JSONResponse({"segments": [[list(p0), list(p1)] for p0, p1 in segs]})

    @app.get("/api/missions/{mid}/voxels.json")
    def mission_voxels(mid: str):
        """3D colored voxel reconstruction produced by scripts/video_to_mission.py."""
        p = mission_dir(mid) / "voxels.json"
        if not p.is_file():
            raise HTTPException(404, "no 3d voxels saved for this mission")
        return FileResponse(p, media_type="application/json")

    app.mount("/static", FreshStaticFiles(directory=ROOT / "static"), name="static")
    return app


def build_report(d: Path) -> str:
    """Debrief report for the mine safety officer -- same rover_core.debrief
    data and rover_core.debrief_html renderer as scripts/make_debrief.py, so
    the live dashboard and the offline SD-card report never drift apart."""
    report = write_report_bundle(d)
    return render_html(report, d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true", help="use the camera and ESP32 on this computer (run on the rover's Pi)")
    ap.add_argument("--record", action="store_true", help="with --live: start recording at once")
    ap.add_argument("--missions", default=os.path.expanduser(os.getenv("MISSIONS_DIR", "~/missions")))
    ap.add_argument("--plan", default="", help="default pre-blast plan.yaml for comparisons")
    ap.add_argument("--replay", default="", help="play a recorded mission folder back as a live feed")
    ap.add_argument("--speed", type=float, default=float(os.getenv("REPLAY_SPEED", "4.0")), help="replay speed multiplier")
    ap.add_argument("--host", default=os.getenv("DASHBOARD_HOST", "0.0.0.0"))
    ap.add_argument("--port", type=int, default=int(os.getenv("DASHBOARD_PORT", "8080")))
    a = ap.parse_args()
    os.makedirs(a.missions, exist_ok=True)
    app = create_app(a.missions, a.live, a.plan, a.replay, a.speed, a.record)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))      # reach the `finally` on a plain kill too
    try:
        uvicorn.run(app, host=a.host, port=a.port, log_level="warning", timeout_graceful_shutdown=2)
    finally:                                    # Ctrl+C or systemctl stop: finish the recording properly
        if hasattr(app.state.bridge, "close"):
            app.state.bridge.close()


if __name__ == "__main__":
    main()
