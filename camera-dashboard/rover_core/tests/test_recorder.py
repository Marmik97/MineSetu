"""The rover's recorder: SD-card files, live dashboard, and the 3D map made from a recording.
The camera is a video file and the ESP32 is a small TCP server speaking the real protocol."""
import csv
import json
import math
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

from rover_core.protocol import encode
from rover_core.recorder import SENSORS, SYSTEM_FIELDS, VIDEO, DrivenMap, Recording

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))


def rows(p):
    return list(csv.DictReader(open(p)))


def wait(cond, s=15):
    end = time.time() + s
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


class FakeEsp32:
    """Drives straight at 0.5 m/s once a motor command arrives; -1 / -99 mean "no reading"."""

    def __init__(self):
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.url = f"socket://127.0.0.1:{self.srv.getsockname()[1]}"
        self.got = b""
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        c, _ = self.srv.accept()
        c.settimeout(0.02)
        i = 0
        try:
            while True:
                try:
                    self.got += c.recv(1000)
                except socket.timeout:
                    pass
                i += 1
                c.sendall(encode("E", i * 20, i * 33, i * 33))
                if i % 5 == 0:
                    c.sendall(encode("S", i * 20, 0.25, 7.0, 20.8, -1.0, -1.0, -99.0, 55.0) + encode("H", i * 20, 4))
                if i % 7 == 0:
                    c.sendall(b"garbage*00\n" + encode("I", i * 20, 90.0))
        except OSError:
            pass


def test_driven_map_grows():
    m = DrivenMap()
    m.add(0, 0)
    m.add(55.0, -3.0)
    i = m.info
    assert m.grid.shape == (i.height, i.width)
    for x, y in ((0, 0), (55.0, -3.0)):
        assert m.grid[int((y - i.origin_y) / i.resolution), int((x - i.origin_x) / i.resolution)] == 0
    assert (m.grid == 100).sum() == 0           # never invents a wall


def test_two_runs_in_the_same_second_stay_apart(tmp_path):
    a, b = (Recording(tmp_path, "run", 10, {}) for _ in range(2))
    assert a.dir != b.dir
    a.stop(), b.stop()


def test_full_card_stops_video_but_not_sensors(tmp_path):
    r = Recording(tmp_path, "run", 10, {}, min_free_gb=1.0)
    img = np.zeros((48, 64, 3), np.uint8)
    r.frame(time.monotonic(), img)
    assert wait(lambda: r.frames == 1)
    r.system(time.monotonic(), {**dict.fromkeys(SYSTEM_FIELDS), "disk_free_gb": 0.5})
    r.frame(time.monotonic(), img)
    r.sensors(time.monotonic(), {"ch4_pct": 0.1}, (0, 0, 0), {})
    r.stop()
    assert r.frames == 1 and "almost full" in json.loads((r.dir / "mission.json").read_text())["recording"]["problem"]
    assert len(rows(r.dir / SENSORS)) == 1


def test_files_survive_a_power_cut(tmp_path):
    code = f"""
import sys, os, time, numpy as np
sys.path.insert(0, {str(REPO / 'rover_core')!r})
from rover_core.recorder import Recording
r = Recording({str(tmp_path)!r}, "cut", 15, {{}})
rng = np.random.default_rng(0); base = rng.integers(0, 255, (500, 700, 3), np.uint8)
for i in range(400):
    r.frame(time.monotonic(), base[i % 20:i % 20 + 480, i % 60:i % 60 + 640].copy())
    r.sensors(time.monotonic(), {{"co_ppm": float(i)}}, (0, 0, 0), {{}})
    while r._q.qsize() > 20: time.sleep(.005)
while r.frames < 400: time.sleep(.01)
os._exit(9)
"""
    subprocess.run([sys.executable, "-c", code], timeout=60)
    d = next(tmp_path.iterdir())
    assert len(rows(d / SENSORS)) == 400
    cap, n = cv2.VideoCapture(str(d / VIDEO)), 0
    while cap.read()[0]:
        n += 1
    assert n > 300                              # the last seconds may be lost, not the run


@pytest.fixture(scope="module")
def rover(tmp_path_factory):
    """One live session: connect, record, drive, stop."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient
    tmp = tmp_path_factory.mktemp("rover")
    clip = tmp / "clip.mp4"
    subprocess.run([sys.executable, str(REPO / "scripts" / "make_sample_video.py"), "--out", str(clip)],
                   check=True, capture_output=True)
    esp = FakeEsp32()
    keep = dict(os.environ)
    os.environ.update(CAMERA_SOURCE=str(clip), ESP32_PORT=esp.url, CAMERA_FPS="30", CAMERA_HFOV_DEG="66", MIN_FREE_GB="0.01",
                      WHEEL_RADIUS_M="0.0625", WHEEL_BASE_M="0.36", TICKS_PER_REV="1320")
    from dashboard.server import create_app
    app = create_app(str(tmp / "missions"), live=True)
    yield TestClient(app), app.state.bridge, esp, tmp / "missions", clip
    app.state.bridge.close()
    os.environ.clear()
    os.environ.update(keep)


def test_live_session(rover):
    c, b, esp, root, clip = rover
    cmd = lambda a, arg="": c.post("/api/live/cmd", json={"action": a, "arg": arg})      # noqa: E731
    cfg = c.get("/api/config").json()
    assert cfg["live"] and not cfg["can_explore"] and not cfg["can_upload"]
    assert cmd("explore_start").status_code == 400      # no self-driving, and it says so
    assert wait(lambda: b.camera_jpg and b.env and b.pose)

    assert cmd("mission_start", "North drift").status_code == 200
    cap = cv2.VideoCapture(str(clip))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    with c.websocket_connect("/ws/live") as ws:
        ws.send_json({"type": "teleop", "v": 0.2, "w": 0.0})
        assert wait(lambda: b"M,0.2000,0.2000" in esp.got)
        s = ws.receive_json()
        assert s["mission"]["active"] and s["rover"]["esp32_alive"] and s["env"]["ch4_pct"] == 0.25
    assert c.get("/api/live/map.png").status_code == 200

    cmd("estop")
    assert wait(lambda: b"X*" in esp.got)
    time.sleep(0.2)
    at = len(esp.got)
    b.teleop(0.3, 0)                                    # pad still held: must not release the stop
    time.sleep(0.4)
    assert b"M," not in esp.got[at:] and b"X*" in esp.got[at:]
    cmd("estop_release")

    assert wait(lambda: b.rec.frames > n + 10, 60)      # at least one whole pass of the clip
    assert wait(lambda: b.detections, 10)
    cmd("mission_stop")
    d = next(p for p in root.iterdir() if "North" in p.name)
    meta = json.loads((d / "mission.json").read_text())
    assert meta["ended"] and meta["recording"]["frames"] > n
    fr, se, sy = rows(d / "video_frames.csv"), rows(d / "sensors.csv"), rows(d / "system.csv")
    assert len(fr) == meta["recording"]["frames"] and len(sy) >= 2
    for r in (fr, se, sy):
        t = [float(x["t"]) for x in r]
        assert t == sorted(t) and abs(t[0] - time.time()) < 120 and r[0]["timestamp"][:2] == "20"
    assert se[0]["temp_c"] == "" and se[0]["pm25"] == "" and se[0]["co_ppm"] == "7.0"   # no reading is blank, not -99
    assert se[0]["sensor_fault"] == "1" and float(sy[0]["disk_free_gb"]) > 0
    cap = cv2.VideoCapture(str(d / VIDEO))
    assert sum(1 for _ in iter(lambda: cap.read()[0], False)) == len(fr)
    path = rows(d / "path.csv")
    want = 33 / 1320 * 2 * math.pi * 0.0625             # metres per encoder frame
    ticks = (int(se[-1]["ticks_left"]) - int(se[0]["ticks_left"])) / 33
    assert float(se[-1]["x"]) - float(se[0]["x"]) == pytest.approx(ticks * want, rel=0.02) and len(path) > 2


def test_recording_becomes_a_map_with_gas(rover):
    from fastapi.testclient import TestClient
    from dashboard.server import create_app
    _, _, _, root, clip = rover
    c = TestClient(create_app(str(root), live=False))
    rec = next(m for m in c.get("/api/missions").json() if m.get("recording"))
    # keep one pass of the looping test camera
    d = root / rec["id"]
    cap = cv2.VideoCapture(str(clip))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    start = int(cap.get(cv2.CAP_PROP_POS_FRAMES))
    first = cap.read()[1]
    v, best, errs = cv2.VideoCapture(str(d / VIDEO)), 0, []
    frames = []
    while (f := v.read())[0]:
        frames.append(f[1])
        errs.append(float(np.abs(cv2.resize(f[1], (64, 36)).astype(int) - cv2.resize(first, (64, 36))).mean()))
    best = int(np.argmin(errs[1:])) + 1 if len(errs) > n + 5 else start
    v.release()
    keep = frames[best:best + n]
    w = cv2.VideoWriter(str(d / VIDEO), cv2.VideoWriter_fourcc(*"mp4v"), 30, keep[0].shape[1::-1])
    for f in keep:
        w.write(f)
    w.release()
    lines = (d / "video_frames.csv").read_text().splitlines()
    (d / "video_frames.csv").write_text("\n".join([lines[0], *lines[1 + best:1 + best + len(keep)]]) + "\n")

    one = c.get(f"/api/missions/{rec['id']}").json()
    assert VIDEO in one["files"] and "sensors.csv" in one["files"]
    before = (d / VIDEO).stat().st_size
    url, q = f"/api/missions/{rec['id']}/map", {"hfov": 66, "camera_height": 1.2, "cracks": False, "title": "North 3D"}
    assert c.post(url, params=q).status_code == 400                                  # header missing
    assert c.post(url, params=q, headers={"X-Upload": "1"}).json()["state"] == "running"
    assert wait(lambda: c.get("/api/video").json()["state"] != "running", 120)
    j = c.get("/api/video").json()
    assert j["state"] == "done", j
    m = c.get(f"/api/missions/{j['mission']}").json()
    assert m["has_voxels"] and m["env"] and m["env"][0]["ch4_pct"] == 0.25
    assert max(e["x"] for e in m["env"]) - min(e["x"] for e in m["env"]) > 1          # readings spread along the route
    assert abs(m["meta"]["started"] - rec["started"]) < 1 and (d / VIDEO).stat().st_size == before
    rep = c.get(f"/api/missions/{rec['id']}/report.json").json()
    assert rep["health"]["available"] and c.get(f"/api/missions/{rec['id']}/report").status_code == 200
