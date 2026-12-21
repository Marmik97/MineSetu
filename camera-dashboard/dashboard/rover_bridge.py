"""Live side of the dashboard, on the Raspberry Pi: reads the USB camera and the ESP32
directly and records to the SD card. Imported only with --live.

Same interface as replay_bridge.ReplayBridge. There is no self-driving here: the rover is
driven by hand, and nothing stops it before an obstacle.
"""
import base64
import math
import os
import threading
import time
from collections import deque
from pathlib import Path

import cv2

from rover_core.crack_metrics import measure
from rover_core.env import resolve_repo_path
from rover_core.protocol import (DiffDriveOdometry, EncoderFrame, HeadingFrame, HeartbeatFrame, LineBuffer,
                                 SensorFrame, encode_estop, encode_motor, twist_to_wheels)
from rover_core.recorder import DrivenMap, Recording, system_stats
from rover_core.safety import assess

SEVERITY = ["unknown", "minor", "moderate", "severe"]
MAX_WHEEL_MPS = 0.6                       # same as the firmware


def env(key, default):
    return type(default)(os.getenv(key) or default)


def find_esp32() -> str:
    for p in (Path("/dev/esp32"), *sorted(Path("/dev").glob("ttyUSB*")), *sorted(Path("/dev").glob("ttyACM*"))):
        if p.exists():
            return str(p)
    return ""


class RoverBridge:
    def __init__(self, missions_root, autorecord=False):
        self.root = missions_root
        self.lock = threading.Lock()                # the map, and starting / stopping a recording
        self.rec = None
        self.map_version = 0
        self.map = DrivenMap()
        self.pose = None
        self.trail = deque(maxlen=4000)
        self.env, self.env_hist = None, deque(maxlen=600)
        self.detections = deque(maxlen=50)
        self.camera_jpg, self.camera_t = None, 0.0
        self.estop = False
        self.flags, self.heading, self.system = {}, None, {}
        self.alive_t = 0.0
        self.crack_note = ""
        self._cmd = (0.0, 0.0, -1e9)                # v, w, when
        self._latest = None                         # newest camera frame, for the crack finder
        self._ser = None
        self._ser_lock = threading.Lock()
        self._stop = threading.Event()
        self.fps = env("CAMERA_FPS", 15.0)
        self.base = env("WHEEL_BASE_M", 0.36)
        self.odom = DiffDriveOdometry(env("WHEEL_RADIUS_M", 0.0625), self.base, env("TICKS_PER_REV", 1320))
        Path(self.root).mkdir(parents=True, exist_ok=True)
        if autorecord:
            self.start_recording("auto")
        for f in (self._camera, self._esp32, self._health, self._cracks):
            threading.Thread(target=f, daemon=True).start()

    @property
    def grid(self):
        return self.map.grid if self.pose else None

    # ---------------------------------------------------------------- recording
    def start_recording(self, name=""):
        with self.lock:
            if self.rec:
                return
            self.odom = DiffDriveOdometry(self.odom.wheel_radius, self.base, self.odom.ticks_per_rev)
            self.trail.clear()
            self.detections.clear()
            self.rec = Recording(self.root, name or "rover", self.fps, {
                "hfov_deg": env("CAMERA_HFOV_DEG", 66.0), "position_from": "wheel encoders"},
                env("MIN_FREE_GB", 1.0))
            self.map = self.rec.map                 # a new run starts at its own (0, 0)
            self.pose = None
            self.map_version += 1

    def stop_recording(self):
        with self.lock:
            rec, self.rec = self.rec, None
            self.map = DrivenMap() if rec else self.map
        if rec:
            rec.stop()

    def close(self):
        self._stop.set()
        self._write(encode_motor(0.0, 0.0))
        self.stop_recording()

    # ---------------------------------------------------------------- camera
    def _open_camera(self, src):
        is_file = not src.isdigit() and Path(src).is_file()
        if src.isdigit() and os.name == "posix":
            cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
        else:
            cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
        if not is_file:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))     # raw video does not fit USB 2
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, env("CAMERA_WIDTH", 1280))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, env("CAMERA_HEIGHT", 800))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                               # old frames get wrong times
        return cap, is_file

    def _camera(self):
        src = env("CAMERA_SOURCE", "0")             # number, /dev/video..., or a video file for a bench test
        last = last_preview = -1e9
        while not self._stop.is_set():
            cap, is_file = self._open_camera(src)
            while cap.isOpened() and not self._stop.is_set():
                if is_file:
                    time.sleep(max(0.0, last + 1 / self.fps - time.monotonic()))
                if not cap.grab():
                    break
                now = time.monotonic()
                if now - last < 0.9 / self.fps and not is_file:
                    continue                        # the camera is faster than we record
                ok, img = cap.retrieve()
                if not ok:
                    break
                last = now
                self._latest = (now, img)
                if rec := self.rec:
                    rec.frame(now, img)
                if now - last_preview > 0.2:
                    last_preview = now
                    small = cv2.resize(img, (960, round(960 * img.shape[0] / img.shape[1]))) if img.shape[1] > 960 else img
                    self.camera_jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
                    self.camera_t = time.time()
            cap.release()
            self._stop.wait(0.1 if is_file else 2)       # unplugged: keep trying

    def _cracks(self):
        every = env("CRACK_EVERY_S", 2.0)
        if every <= 0:
            self.crack_note = "Crack finder off"
            return
        model = resolve_repo_path(env("CRACK_MODEL", "models/crack_seg.onnx"))
        try:
            from rover_core.segmenter import CrackSegmenter, draw
            det = CrackSegmenter(model, conf=env("CRACK_CONF", 0.35), threads=2)
        except Exception as e:                      # no model must never stop the recording
            print(f"crack finder off: {e}")
            self.crack_note = "Crack finder off: its model could not be loaded"
            return
        hfov, seen, last = env("CAMERA_HFOV_DEG", 66.0), None, (-1e9, None)
        while not self._stop.wait(every):
            if self._latest is None or self._latest is seen:
                continue
            seen = self._latest
            mono, img = seen
            found = det(img)
            pose = self.pose or (0.0, 0.0, 0.0)
            if not found or (mono - last[0] < 10 and math.dist(last[1][:2], pose[:2]) < 0.5):
                continue                            # nothing, or still looking at the same wall
            last = (mono, pose)
            metrics = [measure(d.mask, None) for d in found]
            overlay = draw(img, found, metrics)
            rec_d = {"model": Path(model).name, "robot_pose": [round(v, 4) for v in pose],
                     "image_size": [img.shape[1], img.shape[0]], "hfov_deg": hfov,
                     # one camera cannot tell how far the wall is: no place on the map, no millimetres
                     "cracks": [{"label": d.label, "score": round(float(d.score), 3), "box": [int(b) for b in d.box],
                                 "range_m": None, "world_xy": None, "metrics": m.as_dict()}
                                for d, m in zip(found, metrics)],
                     "worst_severity": max((m.severity for m in metrics), key=SEVERITY.index)}
            if rec := self.rec:
                rec.crack(mono, img, overlay, rec_d)
            jpg = cv2.imencode(".jpg", overlay, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            self.detections.appendleft({"t": time.time(), **rec_d, "overlay_jpg_b64": base64.b64encode(jpg).decode()})

    # ---------------------------------------------------------------- ESP32
    def _write(self, data: bytes):
        with self._ser_lock:
            if self._ser:
                try:
                    self._ser.write(data)
                except Exception:                   # the reader notices and reconnects
                    pass

    def _esp32(self):
        import serial
        while not self._stop.is_set():
            port = env("ESP32_PORT", "") or find_esp32()
            try:
                if not port:
                    raise serial.SerialException("no ESP32 on USB")
                ser = serial.serial_for_url(port, baudrate=115200, timeout=0.05, write_timeout=0.5)
            except (serial.SerialException, OSError, ValueError):
                self._stop.wait(2)
                continue
            with self._ser_lock:
                self._ser = ser
            buf, next_cmd = LineBuffer(), 0.0
            try:
                while not self._stop.is_set():
                    for f in buf.feed(ser.read(max(1, ser.in_waiting))):
                        self._frame(f)
                    if time.monotonic() >= next_cmd:
                        next_cmd = time.monotonic() + 0.1
                        self._drive()
            except (serial.SerialException, OSError):
                pass
            finally:
                with self._ser_lock:
                    self._ser = None
                ser.close()

    def _drive(self):
        """Repeated 10 times a second; the firmware stops the motors 0.5 s after the last one."""
        v, w, t = self._cmd
        if self.estop:                              # a motor command would release the firmware's stop
            self._write(encode_estop())
        elif time.monotonic() - t < 0.4:
            self._write(encode_motor(*twist_to_wheels(v, w, self.base, MAX_WHEEL_MPS)))

    def _frame(self, f):
        now = time.monotonic()
        self.alive_t = now
        if isinstance(f, EncoderFrame):
            self.odom.update(f)
            self._ticks = (f.ticks_left, f.ticks_right)
            p = (self.odom.x, self.odom.y, self.odom.yaw)
            if now - getattr(self, "_pose_t", -1e9) < 0.5 and self.pose:
                self.pose = p
                return
            self._pose_t, self.pose = now, p
            rec = self.rec
            with self.lock:
                if rec:
                    rec.pose(now, p)                # draws on the same map
                else:
                    self.map.add(*p[:2])
            if not self.trail or math.dist(self.trail[-1], p[:2]) > 0.1:
                self.trail.append((round(p[0], 2), round(p[1], 2)))
                self.map_version += 1
        elif isinstance(f, SensorFrame):
            r = {k: (None if v == (-99 if k == "temp_c" else -1) else v)      # the firmware's "no reading"
                 for k, v in f.as_dict().items() if k != "t_ms"}
            self.env = {"t": time.time(), **r, "levels": assess(r)}
            self.env_hist.append(self.env)
            if rec := self.rec:
                ticks = getattr(self, "_ticks", (None, None))
                rec.sensors(now, r, self.pose or (0.0, 0.0, 0.0),
                            {"heading_deg": self.heading, "ticks_left": ticks[0], "ticks_right": ticks[1], **self.flags})
        elif isinstance(f, HeadingFrame):
            self.heading = f.heading_deg
        elif isinstance(f, HeartbeatFrame):
            self.flags = f.flags

    # ---------------------------------------------------------------- the Pi itself
    def _health(self):
        while not self._stop.wait(2):
            try:
                self.system = system_stats(self.root)
                if rec := self.rec:
                    rec.system(time.monotonic(), self.system)
            except Exception as e:
                print(f"system stats: {e}")

    # ---------------------------------------------------------------- dashboard
    def command(self, action: str, arg: str = ""):
        if action == "estop":
            self.estop = True
            self._write(encode_estop())
        elif action == "estop_release":
            self._cmd = (0.0, 0.0, time.monotonic())        # released, but standing still
            self.estop = False
        elif action == "mission_start":
            self.start_recording(arg.strip()[:80])
        elif action == "mission_stop":
            self.stop_recording()
        else:
            return False
        return True

    def teleop(self, v, w):
        self._cmd = (max(-0.4, min(0.4, float(v))), max(-1.2, min(1.2, float(w))), time.monotonic())

    def snapshot(self):
        rec, now = self.rec, time.monotonic()
        mission = {"active": False}
        if rec:
            mission = {"active": True, "id": rec.dir.name, "name": rec.mw.meta["name"], "elapsed_s": round(now - rec.mono0),
                       "detections": rec.mw.n_det, "frames": rec.frames, "dropped": rec.dropped,
                       "distance_m": round(rec.distance, 1), "problem": rec.info["problem"]}
        driving = not self.estop and now - self._cmd[2] < 0.4 and any(self._cmd[:2])
        return {
            "t": time.time(), "pose": self.pose, "trail": list(self.trail)[-1500:], "scan": [],
            "env": self.env, "env_hist": list(self.env_hist)[-240:], "explore": {}, "mission": mission,
            "rover": {**self.flags, "esp32_alive": now - self.alive_t < 2 and self.alive_t > 0, "estop": self.estop,
                      "cmd_source": "teleop" if driving else "idle", "note": self.crack_note},
            "system": self.system, "map_version": self.map_version,
            "map_info": dict(self.map.info.__dict__) if self.pose else None,
            "camera_age": time.time() - self.camera_t if self.camera_t else None,
            "detections": [{k: v for k, v in d.items() if k != "overlay_jpg_b64"} for d in list(self.detections)[:20]],
        }


def start(missions_root, autorecord=False):
    return RoverBridge(missions_root, autorecord)
