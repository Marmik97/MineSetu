"""Uploaded videos -> missions. One at a time, in a separate process, because mapping
takes minutes of CPU and must not freeze the dashboard."""
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "video_to_mission.py"
VIDEO_TYPES = {".mp4", ".mov", ".avi", ".mkv", ".webm", ".m4v", ".3gp"}
MAX_BYTES = 2 * 1024 ** 3


class VideoJobs:
    def __init__(self, missions_root):
        self.root = Path(missions_root)
        self.lock = threading.Lock()
        self.proc = None
        self.job = {"state": "idle"}

    def claim(self, name: str, title: str = ""):
        """Reserve the single slot and return where to save the upload, or None if busy."""
        with self.lock:
            if self.job["state"] in ("uploading", "running"):
                return None
            self.job = {"state": "uploading", "name": title or Path(name).stem, "stage": "uploading", "progress": 0.0, "warnings": []}
        folder = self.root / "uploads"
        folder.mkdir(parents=True, exist_ok=True)
        stem = re.sub(r"[^\w-]+", "_", Path(name).stem).strip("_")[:60] or "video"
        return folder / f"{time.strftime('%Y%m%d_%H%M%S')}_{stem}{Path(name).suffix.lower()}"

    def fail(self, message: str):
        self.job = {**self.job, "state": "failed", "error": message}

    def start(self, video: Path, args: list, recording: Path = None):
        """recording: mission folder the video belongs to; its files are never touched."""
        cap = cv2.VideoCapture(str(video))
        fps, n = cap.get(cv2.CAP_PROP_FPS), cap.get(cv2.CAP_PROP_FRAME_COUNT)
        readable = cap.read()[0]
        cap.release()
        if not readable:
            if not recording:
                video.unlink(missing_ok=True)
            self.fail("this file could not be read as a video")
            return
        length = n / fps if fps > 0 and n > 0 else 0.0
        self.job.update(state="running", stage="following the camera", video_s=round(length, 1))
        cmd = [sys.executable, "-u", "-X", "utf8", str(SCRIPT),
               *(["--recording", str(recording)] if recording else ["--source", str(video)]), "--out", str(self.root),
               f"--name={self.job['name']}", *args]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                     encoding="utf-8", errors="replace")
        threading.Thread(target=self._watch, args=(self.proc, length), daemon=True).start()

    def _watch(self, proc, length):
        last, mission = "", None
        for line in proc.stdout:
            line = line.strip()
            if not line:
                continue
            last = line
            if m := re.match(r"\d+ frames, (\d+) s of video", line):
                if length:
                    self.job["progress"] = min(0.6, 0.6 * int(m[1]) / length)
            elif line.startswith("building the 3D map"):
                self.job.update(stage="building the 3D map", progress=0.6)
            elif line.startswith("looking for cracks"):
                self.job.update(stage="looking for cracks", progress=0.85)
            elif line.startswith("mission: "):
                mission = Path(line[9:].rsplit("   (", 1)[0]).name
            elif line.startswith("WARNING: "):
                self.job["warnings"].append(line[9:])
        code = proc.wait()
        if self.job["state"] == "cancelled":
            return
        if code == 0 and mission:
            self.job.update(state="done", progress=1.0, mission=mission)
        else:
            self.fail(last.removeprefix("error: ") or f"mapping stopped (code {code})")

    def cancel(self) -> bool:
        if self.job["state"] != "running":
            return False
        self.job["state"] = "cancelled"
        self.proc.terminate()
        return True
