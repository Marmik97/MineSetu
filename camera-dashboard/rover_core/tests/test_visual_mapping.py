"""Maps a rendered tunnel whose true size is known (see scripts/make_sample_video.py)."""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

import make_sample_video as sample                    # noqa: E402
import video_to_mission as v2m                        # noqa: E402
from rover_core import visual_mapping as vm           # noqa: E402
from rover_core.mission import MissionReader          # noqa: E402

N = 330


def write_video(path, images):
    vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 15, (640, 360))
    for img in images:
        vw.write(img)
    vw.release()
    return str(path)


@pytest.fixture(scope="module")
def mission(tmp_path_factory):
    d = tmp_path_factory.mktemp("video")
    src = write_video(d / "tunnel.mp4", sample.frames(N))
    return v2m.main(["--source", src, "--out", str(d / "missions"), "--camera-height", str(sample.CAM_H),
                     "--hfov", str(sample.HFOV), "--model", ""])


def test_route_matches_truth(mission):
    path = MissionReader(mission).path()
    true = sample.true_path(N)
    t0 = path[0]["t"]
    err = [np.hypot(p["x"] - true[i, 0], p["y"] - true[i, 1])
           for p in path for i in [min(N - 1, round((p["t"] - t0) * 15))]]
    assert path[-1]["t"] - t0 > 20                    # followed the whole walk, round the corner
    assert max(err) < 0.6                             # 14.6 m walk; includes the scale error


def test_walls_are_where_they_should_be(mission):
    grid, info = MissionReader(mission).map()
    rows, cols = np.nonzero(grid == 100)
    x, y = info.cell_to_world(rows, cols)
    right = y[(x > 3) & (x < 8) & (y < 0)]
    far = x[(y > -1) & (y < 1) & (x > 8)]
    assert abs(np.median(right) + 1.5) < 0.2 and abs(np.median(far) - 10.0) < 0.35
    r, c = info.world_to_cell(4.0, 0.0)
    assert grid[r, c] == 0


def test_cracks_land_on_the_painted_ones(mission):
    found = [c for d in MissionReader(mission).detections() for c in d["cracks"]]
    assert found
    for true in sample.crack_positions():
        assert min(np.hypot(*(np.array(c["world_xy"]) - true)) for c in found) < 0.6
    assert all(c["metrics"]["max_width_mm"] for c in found)


def test_outputs_are_honest_and_readable(mission):
    meta = json.loads((mission / "mission.json").read_text())
    assert meta["mapping"]["scale_is_real"] is True
    report = json.loads((mission / "report.json").read_text())
    assert report["hazards"]["worst_level"] == "not recorded"      # no gas data is not "ok"
    assert "NOT an all-clear" in (mission / "report.html").read_text(encoding="utf-8")
    vox = json.loads((mission / "voxels.json").read_text())
    import base64
    assert len(base64.b64decode(vox["ijk_b64"])) == vox["count"] * 6
    assert (mission / "cloud.ply").read_bytes().startswith(b"ply\n")


def test_still_camera_is_refused(tmp_path):
    img = sample.render(0, 0, 0)
    src = write_video(tmp_path / "still.mp4", [img] * 30)
    with pytest.raises(vm.MappingError, match="could not track"):
        v2m.main(["--source", src, "--out", str(tmp_path / "m"), "--no-cracks"])
    assert not (tmp_path / "m").exists()              # no half-written mission left behind


def test_turning_on_the_spot_is_refused(tmp_path):
    src = write_video(tmp_path / "spin.mp4", [sample.render(3, 0, a) for a in np.linspace(0, 1.5, 60)])
    with pytest.raises(vm.MappingError):
        v2m.main(["--source", src, "--out", str(tmp_path / "m"), "--no-cracks"])
