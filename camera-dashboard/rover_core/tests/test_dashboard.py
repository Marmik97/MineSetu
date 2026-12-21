"""Review-mode API tests against a mission produced by the desk simulator."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))


@pytest.fixture(scope="module")
def client(tmp_path_factory):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient
    from dashboard.server import create_app
    out = tmp_path_factory.mktemp("missions")
    subprocess.run([sys.executable, str(REPO / "scripts" / "desk_sim.py"), "--out", str(out), "--max-goals", "6"],
                   check=True, capture_output=True)
    return TestClient(create_app(str(out), live=False)), out


def test_list_and_open(client):
    c, _ = client
    ms = c.get("/api/missions").json()
    assert len(ms) == 1
    d = c.get(f"/api/missions/{ms[0]['id']}").json()
    assert d["path"] and d["env"] and d["map_info"]["resolution"] == 0.05
    assert c.get(f"/api/missions/{ms[0]['id']}/map.png").headers["content-type"] == "image/png"


def test_multiple_plan_sheets(client):
    """desk_sim.py writes two pre-blast plan sheets per mission (a mine is
    usually surveyed section by section) -- the dashboard must list and
    compare each on its own, not assume there's exactly one."""
    c, _ = client
    mid = c.get("/api/missions").json()[0]["id"]
    d = c.get(f"/api/missions/{mid}").json()
    names = {p["name"] for p in d["plans"]}
    assert names == {"North Section", "South Section"}
    assert set(d["comparisons"]) == names
    for name in names:
        assert "coverage_pct" in d["comparisons"][name]
        img = c.get(f"/api/missions/{mid}/file/plans/{name}/comparison.png")
        assert img.headers["content-type"] == "image/png"


def test_compare_and_report(client):
    c, _ = client
    mid = c.get("/api/missions").json()[0]["id"]
    r = c.post(f"/api/missions/{mid}/compare", json={})   # defaults to the first stored sheet
    assert r.status_code == 200, r.text
    assert "coverage_pct" in r.json()
    r2 = c.post(f"/api/missions/{mid}/compare", json={"name": "South Section"})
    assert r2.status_code == 200, r2.text
    assert r2.json()["name"] == "South Section"
    html = c.get(f"/api/missions/{mid}/report").text
    assert "Pre/post-blast comparison" in html
    assert "North Section" in html and "South Section" in html


def test_report_json_and_grid(client):
    c, _ = client
    mid = c.get("/api/missions").json()[0]["id"]
    rep = c.get(f"/api/missions/{mid}/report.json").json()
    assert rep["schema_version"] == "1.3"
    assert rep["findings"]["count"] >= 1
    assert rep["hazards"]["not_available"]  # honest gaps must stay listed
    assert "ch4_pct" in rep["hazards"]["heatmaps"]
    assert "h2s_ppm" in rep["hazards"]["heatmaps"]
    assert rep["playback"]["available"] is True
    assert len(rep["playback"]["pose_samples"]) > 0
    assert any(ev["dt"] > 0 for ev in rep["playback"]["finding_events"])
    assert rep["hazards"]["heatmaps"]["h2s_ppm"]["available"] is True
    assert rep["hazards"]["heatmaps"]["o2_pct"]["direction"] == "low"
    assert rep["health"]["available"] is False
    grid = c.get(f"/api/missions/{mid}/grid.json").json()
    assert grid["width"] > 0 and grid["cells_b64"]


def test_path_traversal_blocked(client):
    c, _ = client
    mid = c.get("/api/missions").json()[0]["id"]
    assert c.get(f"/api/missions/{mid}/file/../../etc/passwd").status_code == 404
    assert c.get("/api/missions/..%2F..%2Fetc").status_code == 404


def test_video_upload(tmp_path):
    """Upload -> background mapping -> mission, plus the refusals."""
    import time
    pytest.importorskip("scipy")
    from fastapi.testclient import TestClient
    from dashboard.server import create_app
    c = TestClient(create_app(str(tmp_path), live=False))
    clip = tmp_path / "clip.mp4"
    subprocess.run([sys.executable, str(REPO / "scripts" / "make_sample_video.py"), "--out", str(clip)],
                   check=True, capture_output=True)
    hdr, q = {"X-Upload": "1"}, {"hfov": 66, "camera_height": 1.2, "cracks": False}

    def wait():
        for _ in range(600):
            j = c.get("/api/video").json()
            if j["state"] not in ("running", "uploading"):
                return j
            time.sleep(0.25)
        raise AssertionError("mapping did not finish")

    assert c.post("/api/video", params={**q, "name": "a.mp4"}, content=b"x").status_code == 400      # no header
    assert c.post("/api/video", params={**q, "name": "a.exe"}, content=b"x", headers=hdr).status_code == 400
    c.post("/api/video", params={**q, "name": "a.mp4"}, content=b"not a video", headers=hdr)
    assert "could not be read" in wait()["error"]
    assert not list((tmp_path / "uploads").iterdir())

    r = c.post("/api/video", params={**q, "name": "../../my walk.mp4", "title": "--North drift, level 2"}, content=clip.read_bytes(), headers=hdr)
    assert r.status_code == 200 and r.json()["state"] == "running"
    assert c.post("/api/video", params={**q, "name": "b.mp4"}, content=b"x", headers=hdr).status_code == 409
    j = wait()
    assert j["state"] == "done", j
    assert j["warnings"] == []
    assert c.get("/api/missions").json()[0]["name"] == "--North drift, level 2"      # the typed name, kept as typed
    assert [m["id"] for m in c.get("/api/missions").json()] == [j["mission"]]
    assert all(p.parent == tmp_path / "uploads" for p in tmp_path.rglob("*walk*.mp4"))
