# RAW mine rover — software

Software for Team RAW's **Autonomous Post-Blast Mine Exploration and Safety Mapping Robot**
(Vishwakarma Awards 2026 – Sustainable Mining track, and eYIC).

The rover is driven through the mine after a blast. Its Raspberry Pi records the camera video, gas and
other sensor readings and its own health on the SD card. Back on a laptop, the video becomes a 3D map with
cracks and gas readings on it, which can be compared with the pre-blast mine plan.

```
 USB camera ──────────────────────┐
 ESP32 (gas, O₂, temperature, ────┤ USB
        encoders, motors)         ▼
                     Raspberry Pi: dashboard.server --live      (no ROS, no LiDAR)
                        │  live page (:8080): camera, gas, cracks, route, drive pad, STOP, record
                        ▼
                     SD card: missions/<run>/  video.mkv, sensors.csv, system.csv, ...
                        │  copy to a laptop
                        ▼
                     dashboard.server: Make 3D map ─► walls, cracks, gas along the route
                        │  review, pre-blast comparison, "Explore in 3D"
                        ▼
                     rover_core.debrief ─► report.json / report.html / findings.csv
```

The real deliverable of one run is the **debrief**: `scripts/make_debrief.py <mission folder>` turns a mission
into a self-contained, offline HTML report (run stats, crack findings with an ISRM-style severity label,
gas/temperature episodes, an uncalibrated gas screening heatmap, and the pre/post-blast comparison),
`report.json` for any other tool to read (schema in `docs/DATA_SCHEMA.md`), and `findings.csv`. The same
engine backs the dashboard's "report" button, so the two never disagree.

## What's in here

| Folder | What it is |
|---|---|
| `rover_core/` | Plain-Python logic shared by everything: the Pi's recorder (`recorder.py`), video mapping, crack measurement, pre/post-blast comparison, ESP32 serial protocol, mission files, gas limits. Unit-tested. |
| `firmware/esp32_base/` | ESP32 Arduino sketch: motor PI speed control, encoders, and the gas/temp/IMU sensor stack. **The sensor code in this file still reflects an older sensor list (MQ-4 / MQ-7 / O2 cell / PMS5003 / DHT22 / magnetometer) and needs rewriting for the real parts below** -- see the open item in `docs/SETUP_GUIDE.md`. |
| `ml/` | Custom crack model: synthetic mine-crack generator, dataset tools, training, ONNX export, evaluation, Colab notebook. |
| `models/` | Trained model (`crack_seg.onnx`) + `model_card.json`. |
| `dashboard/` | Web console: live view on the Pi (`rover_bridge.py`), mission review, report and the 3D viewer (Three.js is included, no internet needed). |
| `scripts/` | `setup_pi.sh` and the udev rules, `video_to_mission.py` (3D map + cracks from a video or a rover recording), `make_debrief.py` (offline report), desk simulator, sample generators. |
| `docs/DATA_SCHEMA.md` | `report.json` schema -- the contract between `rover_core.debrief` and any UI built on top of it. |
| `docs/SETUP_PI.md` | Recording on the Pi: setup, the files it writes, copying them, problems. |
| `sample_data/` | Sample room-and-pillar plan (pre-blast) and the "real" post-blast mine used in simulation. |

## Try it on a laptop in 2 minutes (no robot)

```bash
pip install -e rover_core numpy opencv-python scikit-image onnxruntime fastapi "uvicorn[standard]" pyyaml
python3 scripts/desk_sim.py --out missions --model models/crack_seg.onnx      # explores the sample mine
python3 -m dashboard.server --missions missions                                # review: http://localhost:8080
python3 -m dashboard.server --missions missions --replay missions/<run> --speed 10   # live console, replayed
```

The desk simulator runs the real exploration, crack detection, logging and comparison code on the sample
mine. Its output shows the roof fall, the debris pile, the spalled pillar and the 4 m face advance.

```bash
python3 scripts/make_debrief.py missions/<run>      # -> report.json, report.html, findings.csv, no server
```
Open `report.html` straight from the SD card, no dashboard or network needed. From the dashboard, open a
mission and click **Explore in 3D** to fly through the explored tunnel and click a crack marker for
its photo and measurements.

## Make a 3D map from a camera video

```bash
python scripts/video_to_mission.py --source walk.mp4 --camera-height 1.3 --hfov 66
python -m dashboard.server --missions missions      # open the mission, then "Explore in 3D"
```

Or click **New mission** at the top of the dashboard: pick or drop a video, name the mission, give one
real measurement and the lens, and the map opens when it is ready. One video at a time, up to 2 GB;
uploads are kept in `<missions>/uploads/`. It is off in `--live` mode so it never loads the rover's
computer. The dashboard has no login, so anyone who can reach its port can upload: use `--host 127.0.0.1`
on a shared network.

The robot in the 3D viewer comes from `robot_model/tankt.urdf`. After changing that file run
`python scripts/urdf_to_robot.py`. Part sizes and positions are worked out from the URDF's mass and
inertia values, because the STL files it names are not in this repo.


One moving camera gives shape but not size, so give one true measurement: `--camera-height`,
`--path-length` or `--known-distance` (see `--help`). Set `--hfov` to your lens's horizontal field of view.
Walk slowly, keep walls and floor in view, and never turn on the spot. `--source 0` records a webcam first.
`scripts/make_sample_video.py` renders a test tunnel with known dimensions (camera height 1.2 m).

Limits: no loop closure, so drift builds up on long routes; dark, blurred or plain walls lose tracking; gas is
"not recorded". For demos and review only, not for driving the rover or safety decisions.

## On the robot

```bash
bash scripts/setup_pi.sh            # once, on the Pi; add --boot to record at every power-on
.venv/bin/python -m dashboard.server --live --missions missions
```
Then open `http://rawrpi.local:8080`, **New mission**, **Start recording**. `docs/SETUP_PI.md` explains the
recorded files; `docs/SETUP_GUIDE.md` covers the hardware from the beginning.

## Tests

```bash
cd rover_core && python3 -m pytest -q        # protocol, recorder, mapping, crack metrics, map diff, missions, dashboard
```

## Honest limits (say these to the jury before they ask)

* Gas sensors are hobby-grade MQ modules, which is fine for a prototype but not certified. The rover's
  electronics are also not intrinsically safe, and real methane atmospheres need flameproof design.
* The rover does not drive itself and does not see obstacles: a person drives it and watches the camera.
* Underground there is no GPS. The route comes from the wheel encoders (which slip) or from the video (which
  drifts), so long routes are only approximate.
* Crack width in mm needs the distance to the wall, which only the 3D map from a video gives, and only with
  a real measurement. Live cracks on the rover are in pixels and have no place on the map.
* The model in `models/` is a starter trained on public crack photos plus synthetic mine images. **Retrain
  it with your own labelled photos** from a real mine or rock face (`docs/TRAINING.md`).
* The debrief's crack "ISRM-like" labels are our own severity bucketing dressed in ISRM's naming
  convention for readability -- **not** a certified ISRM joint/discontinuity classification. Confirm
  the thresholds and the wording with a mine safety officer before it goes in front of a regulator.
* The gas/temperature heatmap is explicitly labelled an **uncalibrated screening flag**, not a
  calibrated mg/m³ map -- same caveat as the raw gas readings above.
* The debrief only detects gas and temperature hazards, because that is what's actually sensored today.
  It says so plainly (`hazards.not_available` in `report.json`) rather than silently reporting "0
  hazards" for pits, rubble or slip events nothing on the rover can see yet.
* For desk-simulator missions the 3D viewer extrudes a flat map into wall-height blocks; only missions made from
  a video have real 3D shape.
* The Pi's temperature, load and power are logged; the health of the gas sensors themselves is not.
