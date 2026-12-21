# Camera

This branch holds the onboard camera, crack-detection and dashboard work.

## camera-dashboard/

The rover's camera software and web dashboard. It runs on the Raspberry Pi, with no ROS and no LiDAR:

- **Live dashboard** on the Pi (port 8080): camera, gas readings, cracks, route, drive pad, STOP and recording.
- **Recording to the SD card**: video, every ESP32 sensor reading and the Pi's own temperature and power.
- **3D map from video**: turns a recording (or any phone video) into a 3D map with the cracks and gas readings on it, viewable in the browser.
- **Crack detection**: an ONNX crack model with a severity label for each crack.
- **Debrief report**: an offline HTML report, `report.json` and `findings.csv`, with a pre/post-blast comparison against the mine plan.

Start with [camera-dashboard/README.md](camera-dashboard/README.md). Pi setup is in [camera-dashboard/docs/SETUP_PI.md](camera-dashboard/docs/SETUP_PI.md).

Status: work in progress. Not tested yet on the real Pi with the real camera and ESP32. The ESP32 firmware still reads the older sensor list.
