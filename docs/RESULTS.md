# Simulation Results

- **Date**: 2026-12-20
- **Machine**: 13th Gen Intel Core i5-13450HX (16 CPUs), NVIDIA GeForce RTX 4050 Laptop GPU, 23 GiB RAM
- **Protocol**: Single run each from a clean clone of this repository, no retries, no tuning, `ROS_DOMAIN_ID=42`, `gas:=true`, `NIOSH_OSHA` profile.

## Navigation and Exploration Runs

| Run | Mode & World | `goals_gt` | `coverage` / `free_pri` | `home_err` | `falls` | `touches` | `RTF` | Notes |
| --- | --- | --- | --- | --- | ---: | ---: | ---: | --- |
| A | `nav` `corridor_long_s1`, plain look, gas on | `8/8` | `free_pri=0.9946` | n/a | 0 | 0 | 0.927 | `occ_pri=0.953`, `recov=0`, `t=128.61 s` |
| B | `nav` `mine_combined_video_s1`, plain look, gas on | `12/12` | `free_pri=0.8613` | n/a | 0 | 0 | 0.902 | `occ_pri=0.7377`, `occ_sec=0.8055`, `recov=0`, `t=265.68 s` |
| C | `explore_test` `mine_combined_video_s1`, plain look, gas on | n/a (`47` frontier goals) | `93.2%` | `0.487 m` | 0 | 0 | 0.905 | `state=done`, `iou=0.537`, `path=156.8 m`, `t=576.0 s` |
| D | `explore_test` `mine_combined_video_s1`, `look:=true`, `video_cam:=true`, gas on | n/a (`559` frontier goals) | `94.4%` | `48.652 m` | 0 | 842 | 0.641 | `state=timeout` at `1200.0 s` sim time before return-home (`iou=0.918`, `recov=5`, `path=144.0 m`) |

Run D (look mode plus chase camera) did not complete before the 1200 s sim-time timeout (`842` wall touches, `48.652 m` from home at cutoff, `RTF=0.641`). Exploration in look mode at low real-time factor is a known limitation. Plain headless runs run near real time (`0.902-0.927`), while full visual mode adds Ogre2 point-lamp lighting, headlamp rendering, and 720p chase-camera rendering.

## Per-Sensor Gas Screening Scores (`tools/score_gas.py`, `NIOSH_OSHA`)

Caveat: these scores reflect the configured sensor noise, lag, cross-sensitivity, and dropout settings in `config/gas.yaml`, not real hardware reliability. All outputs are screening flags only. `n/a` indicates no true threshold crossings occurred for that species in that run.

### Run A (`corridor_long_s1`, 1 log)

| Sensor | Precision | Recall | F1 | Miss Rate | False-Alarm Rate | Detection Latency (s) | Uptime / Valid |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CH4 (MQ-4) | n/a | n/a | n/a | n/a | 0.000 | n/a | 0.977 |
| CO (MQ-7) | 1.000 | 0.824 | 0.903 | 0.176 | 0.000 | 4.25 | 0.983 |
| H2S (MQ-136) | 0.466 | 0.593 | 0.522 | 0.407 | 0.123 | 3.75 | 0.977 |
| O2 (AO-03) | 1.000 | 0.773 | 0.872 | 0.227 | 0.000 | 3.75 | 0.979 |
| Temp (MCP9808) | n/a | n/a | n/a | n/a | n/a | n/a | 0.985 |

### Run B (`mine_combined_video_s1`, 1 log)

| Sensor | Precision | Recall | F1 | Miss Rate | False-Alarm Rate | Detection Latency (s) | Uptime / Valid |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CH4 (MQ-4) | n/a | n/a | n/a | n/a | 0.000 | n/a | 0.984 |
| CO (MQ-7) | 1.000 | 0.843 | 0.915 | 0.157 | 0.000 | 4.75 | 0.977 |
| H2S (MQ-136) | 0.469 | 0.417 | 0.441 | 0.583 | 0.016 | 4.75 | 0.979 |
| O2 (AO-03) | 1.000 | 0.600 | 0.750 | 0.400 | 0.000 | 1.00 | 0.980 |
| Temp (MCP9808) | n/a | n/a | n/a | n/a | n/a | n/a | 0.979 |
