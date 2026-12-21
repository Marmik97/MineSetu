# `report.json` schema (v1.3)

This is the contract between the rover software and the dashboard/UI. Produced
by `rover_core.debrief.build_report()`, used identically by:

- the offline CLI: `scripts/make_debrief.py <mission_dir>` -> `report.json`
- the live dashboard: `GET /api/missions/{id}/report` (HTML) and
  `GET /api/missions/{id}` (the raw mission data this is built from)

The dashboard side (and the 3D viewer) should only ever read from this shape
-- if you need a new field, add it here first, regenerate, then build the UI
against it, rather than reaching back into `path.csv`/`detections.jsonl`
directly.

```jsonc
{
  "schema_version": "1.3",
  "generated": "2026-12-12T09:30:00",          // local time, ISO-ish, no TZ
  "mission": { ... },                           // verbatim mission.json

  "manifest_sha256": {                          // every file in the mission
    "path.csv": "9f86d0...",                    // folder -> its SHA-256 hex
    "map.npy": "e3b0c4..."                      // digest, so a report can say
  },                                             // the SD card wasn't altered

  "trajectory": {
    "distance_m": 194.9,
    "duration_s": 812.4,
    "avg_speed_mps": 0.24,
    "points": 1604
  },

  "map": {
    "available": true,
    "resolution_m": 0.05,
    "width_cells": 1400,
    "height_cells": 1400,
    "explored_area_m2": 476.8,
    "occupied_area_m2": 15.0
  },

  "comparisons": {                              // one entry per PRE-BLAST PLAN
                                                 // SHEET stored with the mission
                                                 // (mission_dir/plans/<name>/) --
                                                 // a mine is usually surveyed on
                                                 // more than one sheet (per level
                                                 // or section), so this is a dict
                                                 // keyed by sheet name, {} if none
                                                 // were supplied, never a single
                                                 // top-level result any more.
    "North Section": { ... },                   // each value is a
    "South Section": { ... }                    // mapdiff.DiffReport.as_dict()
                                                 // (coverage_pct, blocked_m2,
                                                 // overbreak_m2, not_reached_m2,
                                                 // regions: [...], name) plus
                                                 // "name"; its overlay image is
                                                 // at plans/<name>/comparison.png
  },

  "findings": {
    "count": 4,
    "by_severity": { "severe": 1, "moderate": 2, "minor": 1, "unknown": 0 },
    "severity_thresholds_mm": { "minor": 1.0, "moderate": 5.0 },
    "items": [
      {
        "id": "det_00004",
        "severity": "severe",                   // minor | moderate | severe | unknown
        "isrm_like": "ISRM-like: wide / very open (> 5 mm)",
        "width": 72.9,
        "width_unit": "mm",                     // or "px (...)" if the distance to the wall is unknown
        "length": 1715.3,
        "confidence": 0.70,                     // model score, 0-1
        "world_xy": [3.97, -21.55],             // metres, map frame; null if
                                                 // no pose at capture time
        "t": 1797065024.82,                     // epoch seconds if recorded, else null
        "image": "detections/det_00004.jpg",    // relative to the mission dir
        "overlay": "detections/det_00004_overlay.jpg"
      }
    ]
  },

  "hazards": {
    "worst_level": "danger",                    // ok | warn | danger, or "not recorded"
                                                 // when env.csv is empty (v1.2): NOT an all-clear;
                                                 // "simulated" for demo values from
                                                 // scripts/add_simulated_gas.py
    "simulated": false,                         // mission.json "env_simulated"
    "gas_temp_episodes": [                      // consecutive bad samples
      { "start_t": 790.0, "end_t": 812.0,        // collapsed into one episode
        "duration_s": 22.0, "level": "danger",   // (gap > 15s starts a new one)
        "x": 3.9, "y": -21.5,
        "peak_readings": { "ch4_pct": 1.4 } }
    ],
    "detected_categories": ["gas", "temperature"],
    "not_available": {                          // honest gaps -- don't
      "pits": "...",                            // silently omit these from
      "rubble_debris": "...",                   // the UI as if "0 found" meant
      "slip_events": "..."                      // "none exist"
    },
    "heatmap": {                                 // legacy CH4-only stub (kept for
      "file": "gas_heatmap.png",                // backward compat); prefer heatmaps
      "key": "ch4_pct",
      "range": [0.1, 1.4],
      "label": "uncalibrated screening flag, not mg/m3"
    },
    "heatmaps": {                               // per-sensor 0.25 m binned maps +
      "ch4_pct": {                              // 2D PNGs (v1.1)
        "available": true,
        "key": "ch4_pct",
        "label": "Methane (CH4)",
        "unit": "%",
        "sensor": "MQ-4",
        "direction": "high",                    // "high" or "low" (o2_pct)
        "thresholds": { "warn": 1.0, "danger": 1.25 },
        "cell_m": 0.25,
        "origin_x": -35.0, "origin_y": -35.0,
        "width": 280, "height": 280,
        "range": [0.1, 1.4],
        "file": "gas_heatmap_ch4_pct.png",
        "screening_note": "uncalibrated screening flag, not calibrated mg/m3",
        "cells": [[142, 138, 1.4, "danger"]]    // [col, row, value, ok|warn|danger]
      },
      "h2s_ppm": {
        "available": false,                     // honest empty state if not logged
        "key": "h2s_ppm",
        "label": "Hydrogen Sulfide (H2S)",
        "unit": "ppm",
        "sensor": "MQ-136",
        "reason": "no h2s_ppm samples recorded in env.csv"
      }
    }
  },

  "playback": {                                 // reconstructed post-mission
    "available": true,                          // timeline for 3D playback (v1.1)
    "t_start": 1797064367.824,
    "t_end": 1797065180.224,
    "duration_s": 812.4,
    "pose_samples": [[0.0, 0.0, 0.0, 0.0]],     // [dt_s, x_m, y_m, yaw_rad]
    "env_samples": [
      { "dt": 0.0, "x": 0.0, "y": 0.0, "level": "ok",
        "readings": { "ch4_pct": 0.154, "co_ppm": 5.1, "o2_pct": 20.79, "temp_c": 31.5 },
        "levels": { "ch4_pct": "ok", "co_ppm": "ok", "o2_pct": "ok", "temp_c": "ok" } }
    ],
    "finding_events": [
      { "id": "det_00004", "dt": 657.0, "severity": "severe", "world_xy": [3.97, -21.55] }
    ]
  },

  "health": {                                   // summary of system.csv (v1.3);
    "available": true,                          // false + "reason" if not recorded
    "samples": 406,
    "max_cpu_temp_c": 61.2, "max_cpu_pct": 74.0, "max_ram_pct": 22.1,
    "min_disk_free_gb": 18.4, "min_supply_v": 5.02,   // null = this computer cannot measure it
    "undervoltage_samples": 0, "throttled_samples": 0, "video_frames_dropped": 0
  }
}
```

## Rules for anyone building UI against this

1. **`available: false` / `not_available` entries render as an honest empty
   state, never a silent `0` or a hidden section.** A reviewing engineer
   reading "0 hazards" should never be looking at "we don't measure that yet."
2. **Severity colors** are fixed across every surface (dashboard, 3D viewer,
   HTML report): `severe=#ff7b7b`, `moderate=#f3d66b`, `minor=#8fd6a5`,
   `unknown=#8d8d97` (red / yellow / green / grey).
3. `findings.items[].image` / `.overlay` / `hazards.heatmap.file` are paths
   **relative to the mission folder**; a `comparisons[name]` entry's overlay
   is at `plans/<name>/comparison.png` (or, for a mission written before
   multi-sheet support, `comparison.png` at the mission root under the name
   `"default"`) -- all served at `/api/missions/{id}/file/{path}` by the
   dashboard, or opened directly next to `report.json` offline.
4. **Don't assume there's exactly one plan sheet.** `comparisons` can be
   empty, have one entry, or several (one per level/section/revision) --
   render it as a list of cards, not a single block. `GET /api/missions/{id}`
   also returns `plans: [{name, resolution, start_px, start_yaw_deg, image}]`
   for the upload/compare UI to list and pick from.
5. Adding a field: bump `schema_version`'s minor part, append (don't
   repurpose) a key, and note the change here.

## For the 3D "walk the scan" viewer

The viewer does not read `report.json` directly for geometry -- occupancy
grids are binary blobs, not useful as JSON. It instead calls
`GET /api/missions/{id}/grid.json`:

```jsonc
{ "resolution": 0.05, "origin_x": -35.0, "origin_y": -35.0,
  "width": 1400, "height": 1400,
  "cells_b64": "<base64 of int8 grid, row-major, -1=unknown 0=free 100=occupied>" }
```

Missions made from a video by `scripts/video_to_mission.py` also have
`mission.mapping` (verbatim from `mission.json`: `scale_source`,
`scale_is_real`, `hfov_deg`, tracking stats) and a 3D voxel file, served at
`/api/missions/{id}/file/voxels.json`. If `scale_is_real` is false, every
distance is a guess and must be labelled as one.

```jsonc
{ "size": 0.1, "origin": [-0.4, -2.1, -0.3],     // metres; corner of voxel 0,0,0; floor is z = 0
  "count": 21858, "total": 21858,                // count < total if thinned for the browser
  "ijk_b64": "<int16 LE x,y,z per voxel>", "rgb_b64": "<uint8 r,g,b per voxel>" }
```

Crack markers in the 3D view come from `findings.items[].world_xy` +
`.severity` in `report.json` (or straight from `GET /api/missions/{id}`'s
`detections` list if you need the raw per-crack record instead of the
severity-bucketed summary).
