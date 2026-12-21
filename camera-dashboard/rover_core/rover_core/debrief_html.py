"""Render a `build_report()` dict into one self-contained HTML file: no server,
no external assets (images embedded as base64), opens from a double-click on
the SD card. Same report dict backs the FastAPI /report endpoint, so the
online and offline versions never drift apart.
"""
from __future__ import annotations

import base64
import html
import json
from pathlib import Path

SEV_COLOR = {"severe": "#ff7b7b", "moderate": "#f3d66b", "minor": "#8fd6a5", "unknown": "#8d8d97"}
LEVEL_COLOR = {"danger": "#ff7b7b", "warn": "#f3d66b", "ok": "#8fd6a5"}

STYLE = """
:root{--bg:#0a0a0b;--panel:#111113;--panel2:#1b1b1e;--line:#2a2a2e;--fg:#f2f2f4;
--dim:#a6a6af;--accent:#5aa9ff;--rover:#5aa9ff;--ok:#8fd6a5;--warn:#f3d66b;--danger:#ff7b7b;
--mono:"JetBrainsMono Nerd Font","JetBrains Mono","FiraCode Nerd Font","Cascadia Code",
  ui-monospace,"SFMono-Regular",Menlo,Consolas,monospace;
--sans:"Inter","Segoe UI",system-ui,sans-serif;}
*{box-sizing:border-box}
body{background:var(--bg);color:var(--fg);font:15px/1.5 var(--sans);margin:0;padding:28px 18px 60px}
.wrap{max-width:920px;margin:0 auto}
h1{font-size:30px;font-weight:600;letter-spacing:-.03em;line-height:1.15;margin:0 0 4px;color:var(--fg)}
.sub{color:var(--dim);font-family:var(--mono);font-size:13px;margin-bottom:22px}
h2{font-size:17px;font-weight:600;color:var(--fg);
  border-bottom:1px solid var(--line);padding-bottom:6px;margin:28px 0 12px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:3px;padding:16px;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.stat{background:var(--panel2);border-radius:3px;padding:10px 12px}
.stat .n{font-family:var(--mono);font-size:19px;color:var(--fg)}
.stat .l{font-size:12px;color:var(--dim)}
.badge{display:inline-block;font-family:var(--mono);font-size:12px;padding:2px 8px;
  border-radius:3px;color:#0a0a0b;font-weight:600}
table{width:100%;border-collapse:collapse;font-size:13px}
th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--line)}
th{color:var(--dim);font-family:var(--mono);font-weight:500;font-size:12px}
.thumb{width:84px;height:60px;object-fit:cover;border-radius:3px;border:1px solid var(--line)}
.note{color:var(--dim);font-size:13px}
.warn-box{background:#282310;border:1px solid #574c1f;padding:10px 12px;border-radius:3px;
  font-size:13px;color:var(--dim)}
img.full{max-width:100%;border-radius:3px;border:1px solid var(--line)}
footer{color:var(--dim);font-size:12px;margin-top:40px;font-family:var(--mono)}
@media print{:root{--bg:#fff;--panel:#fff;--panel2:#f4f4f5;--line:#ccc;--fg:#111;--dim:#444;--accent:#0b5cad}.warn-box{background:#fff8d8}}
"""


def _b64_file(p: Path) -> str:
    try:
        return base64.b64encode(p.read_bytes()).decode()
    except Exception:
        return ""


def _stat(label, value):
    return f'<div class="stat"><div class="n">{html.escape(str(value))}</div><div class="l">{html.escape(label)}</div></div>'


def render_html(report: dict, mission_dir: Path) -> str:
    mission_dir = Path(mission_dir)
    meta = report["mission"]
    traj = report["trajectory"]
    mp = report["map"]
    find = report["findings"]
    haz = report["hazards"]
    health = report["health"]
    comparisons = report.get("comparisons") or {}

    stats = [_stat("distance", f"{traj['distance_m']} m"), _stat("duration", f"{traj['duration_s']} s"),
              _stat("avg speed", f"{traj['avg_speed_mps']} m/s")]
    if mp.get("available"):
        stats += [_stat("explored area", f"{mp['explored_area_m2']} m²"),
                   _stat("map resolution", f"{mp['resolution_m']} m/cell")]

    # One row per inspection photo, not per crack box -- a photo with 3
    # cracks in it would otherwise read as 3 separate find sites.
    photos = find.get("photos") or []
    findings_rows = ""
    for ph in photos:
        color = SEV_COLOR.get(ph["worst_severity"], SEV_COLOR["unknown"])
        img_tag = ""
        p = mission_dir / (ph["overlay"] or ph["image"] or "")
        if ph["image"] and p.exists():
            img_tag = f'<img class="thumb" src="data:image/jpeg;base64,{_b64_file(p)}">'
        xy = ph["world_xy"]
        loc = f"{xy[0]:.2f}, {xy[1]:.2f} m" if xy else "—"
        chips = "".join(
            f'<span class="badge" style="background:{SEV_COLOR.get(c["severity"], SEV_COLOR["unknown"])};'
            f'margin:2px 4px 2px 0;font-size:11px">'
            f'{c["width"] if c["width"] is not None else "—"} {html.escape(c["width_unit"] or "")}</span>'
            for c in ph["cracks"])
        count_note = f'{len(ph["cracks"])} crack{"s" if len(ph["cracks"]) != 1 else ""} in this photo'
        findings_rows += (f'<tr><td>{img_tag}</td>'
                           f'<td><span class="badge" style="background:{color}">{html.escape(ph["worst_severity"])}</span>'
                           f'<div class="note">{html.escape(count_note)}</div></td>'
                           f'<td colspan="2">{chips}</td>'
                           f'<td>{html.escape(loc)}</td></tr>')

    haz_color = LEVEL_COLOR.get(haz["worst_level"], "#8d8d97")
    no_events = ("gas and temperature were not measured on this run -- this is NOT an all-clear"
                 if haz["worst_level"] in ("not recorded", "simulated") else "no gas/temperature excursions logged")
    sim_note = ('<div class="warn-box" style="margin-bottom:10px"><b>Simulated gas and temperature.</b> These values were '
                'generated for a demo. Nothing was measured on this run.</div>' if haz.get("simulated") else "")
    haz_events = "".join(
        f'<tr><td>{e["start_t"]:.0f}s–{e["end_t"]:.0f}s ({e["duration_s"]}s)</td>'
        f'<td><span class="badge" style="background:{LEVEL_COLOR.get(e["level"])}">{e["level"]}</span></td>'
        f'<td>{html.escape(json.dumps(e["peak_readings"]))}</td></tr>' for e in haz["gas_temp_episodes"])
    not_available = "".join(f"<li><b>{html.escape(k)}:</b> {html.escape(v)}</li>"
                             for k, v in haz["not_available"].items())

    heatmap_html = ""
    heatmaps = haz.get("heatmaps") or {}
    if heatmaps:
        cards = []
        missing = []
        for key, hm in heatmaps.items():
            title = html.escape(f"{hm.get('label', key)} ({hm.get('sensor', key)})")
            if hm.get("available") and hm.get("file"):
                p = mission_dir / hm["file"]
                if p.exists():
                    rng = hm.get("range") or []
                    unit = html.escape(hm.get("unit", ""))
                    rng_txt = f"{rng[0]}–{rng[1]} {unit}" if len(rng) >= 2 else "n/a"
                    dir_note = " · lower is worse" if hm.get("direction") == "low" else ""
                    cards.append(
                        f'<div class="card" style="margin:0">'
                        f'<h3 style="margin:0 0 4px;font-size:14px">{title}</h3>'
                        f'<p class="note" style="margin:0 0 8px">{html.escape(hm.get("screening_note", "uncalibrated screening flag"))} '
                        f'({rng_txt}{dir_note})</p>'
                        f'<img class="full" src="data:image/png;base64,{_b64_file(p)}"></div>'
                    )
            elif not hm.get("available"):
                missing.append(
                    f'<div class="warn-box" style="margin-top:8px"><b>{title}:</b> '
                    f'{html.escape(hm.get("reason", "not recorded"))}</div>'
                )
        grid_html = (f'<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(360px,1fr));gap:12px;margin-top:10px">'
                     f'{"".join(cards)}</div>') if cards else ""
        heatmap_html = grid_html + "".join(missing)
    elif haz.get("heatmap"):
        p = mission_dir / haz["heatmap"]["file"]
        if p.exists():
            heatmap_html = (f'<p class="note">{html.escape(haz["heatmap"]["label"])} '
                             f'(key: {haz["heatmap"]["key"]}, range {haz["heatmap"]["range"]})</p>'
                             f'<img class="full" src="data:image/png;base64,{_b64_file(p)}">')

    cmp_html = ""
    if comparisons:
        sections = []
        for name, cmp_ in comparisons.items():
            sheet_dir = mission_dir if name == "default" else mission_dir / "plans" / name
            png = sheet_dir / "comparison.png"
            img_tag = f'<img class="full" src="data:image/png;base64,{_b64_file(png)}">' if png.exists() else ""
            sections.append(
                f'<div class="card" style="margin-top:12px"><h3 style="margin:0 0 8px">{html.escape(name)}</h3>'
                f'<div class="grid">{_stat("coverage", str(round(cmp_["coverage_pct"], 1)) + "%")}'
                f'{_stat("blocked", str(round(cmp_["blocked_m2"], 1)) + " m²")}'
                f'{_stat("overbreak", str(round(cmp_["overbreak_m2"], 1)) + " m²")}'
                f'{_stat("not reached", str(round(cmp_["not_reached_m2"], 1)) + " m²")}</div>'
                f'<div style="margin-top:12px">{img_tag}</div></div>')
        cmp_html = (f'<h2>Pre/post-blast comparison '
                    f'<span class="note">({len(comparisons)} plan sheet{"s" if len(comparisons) != 1 else ""})</span></h2>'
                    + "".join(sections))

    if health["available"]:
        rows = [("Hottest CPU", "max_cpu_temp_c", " °C"), ("Highest CPU load", "max_cpu_pct", " %"),
                ("Highest memory use", "max_ram_pct", " %"), ("Least free space", "min_disk_free_gb", " GB"),
                ("Lowest supply voltage", "min_supply_v", " V"), ("Samples with low voltage", "undervoltage_samples", ""),
                ("Samples slowed down by heat or power", "throttled_samples", ""), ("Video frames lost", "video_frames_dropped", "")]
        health_html = "<table>" + "".join(
            f"<tr><td>{label}</td><td>{'not measured' if health[k] is None else f'{health[k]:g}{unit}'}</td></tr>"
            for label, k, unit in rows) + "</table>"
    else:
        health_html = f'<div class="warn-box">Not available: {html.escape(health["reason"])}</div>'

    return f"""<!doctype html><html><head><meta charset="utf-8">
<title>Mission debrief — {html.escape(meta.get("name", mission_dir.name))}</title>
<style>{STYLE}</style></head><body><div class="wrap">
<h1>Mission debrief — {html.escape(meta.get("name", mission_dir.name))}</h1>
<div class="sub">generated {report["generated"]} · schema v{report["schema_version"]} ·
manifest: {len(report["manifest_sha256"])} files hashed (SHA-256)</div>

<h2>Run summary</h2>
<div class="card"><div class="grid">{"".join(stats)}</div></div>

<h2>Crack findings ({find["count"]} across {len(photos)} photo{"s" if len(photos) != 1 else ""})</h2>
<div class="card">
<div class="grid" style="margin-bottom:12px">
{_stat("severe", find["by_severity"]["severe"])}{_stat("moderate", find["by_severity"]["moderate"])}
{_stat("minor", find["by_severity"]["minor"])}{_stat("unclassified", find["by_severity"]["unknown"])}
</div>
<table><tr><th></th><th>worst severity</th><th colspan="2">cracks found in this photo (max width)</th><th>location</th></tr>
{findings_rows or '<tr><td colspan="5" class="note">no cracks logged this run</td></tr>'}</table>
<p class="note">Severity is an internal screening bucket labelled with ISRM-style wording for readability —
not a certified ISRM joint classification. Confirm thresholds with your mine safety officer.</p>
</div>

<h2>Hazards</h2>
<div class="card">
{sim_note}<p><span class="badge" style="background:{haz_color}">worst level: {haz["worst_level"]}</span></p>
<table><tr><th>episode</th><th>worst level</th><th>peak readings</th></tr>
{haz_events or f'<tr><td colspan="3" class="note">{no_events}</td></tr>'}</table>
{heatmap_html}
<p class="note" style="margin-top:10px">Detected this run: {", ".join(haz["detected_categories"]) or "none (no gas or temperature data)"}.
Not covered by any sensor on board yet:</p>
<ul class="note">{not_available}</ul>
</div>

{cmp_html}

<h2>Sensor &amp; system health</h2>
<div class="card">{health_html}</div>

<footer>Screening report only — not a certified structural, gas-safety or survey instrument.
Verify any finding here in person before acting on it.</footer>
</div></body></html>"""
