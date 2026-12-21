#!/usr/bin/env python3
"""Build a post-mission debrief for one mission folder -- no dashboard,
no network. Works straight off the SD card.

    python3 scripts/make_debrief.py missions/20261201_120000_run1
    python3 scripts/make_debrief.py missions/20261201_120000_run1 --plan sample_data/pre_blast_plan.png
    python3 scripts/make_debrief.py missions/20261201_120000_run1 --pdf

Writes into the mission folder:
    report.json        machine-readable (see docs/DATA_SCHEMA.md)
    report.html         self-contained, open it in any browser, works offline
    findings.csv        one row per crack
    gas_heatmap.png      if gas samples were logged
    report.pdf           only with --pdf, and only if a PDF engine is installed
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "rover_core"))

from rover_core.debrief import write_report_bundle          # noqa: E402
from rover_core.debrief_html import render_html              # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mission_dir")
    ap.add_argument("--plan", help="pre-blast plan image, if this mission doesn't already have plan.yaml")
    ap.add_argument("--pdf", action="store_true", help="also try to render report.pdf")
    args = ap.parse_args()

    d = Path(args.mission_dir)
    if not (d / "mission.json").exists():
        sys.exit(f"{d} doesn't look like a mission folder (no mission.json)")

    report = write_report_bundle(d, plan_path=args.plan)
    html_doc = render_html(report, d)
    (d / "report.html").write_text(html_doc, encoding="utf-8")

    find = report["findings"]
    print(f"debrief written to {d}/")
    print("  report.json, report.html, findings.csv"
          + (", gas_heatmap.png" if report["hazards"].get("heatmap") else ""))
    print(f"  {find['count']} crack(s): "
          f"{find['by_severity']['severe']} severe, {find['by_severity']['moderate']} moderate, "
          f"{find['by_severity']['minor']} minor")
    print(f"  worst gas/temp level this run: {report['hazards']['worst_level']}")

    if args.pdf:
        try:
            from weasyprint import HTML  # type: ignore
            HTML(string=html_doc, base_url=str(d)).write_pdf(str(d / "report.pdf"))
            print("  report.pdf written")
        except Exception as e:
            print(f"  --pdf requested but no PDF engine available ({e}).\n"
                  f"  Open report.html and use the browser's Print -> Save as PDF instead,\n"
                  f"  or `pip install weasyprint` and re-run with --pdf.")


if __name__ == "__main__":
    main()
