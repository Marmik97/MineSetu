#!/usr/bin/env python3
"""Generate deterministic golden test vectors JSON for the Pi <-> ESP32-S3 binary UART protocol."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

WS_DIR = Path(__file__).resolve().parents[1]
DRV_SRC = WS_DIR / "src" / "rover_hw_driver"
if str(DRV_SRC) not in sys.path:
    sys.path.insert(0, str(DRV_SRC))

from rover_hw_driver.protocol import generate_golden_vectors  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Write golden test vectors JSON from Python reference implementation.")
    parser.add_argument(
        "--out",
        type=Path,
        default=WS_DIR / "config" / "hw" / "protocol_golden_vectors.json",
        help="Output JSON file path.",
    )
    args = parser.parse_args()
    data = generate_golden_vectors()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(data, indent=2, sort_keys=False) + "\n", encoding="utf-8")
    print(f"Wrote {len(data['vectors'])} golden vectors and {len(data['invalid_frames'])} invalid cases to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
