#!/usr/bin/env bash
# CI-style build and native host unit-test runner for Board A (motion) and Board B (sense).
# Usage:
#   bash firmware/build_all.sh              # native unit tests + ESP32-S3 firmware compile
#   bash firmware/build_all.sh --test-only  # native unit tests only
set -euo pipefail

FW_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIO_BIN="${PIO_BIN:-pio}"

if ! command -v "${PIO_BIN}" >/dev/null 2>&1; then
  echo "ERROR: PlatformIO CLI ('${PIO_BIN}') not found on PATH." >&2
  exit 1
fi

echo "=== [1/4] Board A (motion) native protocol & controller unit tests ==="
(cd "${FW_DIR}/board_a_motion" && "${PIO_BIN}" test -e native)

echo "=== [2/4] Board B (sense) native protocol & ADC/ToF unit tests ==="
(cd "${FW_DIR}/board_b_sense" && "${PIO_BIN}" test -e native)

if [[ "${1:-}" == "--test-only" ]]; then
  echo "Native unit tests passed (--test-only)."
  exit 0
fi

echo "=== [3/4] Board A (motion) ESP32-S3 firmware build ==="
(cd "${FW_DIR}/board_a_motion" && "${PIO_BIN}" run -e esp32s3)

echo "=== [4/4] Board B (sense) ESP32-S3 firmware build ==="
(cd "${FW_DIR}/board_b_sense" && "${PIO_BIN}" run -e esp32s3)

echo "ALL FIRMWARE TESTS AND ESP32-S3 BUILDS SUCCEEDED."
