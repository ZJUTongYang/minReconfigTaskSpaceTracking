#!/bin/bash
# Runs the case study of main.m headless and prints "[demo] RESULT: PASS|FAIL".
set -eo pipefail
export SRC_DIR="${SRC_DIR:-/opt/minreconf/src}"
if [ -z "${OUT_DIR:-}" ]; then
    OUT_DIR="$(mktemp -d)"
fi
export OUT_DIR
demo="$(cd "$(dirname "$0")" && pwd)"
octave-cli --no-history --path "$demo" --eval run_case_study 2> "$OUT_DIR/stderr.log" | tee "$OUT_DIR/demo.log"
echo "[demo] outputs in $OUT_DIR"
grep -q "RESULT: PASS" "$OUT_DIR/demo.log"
