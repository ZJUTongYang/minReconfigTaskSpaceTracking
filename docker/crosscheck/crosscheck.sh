#!/bin/bash
# Optional check of docker/standins against Pinocchio and Coal.
set -eo pipefail
export SRC_DIR="${SRC_DIR:-/opt/minreconf/src}"
if [ -z "${OUT_DIR:-}" ]; then
    OUT_DIR="$(mktemp -d)"
fi
export OUT_DIR
here="$(cd "$(dirname "$0")" && pwd)"
octave-cli --no-history --path "$here" --eval "export_samples(${1:-3000})"
/opt/crosscheck/bin/python "$here/compare.py" "$OUT_DIR/samples.csv" /opt/crosscheck/ur5_robot.urdf
