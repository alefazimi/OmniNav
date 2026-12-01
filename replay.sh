#!/usr/bin/env bash
# Usage: ./replay.sh --list | [file.rrd] [--expand] [--no-blueprint]
# Defaults to the newest recording in logs/. --expand reconstructs obstacle views.
set -euo pipefail
cd "$(dirname "$0")"

VIEWER=.venv/bin/rerun
if [ ! -x "$VIEWER" ]; then
  echo "error: $VIEWER missing — install the pinned viewer first:" >&2
  echo "  .venv/bin/pip install rerun-sdk==0.33.0" >&2
  exit 1
fi

shopt -s nullglob
recordings=(logs/*.rrd)
if [ "${1:-}" = "--list" ]; then
  if ((${#recordings[@]} == 0)); then
    echo "no recordings under logs/ — record one: ./run.sh --rerun"
    exit 0
  fi
  echo "recordings under logs/ (newest first):"
  ls -lht -- "${recordings[@]}"
  exit 0
fi

BLUEPRINT=1
EXPAND=0
FILE=""
for arg in "$@"; do
  case "$arg" in
    --no-blueprint) BLUEPRINT=0 ;;
    --expand) EXPAND=1 ;;
    --*) echo "error: unknown flag '$arg' (usage in this file's header)" >&2; exit 1 ;;
    *) FILE="$arg" ;;
  esac
done

if [ -z "$FILE" ]; then
  for recording in "${recordings[@]}"; do
    if [[ -z $FILE || $recording -nt $FILE ]]; then FILE=$recording; fi
  done
  if [ -z "$FILE" ]; then
    echo "error: no recordings under logs/ — record one first: ./run.sh --rerun" >&2
    exit 1
  fi
  echo "[replay.sh] newest recording: $FILE"
elif [ ! -f "$FILE" ] && [ -f "logs/$FILE" ]; then
  FILE="logs/$FILE"   # bare-name convenience: telemetry-<stamp>.rrd
fi
if [ ! -f "$FILE" ]; then
  echo "error: recording '$FILE' not found (try ./replay.sh --list)" >&2
  exit 1
fi

ARGS=("$FILE")
if [ "$EXPAND" -eq 1 ]; then
  # This target is not kept up to date by the default simulator build.
  cmake --build build --target expand_obstacle_view
  RICH="${FILE%.rrd}.expanded.rrd"
  echo "[replay.sh] re-deriving obstacle_view -> $RICH" >&2
  .venv/bin/python tools/expand_rrd.py "$FILE" -o "$RICH" \
    --filter-bin build/expand_obstacle_view
  ARGS+=("$RICH")   # the viewer merges files with the same recording ID
fi
if [ "$BLUEPRINT" -eq 1 ]; then
  if [ ! -f tools/omninav.rbl ]; then
    echo "[replay.sh] generating viewer layout (tools/omninav.rbl) ..."
    .venv/bin/python tools/make_blueprint.py
  fi
  ARGS+=(tools/omninav.rbl)
fi

echo "[replay.sh] opening: $VIEWER ${ARGS[*]}"
exec "$VIEWER" "${ARGS[@]}"
