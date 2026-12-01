#!/usr/bin/env bash
# Build and launch keyboard driving. Usage: ./run.sh [scene.xml] [simulator flags]
set -euo pipefail
cd "$(dirname "$0")"

if [ ! -x .venv/bin/python ]; then
  echo "error: missing .venv; create it with:" >&2
  echo "  python3.10 -m venv .venv && .venv/bin/pip install mujoco==3.10.0" >&2
  exit 1
fi

if [ ! -f build/build.ninja ]; then
  echo "[run.sh] configuring build/ ..."
  cmake -S . -B build -G Ninja
fi
echo "[run.sh] building ..."
cmake --build build

# --no-rerun is a legacy launcher flag; forward all other arguments unchanged.
args=()
for arg in "$@"; do
  if [[ $arg != --no-rerun ]]; then args+=("$arg"); fi
done
if ((${#args[@]} == 0)); then args=(robot/jungle_arena.xml); fi

# Recording cleanup must not block a launch.
tools/prune_logs.sh logs "${SWNAV_LOG_BUDGET_BYTES:-$((5 * 1024 * 1024 * 1024))}" || true

echo "[run.sh] launching: build/omninav_sim ${args[*]}"
rc=0
./build/omninav_sim "${args[@]}" || rc=$?
if [ $rc -eq 2 ]; then
  echo "[run.sh] sim shut down by the ResourceGuard watchdog (exit 2)." >&2
  latest=''
  for log in logs/watchdog-*.log; do
    if [[ -f $log && $log -nt $latest ]]; then latest=$log; fi
  done
  [ -n "$latest" ] && echo "[run.sh] trip report: $latest" >&2
fi
exit $rc
