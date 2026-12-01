#!/usr/bin/env bash
# Prune oldest .rrd files to a byte budget; always keep the newest recording.
set -euo pipefail

dir="${1:?usage: prune_logs.sh <dir> [budget_bytes]}"
budget="${2:-$((5 * 1024 * 1024 * 1024))}"

[ -d "$dir" ] || exit 0

# Newest-first list of .rrd files (empty dir -> no-op).
mapfile -t files < <(ls -t "$dir"/*.rrd 2>/dev/null || true)
[ "${#files[@]}" -le 1 ] && exit 0   # always keep >= 1 newest

total=0
kept=0
pruning=0
for f in "${files[@]}"; do
  sz=$(stat -c %s "$f" 2>/dev/null || echo 0)
  if [ "$pruning" -eq 0 ] && [ "$kept" -ge 1 ] && [ $((total + sz)) -gt "$budget" ]; then
    pruning=1
  fi
  if [ "$pruning" -eq 1 ]; then
    rm -f "$f"
    echo "[log-prune] removed $f ($sz bytes; over ${budget}-byte budget)"
  else
    total=$((total + sz))
    kept=$((kept + 1))
  fi
done
