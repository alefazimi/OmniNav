#!/usr/bin/env bash
# Clean-room gate: the prior project's company/robot/library names must not
# appear in ANY tracked text file. Tokens are assembled from fragments so this
# script (and docs quoting it) never match themselves -> no exclusion list
# beyond binary mesh/image artifacts. No self-exclusion, no doc exclusions:
# every tracked file is in scope, this script included (spec §12).
set -u
cd "$(dirname "$0")/.."
p1="re""flex"; p2="cu""bi"; p3="robot""_lib"
hits=$(git grep -il -e "$p1" -e "$p2" -e "$p3" -- ':!*.obj' ':!*.png' || true)
if [ -n "$hits" ]; then
  echo "CLEAN-ROOM GATE FAIL:"; echo "$hits"; exit 1
fi
echo "clean-room gate: OK"
