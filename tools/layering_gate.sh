#!/usr/bin/env bash
# Check working-tree includes, not just linked symbols or tracked files.
# Only simulator_main may connect robot code to plant headers.
set -u
cd "$(dirname "$0")/.." || exit 1

robot_dirs=(src/core src/perception src/mapping src/control src/viz src/bridge src/estimation)

# Match both sim/ paths and bare plant headers.
pattern='^[[:space:]]*#[[:space:]]*include[[:space:]]*"(sim/|(io|simulation_plant|omni_kinematics|gl_context|resource_guard|drive_profile|servo_util|scheduler|depth)\.h")'

# All C++ sources under the given directories.
sources() { find "$@" -type f \( -name '*.h' -o -name '*.cpp' \) 2>/dev/null; }

# Fail closed if a missing directory leaves the scan empty.
robot_files=$(sources "${robot_dirs[@]}" | wc -l)
plant_files=$(sources src/sim | wc -l)
app_files=$(sources src/app | wc -l)
if [ "$robot_files" -eq 0 ] || [ "$plant_files" -eq 0 ] || [ "$app_files" -eq 0 ]; then
  echo "LAYERING GATE FAIL: scanned nothing -- this gate is not measuring anything."
  echo "  robot software: $robot_files files, plant: $plant_files, app: $app_files"
  echo "  (has the layout moved? run from the repo, with src/ present)"
  exit 1
fi

hits=$(sources "${robot_dirs[@]}" | xargs grep -nE "$pattern" 2>/dev/null || true)
if [ -n "$hits" ]; then
  echo "LAYERING GATE FAIL: the robot software must not include plant headers."
  echo "The seam types live in core/messages.h -- include those instead."
  echo "$hits"
  exit 1
fi

# The composition root is allowed to include the plant, but nothing ELSE in
# src/app should: SafetyRuntime is unit-tested with no plant at all.
app_hits=$(sources src/app | grep -v '^src/app/simulator_main\.cpp$' | xargs grep -nE "$pattern" 2>/dev/null || true)
if [ -n "$app_hits" ]; then
  echo "LAYERING GATE FAIL: only src/app/simulator_main.cpp (the composition root) may"
  echo "include plant headers. The orchestrator names seam types from"
  echo "core/messages.h and links no plant -- keep it that way."
  echo "$app_hits"
  exit 1
fi

# The plant depends on core ONLY -- it speaks the seam types and nothing else of
# the stack. A plant file reaching up into control/mapping/perception/app would
# invert the dependency.
plant_hits=$(sources src/sim | xargs grep -nE '^[[:space:]]*#[[:space:]]*include[[:space:]]*"(app|control|mapping|perception|viz)/' 2>/dev/null || true)
if [ -n "$plant_hits" ]; then
  echo "LAYERING GATE FAIL: the plant (src/sim) may depend on core only."
  echo "$plant_hits"
  exit 1
fi

echo "layering gate: OK (${robot_files} robot-software, ${plant_files} plant, ${app_files} app files scanned)"

# ROS is an optional boundary adapter, never a core/plant/safety dependency.
ros_hits=$(sources src/core src/perception src/mapping src/control src/viz src/sim src/app | \
  xargs grep -nE '^[[:space:]]*#[[:space:]]*include[[:space:]]*[<"](rclcpp|tf2|tf2_ros|sensor_msgs|nav_msgs|geometry_msgs|diagnostic_msgs|rosgraph_msgs|builtin_interfaces)/' 2>/dev/null || true)
if [ -n "$ros_hits" ]; then
  echo "LAYERING GATE FAIL: ROS headers must stay in src/bridge."
  echo "$ros_hits"
  exit 1
fi
