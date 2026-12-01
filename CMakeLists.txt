cmake_minimum_required(VERSION 3.22)
project(omninav LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

# Keep dependency tests off; opt in to just the OmniNav contract suite below.
option(OMNINAV_TESTS "Build and register OmniNav contract checks" OFF)
set(BUILD_TESTING OFF CACHE BOOL "Build dependency tests")

# MuJoCo from the repo venv wheel: one pinned version shared with Python tools.
set(MUJOCO_WHEEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.venv/lib/python3.10/site-packages/mujoco"
    CACHE PATH "Directory of the mujoco wheel (contains include/ and libmujoco.so.*)")
file(GLOB _mj_lib "${MUJOCO_WHEEL_DIR}/libmujoco.so.*")
if(NOT _mj_lib)
  message(FATAL_ERROR "libmujoco not found under ${MUJOCO_WHEEL_DIR} — run: .venv/bin/pip install mujoco==3.10.0")
endif()
list(GET _mj_lib 0 MUJOCO_LIB)
add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_LIB}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_WHEEL_DIR}/include")

find_package(glfw3 3.3 REQUIRED)
find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
find_package(Threads REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)  # runtime config overlay (src/app/runtime_settings);
                                 # linked PRIVATE only to targets that need it.

option(SWNAV_ROS2 "Build ROS 2 visualization and mission adapters" OFF)

# OSQP is private to the CBF filter.
include(FetchContent)
FetchContent_Declare(osqp
  GIT_REPOSITORY https://github.com/osqp/osqp.git
  GIT_TAG 0dd00a578cf1c2691c5c379965d504c75bf6cfad)  # v0.6.3 by COMMIT (tag is movable)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(osqp)

# Match the Rerun viewer version. OFF builds the telemetry stub without the SDK.
option(OmNAV_RERUN "Build the Rerun telemetry sink" OFF)
if(OmNAV_RERUN)
  # Prefer the installed SDK to avoid rebuilding Arrow.
  find_package(rerun_sdk 0.33.0 QUIET CONFIG)
  if(rerun_sdk_FOUND)
    message(STATUS "Rerun SDK 0.33.0: preinstalled (${rerun_sdk_DIR})")
  else()
    message(STATUS "Rerun SDK 0.33.0: FetchContent (first configure downloads + builds its bundled Arrow)")
    FetchContent_Declare(rerun_sdk
      URL https://github.com/rerun-io/rerun/releases/download/0.33.0/rerun_cpp_sdk.zip
      URL_HASH SHA256=63c5ec32110ee360ca4aba41b21d21d7b7e68c81607fc37d496191ef9d788fab)
    FetchContent_MakeAvailable(rerun_sdk)
  endif()
endif()

# ImGui is only needed by the native console window.
option(SWNAV_CONSOLE "Build the in-process ImGui operator console" ON)
if(SWNAV_CONSOLE)
  FetchContent_Declare(imgui
    URL https://github.com/ocornut/imgui/archive/refs/tags/v1.91.5.zip
    URL_HASH SHA256=15c60ad10e331378cda381002418f42ea2e98b9c05758eb493b23181bb38ca45)
  FetchContent_MakeAvailable(imgui)
  set(IMGUI_SRCS
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
endif()


# The layering gate also checks header dependencies.

# Threads is public because the queue and atomic pointer are header-only.
add_library(omninav_core STATIC src/core/pose_history.cpp)
target_include_directories(omninav_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omninav_core PUBLIC Threads::Threads)

# Keep spdlog out of core consumers that do not log.
add_library(omninav_log STATIC src/core/log.cpp)
target_link_libraries(omninav_log PUBLIC omninav_core spdlog::spdlog)

# --- perception: depth -> body-frame points, camera geometry, FOV overlay.
add_library(omninav_perception STATIC
  src/perception/camera_model.cpp
  src/perception/depth_projector.cpp
  src/perception/fov_overlay.cpp)
target_link_libraries(omninav_perception PUBLIC omninav_core)

# --- mapping: the occupancy grid + the obstacle snapshot it publishes.
add_library(omninav_mapping STATIC src/mapping/occupancy_grid.cpp)
target_link_libraries(omninav_mapping PUBLIC omninav_core omninav_perception)

add_library(omninav_estimation STATIC src/estimation/wheel_odometry.cpp)
target_link_libraries(omninav_estimation PUBLIC omninav_core)

# OSQP is private to control; wheel kinematics belongs to the plant.
add_library(omninav_control STATIC
  src/control/intent_shaper.cpp
  src/control/speed_limiter.cpp
  src/control/cbf_qp_filter.cpp)
target_link_libraries(omninav_control
  PUBLIC omninav_core omninav_mapping
  PRIVATE osqpstatic)

# Geometry builders need neither ImGui nor Rerun.
add_library(omninav_viz STATIC
  src/viz/depth_view.cpp
  src/viz/cbf_view.cpp)
target_link_libraries(omninav_viz PUBLIC omninav_core)

# Select one telemetry factory. The OFF stub needs no SDK.
if(OmNAV_RERUN)
  add_library(omninav_telemetry STATIC src/viz/telemetry_rerun.cpp)
  target_link_libraries(omninav_telemetry PRIVATE rerun_sdk)
else()
  add_library(omninav_telemetry STATIC src/viz/telemetry_off.cpp)
endif()
target_link_libraries(omninav_telemetry PUBLIC omninav_core omninav_viz)

# Only the window depends on ImGui; the console sink always builds.
set(OMNINAV_CONSOLE_SRCS src/viz/console_state.cpp src/viz/console_sink.cpp)
if(SWNAV_CONSOLE)
  list(APPEND OMNINAV_CONSOLE_SRCS src/viz/console_window.cpp src/viz/console_widgets.cpp ${IMGUI_SRCS})
else()
  list(APPEND OMNINAV_CONSOLE_SRCS src/viz/console_off.cpp)
endif()
add_library(omninav_console STATIC ${OMNINAV_CONSOLE_SRCS})
target_link_libraries(omninav_console
  PUBLIC omninav_core omninav_viz
  PRIVATE omninav_perception)   # robotMarkerStrips footprint builder only
if(SWNAV_CONSOLE)
  target_link_libraries(omninav_console PRIVATE glfw OpenGL::OpenGL)
  target_include_directories(omninav_console PRIVATE ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
endif()

# Keep module math testable without MuJoCo or EGL.
add_library(omninav_omni_kinematics STATIC src/sim/drivetrain/omni_kinematics.cpp)
target_link_libraries(omninav_omni_kinematics PUBLIC omninav_core)

# Plant headers expose MuJoCo and EGL types.
add_library(omninav_plant STATIC
  src/sim/simulation_plant.cpp
  src/sim/gl_context.cpp
  src/sim/resource_guard.cpp)
target_link_libraries(omninav_plant
  PUBLIC omninav_core omninav_omni_kinematics mujoco::mujoco OpenGL::EGL OpenGL::OpenGL)

# The app uses core message types and never links the plant.
add_library(omninav_app STATIC src/app/safety_runtime.cpp src/app/drive_session.cpp)
target_link_libraries(omninav_app
  PUBLIC omninav_core omninav_perception omninav_mapping omninav_control
  PRIVATE spdlog::spdlog)

# Isolate YAML loading from the control runtime.
add_library(omninav_config STATIC src/app/runtime_settings.cpp)
target_link_libraries(omninav_config PUBLIC omninav_core PRIVATE yaml-cpp)

# Only the bridge needs ROS headers.
if(SWNAV_ROS2)
  find_package(ament_cmake REQUIRED)
  foreach(_ros_package rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs diagnostic_msgs rosgraph_msgs tf2 tf2_ros)
    find_package(${_ros_package} REQUIRED)
  endforeach()
  add_library(omninav_ros2 STATIC src/bridge/ros2_bridge.cpp src/bridge/ros2_messages.cpp
    src/bridge/navigation_gateway.cpp)
  target_link_libraries(omninav_ros2 PUBLIC omninav_core PRIVATE omninav_perception omninav_estimation)
  ament_target_dependencies(omninav_ros2 PUBLIC rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs
    diagnostic_msgs rosgraph_msgs tf2 tf2_ros)
else()
  add_library(omninav_ros2 STATIC src/bridge/ros2_bridge_off.cpp)
  target_link_libraries(omninav_ros2 PUBLIC omninav_core)
endif()

set(OMNINAV_RPATH "${MUJOCO_WHEEL_DIR}")

# Runtime replay utility: reuse production depth-to-RGB conversion.
add_executable(expand_obstacle_view EXCLUDE_FROM_ALL tools/expand_obstacle_view.cpp)
target_link_libraries(expand_obstacle_view PRIVATE omninav_viz)

# Standalone measurement utilities (not tests). Require an explicit scene.
add_executable(calib_tracking EXCLUDE_FROM_ALL tools/calib_tracking.cpp)
target_link_libraries(calib_tracking PRIVATE omninav_plant)
set_target_properties(calib_tracking PROPERTIES BUILD_RPATH "${OMNINAV_RPATH}")
add_executable(calib_perception EXCLUDE_FROM_ALL tools/calib_perception.cpp)
target_link_libraries(calib_perception PRIVATE omninav_plant omninav_perception)
set_target_properties(calib_perception PROPERTIES BUILD_RPATH "${OMNINAV_RPATH}")

# The simulator connects the plant, robot software and displays.
add_executable(omninav_sim src/app/simulator_main.cpp src/app/viewer_scene.cpp)
target_link_libraries(omninav_sim PRIVATE
  omninav_plant
  omninav_app
  omninav_config
  omninav_console
  omninav_telemetry
  omninav_log
  omninav_ros2
  glfw)
# Resolve the default config independently of the launch directory.
target_compile_definitions(omninav_sim PRIVATE OMNINAV_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
set_target_properties(omninav_sim PROPERTIES BUILD_RPATH "${OMNINAV_RPATH}")

if(OMNINAV_TESTS)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(omni_kinematics_contract tests/omni_kinematics_contract.cpp)
  target_link_libraries(omni_kinematics_contract PRIVATE omninav_omni_kinematics)
  add_test(NAME omni_kinematics_contract COMMAND omni_kinematics_contract)
  add_executable(drive_contract tests/drive_contract.cpp)
  target_link_libraries(drive_contract PRIVATE omninav_app)
  add_test(NAME drive_contract COMMAND drive_contract)
  add_executable(jungle_clearance tests/jungle_clearance.cpp)
  target_link_libraries(jungle_clearance PRIVATE omninav_core mujoco::mujoco)
  add_test(NAME jungle_clearance COMMAND jungle_clearance ${CMAKE_CURRENT_SOURCE_DIR}/robot/jungle_arena.xml)
  add_test(NAME table1 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_table1.py)
  add_test(NAME mission_policy COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mission_policy.py)
  add_test(NAME scene COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/scene_lint.py ${CMAKE_CURRENT_SOURCE_DIR}/robot/jungle_arena.xml)
  add_test(NAME layering COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tools/layering_gate.sh)
  if(SWNAV_ROS2)
    add_test(NAME mission_adapter COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_mission_adapter.py)
    set_tests_properties(mission_adapter PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1")
  endif()
endif()
