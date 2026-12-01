OmniNav

OmniNav simulates a Neobotix MPO-700 in MuJoCo. Four depth cameras feed a
rolling obstacle map. A 200 Hz controller filters the requested body motion
before the drivetrain computes wheel commands. Keyboard driving runs locally;
ROS 2 missions and Rerun recording are optional.

Build and drive (Ubuntu 22.04 with a graphical display)

  git clone https://github.com/alefazimi/OmniNav.git
  cd OmniNav
  sudo apt-get update
  sudo apt-get install -y build-essential cmake ninja-build git ca-certificates \
    python3.10-venv libglfw3-dev libgl1-mesa-dev libegl1-mesa-dev \
    libgl1-mesa-dri libegl-mesa0 libspdlog-dev libyaml-cpp-dev
  /usr/bin/python3.10 -m venv .venv
  .venv/bin/python -m pip install mujoco==3.10.0
  ./run.sh

The first configure downloads build dependencies. W/A/S/D move, Q/E turn,
and Esc quits. The default launch opens the jungle arena without recording.

Contract tests (from the repository root)

  cmake -S . -B build -G Ninja -DOMNINAV_TESTS=ON
  cmake --build build --parallel 2
  ctest --test-dir build --output-on-failure

Optional: Rerun recording and replay

  cmake -S . -B build -G Ninja -DOmNAV_RERUN=ON
  .venv/bin/python -m pip install rerun-sdk==0.33.0
  ./run.sh --rerun
  ./replay.sh

Optional: ROS 2 mission (Humble Desktop, system Python)

  sudo apt-get install -y ros-humble-rtabmap-slam ros-humble-rtabmap-msgs \
    ros-humble-nav2-planner ros-humble-nav2-navfn-planner \
    ros-humble-nav2-lifecycle-manager python3-numpy
  source /opt/ros/humble/setup.bash
  cmake -S . -B build-ros2 -G Ninja -DSWNAV_ROS2=ON -DPython3_EXECUTABLE=/usr/bin/python3
  cmake --build build-ros2 --parallel 2
  ros2 launch "$PWD/ros2/jungle_mission.launch.py"

The mission starts its own simulator; do not start run.sh alongside it.