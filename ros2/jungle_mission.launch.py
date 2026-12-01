"""One simulator + encoder odom + depth SLAM + Nav2 planner + CBF execution."""
from datetime import datetime
import json
from pathlib import Path
import runpy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def compose_mission_stack(context):
    root = Path(__file__).resolve().parents[1]
    value = lambda key: LaunchConfiguration(key).perform(context)
    directory = Path(value("task_dir")).expanduser().resolve()
    directory.mkdir(parents=True, exist_ok=True)
    description = runpy.run_path(str(root/"ros2/robot_visual_model.py"))["build_robot_urdf"](root)
    params = str(root/"ros2/slam_planner.yaml")
    # Resuming a task must not erase the launch settings of its earlier run.
    manifest = {key: value(key) for key in ("scene", "sim_binary", "start_x", "start_y",
                "goal_x", "goal_y", "console", "rviz", "record", "startup_delay", "config", "evaluation_csv")}
    manifest.update(start_frame="world", goal_frame="map", planner_params=params)
    (directory / datetime.now().strftime("launch-%Y%m%d-%H%M%S-%f.json")).write_text(
        json.dumps(manifest, indent=2) + "\n")
    script = lambda name, extra: ExecuteProcess(cmd=["/usr/bin/python3", str(root/"ros2"/name),
        "--ros-args", "-p", "use_sim_time:=true"]+extra, cwd=str(root), output="screen")
    processes = [
        ExecuteProcess(cmd=[value("sim_binary"), value("scene"), "--navigation", "--start",
                            value("start_x"), value("start_y"), "--startup-delay",
                            value("startup_delay")]+([] if value("console")=="true" else ["--no-console"])
                            + (["--config", value("config")] if value("config") else [])
                            + (["--evaluation-csv", value("evaluation_csv")] if value("evaluation_csv") else []),
                       cwd=str(root), output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description, "use_sim_time": True}], output="screen"),
        script("depth_fusion.py", []),
        Node(package="rtabmap_slam", executable="rtabmap", name="rtabmap", namespace="rtabmap",
             parameters=[params, {"database_path": str(directory/"rtabmap.db")}],
             remappings=[("odom", "/odometry/wheel"), ("scan_cloud", "/sensors/depth_cloud"),
                         ("map", "/map"), ("grid_map", "/map"), ("/rtabmap/rtabmap/grid_map", "/map"),
                         ("/rtabmap/rtabmap/cloud_map", "/rtabmap/cloud_map"),
                         ("/rtabmap/rtabmap/mapGraph", "/rtabmap/mapGraph"),
                         ("/rtabmap/rtabmap/info", "/rtabmap/info")], output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="planner_lifecycle",
             parameters=[{"use_sim_time": True, "autostart": True, "node_names": ["planner_server"]}], output="screen"),
        script("mission_navigator.py", ["-p", f"goal_x:={value('goal_x')}", "-p", f"goal_y:={value('goal_y')}"]),
        script("mission_recorder.py", ["-p", f"task_dir:={directory}"]),
    ]
    # A dead planner, navigator or sensor process is an infrastructure failure,
    # not a navigation timeout. Only opt-in trials require the whole stack.
    if value("evaluation_csv"):
        for node in processes[1:]:
            processes.append(RegisterEventHandler(OnProcessExit(target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason="evaluation process exited"))])))
    processes.append(RegisterEventHandler(OnProcessExit(target_action=processes[0],
        on_exit=[EmitEvent(event=Shutdown(reason="simulator exited"))])))
    if value("rviz")=="true":
        processes.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(root/"ros2/mission_view.rviz")],
                              parameters=[{"use_sim_time": True}], output="screen"))
    if value("record")=="true":
        processes.append(ExecuteProcess(cmd=["ros2", "bag", "record", "--use-sim-time", "-o",
            str(directory/"observations"), "/clock", "/joint_states", "/odometry/wheel", "/tf", "/tf_static",
            "/sensors/cameras/front/points", "/sensors/cameras/left/points",
            "/sensors/cameras/back/points", "/sensors/cameras/right/points", "/sensors/depth_cloud",
            "/navigation/status", "/navigation/cmd_vel", "/navigation/tracking", "/ground_truth/obstacle_contact_samples"], output="screen"))
    return processes


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    defaults = {"sim_binary": str(root/"build-ros2/omninav_sim"), "scene": str(root/"robot/jungle_arena.xml"),
                "start_x": "-14.0", "start_y": "3.0", "goal_x": "26.0", "goal_y": "5.0",
                "task_dir": str(root/"maps"/datetime.now().strftime("jungle-%Y%m%d-%H%M%S")),
                "console": "true", "rviz": "false", "record": "false", "startup_delay": "30",
                "config": "", "evaluation_csv": ""}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]+[OpaqueFunction(function=compose_mission_stack)])