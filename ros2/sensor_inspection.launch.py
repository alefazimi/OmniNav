"""Run with: ros2 launch /absolute/path/to/ros2/sensor_inspection.launch.py"""
from pathlib import Path
import runpy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    description = runpy.run_path(str(root / "ros2/robot_visual_model.py"))["build_robot_urdf"](root)
    return LaunchDescription([
        DeclareLaunchArgument("sim_binary", default_value=str(root / "build-ros2/omninav_sim")),
        DeclareLaunchArgument("scene", default_value=str(root / "robot/jungle_arena.xml")),
        ExecuteProcess(cmd=[LaunchConfiguration("sim_binary"), LaunchConfiguration("scene"), "--ros2"],
                       cwd=str(root), output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description, "use_sim_time": True,
                          "frame_prefix": "ground_truth/", "publish_frequency": 50.0}],
             output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", str(root / "ros2/sensor_view.rviz")],
             parameters=[{"use_sim_time": True}], output="screen"),
    ])