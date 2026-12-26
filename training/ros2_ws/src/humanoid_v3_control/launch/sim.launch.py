"""Nakli robot + policy:  ros2 launch humanoid_v3_control sim.launch.py view:=true"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf = (Path(get_package_share_directory("humanoid_v3_description")) / "urdf" / "humanoid_v3.urdf").read_text()
    return LaunchDescription([DeclareLaunchArgument("view", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
        Node(package="humanoid_v3_control", executable="sim_node", output="screen", parameters=[{"view": ParameterValue(L("view"), value_type=bool)}]),
        Node(package="humanoid_v3_control", executable="policy_node", output="screen")])
