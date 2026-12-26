"""Robot ko RViz mein dekho, slider se joint hilao:  ros2 launch humanoid_v3_description view.launch.py"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    s = Path(get_package_share_directory("humanoid_v3_description")); urdf = (s / "urdf" / "humanoid_v3.urdf").read_text()
    return LaunchDescription([Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
                              Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
                              Node(package="rviz2", executable="rviz2", arguments=["-d", str(s / "rviz" / "humanoid.rviz")])])
