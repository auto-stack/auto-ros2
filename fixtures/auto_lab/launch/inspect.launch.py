from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    params = Path(get_package_share_directory("auto_lab")) / "config" / "lab.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="av", choices=["av", "a2r"]),
        Node(package="auto_lab", executable=["inspect_", LaunchConfiguration("backend")],
             parameters=[str(params)], remappings=[("notice", "readout")], output="screen")
    ])
