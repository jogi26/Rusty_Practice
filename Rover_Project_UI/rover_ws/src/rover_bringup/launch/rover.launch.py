"""Starts everything on the rover. Add new nodes here as they are written."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("rover_bringup"), "config", "rover.yaml"])

    return LaunchDescription([
        # rosbridge has no password: anyone who can reach it can drive the rover.
        # So it listens only on the Pi itself unless given the Tailscale address.
        DeclareLaunchArgument("address", default_value="127.0.0.1"),
        Node(package="rover_drive", executable="rover_drive", name="rover_drive",
             parameters=[config], output="screen"),
        Node(package="rover_arm", executable="rover_arm", name="rover_arm",
             parameters=[config], output="screen"),
        Node(package="rover_camera", executable="rover_camera", name="rover_camera",
             parameters=[config], output="screen"),
        Node(package="rosbridge_server", executable="rosbridge_websocket",
             parameters=[{
                 "port": 9090,
                 "address": ParameterValue(LaunchConfiguration("address"), value_type=str),
             }], output="screen"),
    ])
