"""tierlink_edge: the vehicle's router to the server and its link manager.

ros2 launch tierlink edge.launch.py [local:=<file>] [prefix:=scv/<robot>] [estimator:=aimd|gcc]

The package's config/params.yaml holds the defaults; `local` (~/.config/tierlink/edge.yaml)
holds what this vehicle changes, at least the server's endpoints. It stays on the vehicle, so no
server address goes into a repository; config/edge.example.yaml shows its form.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    local = os.path.expanduser(LaunchConfiguration("local").perform(context))
    if not os.path.isfile(local):
        raise RuntimeError(
            f"{local} is missing: copy config/edge.example.yaml of tierlink there "
            "and write the server endpoints"
        )
    package = FindPackageShare("tierlink").perform(context)
    arguments = ["--params", os.path.join(package, "config", "params.yaml"), "--params", local]
    for flag in ("prefix", "estimator"):
        value = LaunchConfiguration(flag).perform(context)
        if value:
            arguments += [f"--{flag}", value]
    return [
        Node(package="tierlink", executable="tierlink_edge", arguments=arguments, output="screen")
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("local", default_value="~/.config/tierlink/edge.yaml"),
            DeclareLaunchArgument("prefix", default_value=""),
            DeclareLaunchArgument("estimator", default_value=""),
            OpaqueFunction(function=launch_setup),
        ]
    )
