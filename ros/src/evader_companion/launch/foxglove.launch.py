#!/usr/bin/env python
"""Foxglove bridge and debug views, included by the companion or run beside it."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch the bridge and the trails; ``bore_debug`` adds the bore image views."""
    params = str(Path(get_package_share_directory("evader_companion")) / "config/companion.yaml")
    clock = {"use_sim_time": EqualsSubstitution(LaunchConfiguration("config"), "sim")}
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", choices=["sim", "field"]),
            DeclareLaunchArgument("bore_debug", default_value="false", choices=["true", "false"]),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                respawn=True,
                respawn_delay=0.5,
                parameters=[
                    {
                        "port": 8765,
                        "include_hidden": True,  # the debug views are on hidden /_debug/ topics
                        "capabilities": ["clientPublish", "services", "connectionGraph", "assets"],
                    },
                    clock,
                ],
            ),
            Node(
                package="evader_estimation",
                executable="foxglove_debug",
                name="foxglove_debug",
                namespace="companion",
                output="screen",
                respawn=True,
                respawn_delay=0.5,
                parameters=[params, clock],
            ),
            Node(
                package="evader_perception",
                executable="bore_debug_view",
                name="bore_debug_view",
                namespace="uav",
                output="screen",
                respawn=True,
                respawn_delay=0.5,
                condition=IfCondition(LaunchConfiguration("bore_debug")),
                parameters=[params, clock],
            ),
        ]
    )
