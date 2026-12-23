#!/usr/bin/env python
"""Standalone sim-only operator console and FPV publisher.

Reads camera frames directly from Gazebo transport (``camera_transport:=gz``)
with no ``ros_gz_bridge`` feedthrough.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch the operator bridge and FPV nodes."""
    camera_transport = LaunchConfiguration("camera_transport")
    follow_duration_s = LaunchConfiguration("follow_duration_s")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_transport",
                default_value="gz",
                choices=["gz", "ros"],
                description="Camera input transport for FPV: gz (direct) or ros",
            ),
            DeclareLaunchArgument(
                "follow_duration_s",
                default_value="3600.0",
                description="FollowRover duration_s for operator-started follows",
            ),
            Node(
                package="evader_operator",
                executable="operator_bridge",
                name="operator_bridge",
                output="screen",
                arguments=[
                    "--host",
                    "0.0.0.0",
                    "--port",
                    "8090",
                    "--gz-controls",
                    "--gz-controls-host",
                    "127.0.0.1",
                    "--gz-controls-port",
                    "8091",
                    "--rover-rc-backend",
                    "udp",
                    "--rover-rc-udp-host",
                    "127.0.0.1",
                    "--rover-rc-udp-port",
                    "5511",
                ],
                parameters=[{"use_sim_time": True, "follow_rover.duration_s": follow_duration_s}],
            ),
            Node(
                package="evader_operator",
                executable="fpv",
                name="fpv",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "camera_transport": camera_transport,
                    }
                ],
            ),
        ]
    )
