#!/usr/bin/env python
"""Replay one bag through the live detector and estimator, with the debug views."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch_ros.actions import Node


def play(context: LaunchContext) -> list:
    """The live nodes and the bag player. The bag supplies everything that is not live."""
    cfg = context.launch_configurations
    share = Path(get_package_share_directory("evader_companion"))
    params: list = [str(share / "config" / "companion.yaml")]
    if cfg["params"]:
        params.append(cfg["params"])
    params.append({"use_sim_time": True})  # the player publishes /clock

    actions: list = [
        Node(
            package="evader_description",
            executable="description_node",
            name="description",
            namespace="ugv",
            output="screen",
            parameters=[*params, {"robot": cfg["rover_model"]}],
        ),
        Node(
            package="evader_perception",
            executable="bore_debug_view",
            name="bore_debug_view",
            namespace="uav",
            output="screen",
            parameters=params,
        ),
        Node(
            package="evader_estimation",
            executable="foxglove_debug",
            name="foxglove_debug",
            namespace="companion",
            output="screen",
            parameters=params,
        ),
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[*params, {"port": 8765, "include_hidden": True}],
        ),
    ]
    # Recorded copies of what the live nodes publish stay out of playback.
    exclude = ["/parameter_events", "/ugv/robot_description", "/ugv/description/models"]

    if "beacon_detector" in cfg["nodes"]:
        actions.append(
            Node(
                package="evader_perception",
                executable="beacon_detector",
                name="beacon_detector",
                namespace="uav",
                output="screen",
                parameters=[*params, {"autostart": True}],  # no goal server here to activate it
                remappings=[
                    ("image_raw", "/uav/bore_ir/image_raw"),
                    ("camera_info", "/uav/bore_ir/camera_info"),
                    ("observation", "/uav/beacon/observation"),
                    ("crop", "/uav/beacon/crop"),
                ],
            )
        )
        exclude += ["/uav/beacon/observation", "/uav/beacon/crop"]

    if "ugv_estimator" in cfg["nodes"]:
        actions.extend(
            [
                Node(
                    package="evader_estimation",
                    executable="ugv_estimator",
                    name="ugv_estimator",
                    namespace="ugv",
                    output="screen",
                    parameters=params,
                ),
                Node(
                    package="evader_estimation",
                    executable="ugv_odom_fusion",
                    name="odom_fusion",
                    namespace="ugv",
                    output="screen",
                    parameters=params,
                ),
            ]
        )
        exclude += ["/ugv/odom", "/ugv/ugv_estimator/odom", "/ugv/track_status"]
        exclude += ["/ugv/ugv_estimator/reprojection", "/ugv/ugv_estimator/ekf_debug"]

    player = ["ros2", "bag", "play", cfg["bag"], "--clock", "--delay", "5"]
    player += ["--exclude-topics", *exclude]
    actions.append(
        ExecuteProcess(cmd=player, output="screen", on_exit=Shutdown(reason="bag finished"))
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    """``nodes`` picks what runs live; ``params`` is a YAML overlay on every live node."""
    both = "beacon_detector,ugv_estimator"
    return LaunchDescription(
        [
            DeclareLaunchArgument("bag"),
            DeclareLaunchArgument(
                "nodes", default_value=both, choices=[both, "beacon_detector", "ugv_estimator"]
            ),
            DeclareLaunchArgument("params", default_value=""),
            DeclareLaunchArgument("rover_model", default_value="evadersim_rover"),
            OpaqueFunction(function=play),
        ]
    )
