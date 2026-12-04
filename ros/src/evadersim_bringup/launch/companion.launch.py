#!/usr/bin/env python
"""Companion graph. Sim and field differ only by the config file."""

import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def mounts(context: LaunchContext) -> list[Node]:
    """Static camera mounts for this config. The field mounts are not measured yet."""
    name = context.launch_configurations["config"]
    path = (
        Path(get_package_share_directory("evadersim_bringup"))
        / "config"
        / "mounts"
        / f"{name}.yaml"
    )
    if not path.exists():
        raise RuntimeError(f"no camera mount calibration for config:={name} ({path})")
    with path.open() as f:
        cams = yaml.safe_load(f)
    out = []
    for cam in cams.values():
        x, y, z = cam["xyz"]
        qx, qy, qz, qw = cam["quat_xyzw"]
        out.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                output="screen",
                arguments=[
                    "--x",
                    str(x),
                    "--y",
                    str(y),
                    "--z",
                    str(z),
                    "--qx",
                    str(qx),
                    "--qy",
                    str(qy),
                    "--qz",
                    str(qz),
                    "--qw",
                    str(qw),
                    "--frame-id",
                    cam["parent"],
                    "--child-frame-id",
                    cam["child"],
                ],
                parameters=[
                    context.perform_substitution(
                        PathJoinSubstitution(
                            [FindPackageShare("evadersim_bringup"), "config", [name, ".yaml"]]
                        )
                    )
                ],
            )
        )
    return out


def recorder(context: LaunchContext) -> list[ExecuteProcess]:
    """Bag of every topic except raw camera frames, in <bag_dir>/<date-time>_<label>. Same in sim and field."""
    if context.launch_configurations["record"] != "true":
        return []
    cfg = context.launch_configurations
    stamp = cfg["bag_stamp"] or time.strftime("%Y-%m-%d_%H-%M-%S")
    out = str(Path(cfg["bag_dir"]) / f"{stamp}_{cfg['bag_label']}")
    cmd = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        out,
        "--all-topics",
        "--exclude-regex",
        "image_raw",
    ]
    if context.launch_configurations["config"] == "sim":
        cmd.append("--use-sim-time")
    return [ExecuteProcess(cmd=cmd, output="screen")]


def generate_launch_description() -> LaunchDescription:
    """Build the companion launch description."""
    config = LaunchConfiguration("config")
    share = FindPackageShare("evadersim_bringup")
    params = PathJoinSubstitution([share, "config", [config, ".yaml"]])
    router = PathJoinSubstitution([share, "config", "mavlink-router", [config, ".conf"]])

    def mavros(vehicle: str) -> Node:
        return Node(
            package="mavros",
            executable="mavros_node",
            name="mavros",
            namespace=vehicle,
            output="screen",
            parameters=[
                params,
                PathJoinSubstitution([share, "config", "mavros", f"{vehicle}.yaml"]),
            ],
        )

    # Every node added here takes `parameters=[params]`.
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config", choices=["sim", "field"], description="Environment config: sim or field"
            ),
            DeclareLaunchArgument(
                "record",
                default_value="true",
                choices=["true", "false"],
                description="Record a bag of the companion's topics",
            ),
            DeclareLaunchArgument(
                "bag_dir", default_value="/log", description="Folder for the bag"
            ),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value="",
                description="Date and time in the bag name; empty uses the time at launch",
            ),
            DeclareLaunchArgument(
                "bag_label",
                default_value="companion",
                description="Run and case in the bag name, e.g. track_air_ground__n3_e0_h0",
            ),
            LogInfo(msg=["companion: params ", params]),
            ExecuteProcess(cmd=["mavlink-routerd", "-c", router], output="screen"),
            mavros("uav"),
            mavros("ugv"),
            OpaqueFunction(function=mounts),
            OpaqueFunction(function=recorder),
            Node(
                package="evadersim_perception",
                executable="beacon_detector",
                name="beacon_detector",
                namespace="uav",
                output="screen",
                parameters=[params],
                remappings=[
                    ("image_raw", "/uav/bore_ir/image_raw"),
                    ("camera_info", "/uav/bore_ir/camera_info"),
                    ("observation", "/uav/beacon/observation"),
                ],
            ),
            Node(
                package="evadersim_estimation",
                executable="ugv_estimator",
                name="ugv_estimator",
                namespace="ugv",
                output="screen",
                parameters=[params],
            ),
            Node(
                package="evadersim_planning",
                executable="uav_setpoint_controller",
                name="setpoint_controller",
                namespace="uav",
                output="screen",
                parameters=[params],
            ),
            Node(
                package="evadersim_planning",
                executable="uav_goal_server",
                name="goal_server",
                namespace="uav",
                output="screen",
                parameters=[params],
            ),
        ]
    )
