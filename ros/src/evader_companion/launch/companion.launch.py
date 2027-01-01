#!/usr/bin/env python
"""Live companion, in sim and in the field. ``config`` is ``sim`` or ``field``."""

import os
import socket
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage

CONFIG = Path(get_package_share_directory("evader_companion")) / "config"


def companion(context: LaunchContext) -> list:
    """Every process of the live companion."""
    cfg = context.launch_configurations
    sim = cfg["config"] == "sim"
    params = str(CONFIG / "companion.yaml")
    clock = {"use_sim_time": sim}
    rover = cfg["rover_model"]
    quad = cfg["quad_model"] or ("quad" if sim else "")
    if not quad:
        raise RuntimeError("config:=field needs quad_model:=<name>; its URDF has the camera mounts")

    terrain = cfg["terrain"]
    if not terrain:
        raise RuntimeError("terrain:=<name> is required; it names the terrain parameter file")

    # sim.conf has no autopilot link; the two SITL ports are added here because the host varies.
    router = ["mavlink-routerd", "-c", str(CONFIG / "mavlink-router" / f"{cfg['config']}.conf")]
    if sim:
        host = socket.gethostbyname(cfg["mavlink_host"])
        router += ["-p", f"{host}:5762", "-p", f"{host}:5772"]
    actions: list = [ExecuteProcess(cmd=router, output="screen")]

    if sim and cfg["gz_bridge"] == "true":
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                output="screen",
                parameters=[{"config_file": str(CONFIG / "gz_bridge" / "bridge.yaml")}],
            )
        )

    for vehicle in ("uav", "ugv"):
        actions += [
            Node(
                package="mavros",
                executable="mavros_node",
                name="mavros",
                namespace=f"{vehicle}/mavros",
                output="screen",
                respawn=True,
                respawn_delay=0.5,
                parameters=[params, str(CONFIG / "mavros" / f"{vehicle}.yaml"), clock],
            ),
        ]

    # Detector, estimator, goal servers and health, in one process.
    evasion_sw = [ExecutableInPackage("evasion_sw", "evader_companion"), "--params-file", params]
    evasion_sw += ["--quad-model", quad, "--rover-model", rover, "--terrain", terrain]
    if sim:
        evasion_sw.append("--use-sim-time")
    actions.append(
        ExecuteProcess(
            cmd=evasion_sw, name="evasion_sw", output="screen", respawn=True, respawn_delay=0.5
        )
    )

    foxglove_launch = (
        Path(get_package_share_directory("evader_companion")) / "launch" / "foxglove.launch.py"
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(foxglove_launch)),
            launch_arguments=[("config", cfg["config"])],
            condition=IfCondition(
                AndSubstitution(
                    LaunchConfiguration("debug"),
                    NotSubstitution(LaunchConfiguration("headless")),
                )
            ),
        )
    )

    if cfg["record"] == "true":
        record = ["ros2", "bag", "record", "--storage", "mcap"]
        record += ["--storage-preset-profile", "zstd_fast"]
        record += ["--output", str(Path(cfg["bag_dir"]) / cfg["bag_stamp"])]
        if sim:
            record.append("--use-sim-time")
        # FPV and overview streams, sim truth poses, and IR views that replay draws again.
        record += ["--all-topics", "--exclude-topics"]
        record += ["/sim/overview/image_raw"]
        record += ["/uav/fpv/bore_rgb", "/sim/ugv/pose", "/sim/uav/pose"]
        record += ["/sim/adversaries/poses", "/ugv/robot_description", "/uav/robot_description"]
        record += ["/uav/bore_ir/reproduction", "/uav/bore_ir/semantic_image"]
        # Outlives the goal servers' 50 s window so the bag closes with its footer.
        actions.append(ExecuteProcess(cmd=record, output="screen", sigterm_timeout="60"))

    operator_launch = (
        Path(get_package_share_directory("evader_operator")) / "launch" / "operator.launch.py"
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(operator_launch)),
            condition=IfCondition(
                AndSubstitution(
                    LaunchConfiguration("operator"),
                    NotSubstitution(LaunchConfiguration("headless")),
                )
            ),
        )
    )

    return actions


def generate_launch_description() -> LaunchDescription:
    """Arguments default to the environment that compose sets; blank means the fallback."""
    env = os.environ.get
    flag = ["true", "false"]
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", choices=["sim", "field"]),
            DeclareLaunchArgument(
                "rover_model", default_value=env("EVADER_ROVER_MODEL") or "rover"
            ),
            DeclareLaunchArgument("quad_model", default_value=env("EVADER_QUAD_MODEL") or ""),
            DeclareLaunchArgument("terrain", default_value=env("EVADER_TERRAIN") or ""),
            DeclareLaunchArgument(
                "debug", default_value=env("EVADER_DEBUG") or "false", choices=flag
            ),
            DeclareLaunchArgument(
                "record", default_value=env("EVADER_RECORD") or "true", choices=flag
            ),
            DeclareLaunchArgument(
                "operator", default_value=env("EVADER_OPERATOR") or "true", choices=flag
            ),
            DeclareLaunchArgument(
                "headless", default_value=env("EVADER_HEADLESS") or "false", choices=flag
            ),
            DeclareLaunchArgument("bag_dir", default_value=env("EVADER_BAG_DIR") or "/log"),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value=env("EVADER_RUN_ID") or time.strftime("%Y-%m-%d_%H-%M-%S"),
            ),
            # The next two change only when the companion runs on a board and the sim elsewhere.
            DeclareLaunchArgument(
                "gz_bridge", default_value=env("EVADER_GZ_BRIDGE") or "true", choices=flag
            ),
            DeclareLaunchArgument(
                "mavlink_host", default_value=env("EVADER_MAVLINK_HOST") or "127.0.0.1"
            ),
            OpaqueFunction(function=companion),
        ]
    )
