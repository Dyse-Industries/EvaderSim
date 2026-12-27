#!/usr/bin/env python
"""Live companion, in sim and in the field. ``config`` is ``sim`` or ``field``."""

import os
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage

CONFIG = Path(get_package_share_directory("evader_companion")) / "config"
MODELS = Path(get_package_share_directory("evader_description")) / "models"


def companion(context: LaunchContext) -> list:
    """Every process of the live companion."""
    cfg = context.launch_configurations
    sim = cfg["config"] == "sim"
    params = str(CONFIG / "companion.yaml")
    clock = {"use_sim_time": sim}
    rover = cfg["rover_model"]
    quad = cfg["quad_model"] or ("evadersim_quad" if sim else "")
    if not quad:
        raise RuntimeError("config:=field needs quad_model:=<name>; its URDF has the camera mounts")

    # sim.conf has no autopilot link; the two SITL ports are added here because the host varies.
    router = ["mavlink-routerd", "-c", str(CONFIG / "mavlink-router" / f"{cfg['config']}.conf")]
    if sim:
        router += ["-p", f"{cfg['mavlink_host']}:5762", "-p", f"{cfg['mavlink_host']}:5772"]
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

    for vehicle, model in (("uav", quad), ("ugv", rover)):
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
            # TF of the fixed links. The goal server publishes /<vehicle>/robot_description.
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                namespace=vehicle,
                output="screen",
                respawn=True,
                respawn_delay=0.5,
                parameters=[
                    {
                        "robot_description": (MODELS / model / "model.urdf").read_text(),
                        "frame_prefix": f"{vehicle}/",
                    },
                    clock,
                ],
                remappings=[("robot_description", "robot_state_publisher/robot_description")],
            ),
        ]

    # Detector, estimator, goal servers, health and debug views, in one process.
    evasion_sw = [ExecutableInPackage("evasion_sw", "evader_companion"), "--params-file", params]
    evasion_sw += ["--quad-model", quad, "--rover-model", rover]
    if sim:
        evasion_sw.append("--use-sim-time")
    if cfg["debug"] == "true":
        evasion_sw.append("--debug")
    actions.append(
        ExecuteProcess(
            cmd=evasion_sw, name="evasion_sw", output="screen", respawn=True, respawn_delay=0.5
        )
    )

    if cfg["debug"] == "true":
        actions.append(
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
            )
        )

    if cfg["record"] == "true":
        record = ["ros2", "bag", "record", "--storage", "mcap"]
        record += ["--storage-preset-profile", "zstd_fast"]
        record += ["--output", str(Path(cfg["bag_dir"]) / cfg["bag_stamp"])]
        if sim:
            record.append("--use-sim-time")
        # RGB streams, sim truth poses, and IR views that replay draws again.
        record += ["--all-topics", "--exclude-topics"]
        record += ["/uav/bore_rgb/image_raw", "/uav/fwd_rgb/image_raw", "/sim/overview/image_raw"]
        record += ["/uav/fpv/bore_rgb", "/uav/fpv/mux_rgb", "/sim/ugv/pose", "/sim/uav/pose"]
        record += ["/sim/adversaries/poses"]
        record += ["/uav/bore_ir/reproduction", "/uav/bore_ir/semantic_image"]
        # Outlives the goal servers' 50 s window so the bag closes with its footer.
        actions.append(ExecuteProcess(cmd=record, output="screen", sigterm_timeout="60"))

    return actions


def generate_launch_description() -> LaunchDescription:
    """Arguments default to the environment that compose sets; blank means the fallback."""
    env = os.environ.get
    flag = ["true", "false"]
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", choices=["sim", "field"]),
            DeclareLaunchArgument(
                "rover_model", default_value=env("EVADER_ROS_ROVER_MODEL") or "evadersim_rover"
            ),
            DeclareLaunchArgument("quad_model", default_value=env("EVADER_ROS_QUAD_MODEL") or ""),
            DeclareLaunchArgument(
                "debug", default_value=env("EVADER_ROS_DEBUG") or "false", choices=flag
            ),
            DeclareLaunchArgument(
                "record", default_value=env("EVADER_ROS_RECORD") or "true", choices=flag
            ),
            DeclareLaunchArgument("bag_dir", default_value=env("EVADER_ROS_BAG_DIR") or "/log"),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value=env("EVADER_ROS_RUN_ID") or time.strftime("%Y-%m-%d_%H-%M-%S"),
            ),
            # The next two change only when the companion runs on a board and the sim elsewhere.
            DeclareLaunchArgument(
                "gz_bridge", default_value=env("EVADER_ROS_GZ_BRIDGE") or "true", choices=flag
            ),
            DeclareLaunchArgument(
                "mavlink_host", default_value=env("EVADER_ROS_MAVLINK_HOST") or "127.0.0.1"
            ),
            OpaqueFunction(function=companion),
        ]
    )
