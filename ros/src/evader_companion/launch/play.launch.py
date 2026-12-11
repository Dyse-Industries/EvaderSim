#!/usr/bin/env python
"""Play one MCAP into the companion's node builders."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

_spec = importlib.util.spec_from_file_location(
    "companion_launch", Path(__file__).with_name("companion.launch.py")
)
companion = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(companion)

LIFECYCLE = ("beacon_detector", "setpoint_controller")  # the goal server configures these live
# Topics a slot publishes. Playback leaves them out so the live node is the only publisher.
OUTPUTS = {
    "beacon_detector": ["/uav/beacon/observation", "/uav/beacon_detector/resolved_config"],
    "ugv_estimator": [
        "/ugv/odom",
        "/ugv/track_status",
        "/ugv/ugv_estimator/reprojection",
        "/ugv/ugv_estimator/resolved_config",
    ],
    "setpoint_controller": [
        "/uav/mavros/setpoint_position/local",
        "/uav/mavros/setpoint_velocity/cmd_vel",
    ],
}


def play(context: LaunchContext) -> list:
    """Live slot nodes, lifecycle bring-up, and the bag player."""
    cfg = context.launch_configurations
    share = Path(get_package_share_directory("evader_companion"))
    yaml_path = share / "config" / f"{cfg['config']}.yaml"
    slots = [s for s in cfg["nodes"].split(",") if s]
    replace = dict(r.split(":", 1) for r in cfg["replace"].split(",") if r)
    bad = (set(slots) - set(companion.SLOTS)) | (set(replace) - set(slots))
    if bad:
        raise RuntimeError(f"play: unknown or unstarted slots {sorted(bad)}")
    out: list = []
    exclude: list = []
    for slot in slots:
        params: list = [str(yaml_path)]
        if cfg["rover_model"] and slot != "setpoint_controller":
            params.append({"rover_model": cfg["rover_model"]})
        if cfg["params"]:
            params.append(cfg["params"])
        pkg, exe = replace[slot].split("/", 1) if slot in replace else (None, None)
        out.append(companion.slot_node(slot, params, package=pkg, executable=exe, respawn=False))
        exclude += OUTPUTS[slot]
        if slot in LIFECYCLE:
            node = f"/{companion.SLOTS[slot]['namespace']}/{slot}"
            out.append(
                ExecuteProcess(
                    cmd=[
                        "bash",
                        "-c",
                        f"for i in $(seq 30); do ros2 lifecycle set {node} configure && break;"
                        f" sleep 1; done && ros2 lifecycle set {node} activate",
                    ],
                    output="screen",
                )
            )
    player = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "play",
            cfg["bag"],
            "--clock",
            "--delay",
            "5",
            *(["--exclude-topics", *exclude] if exclude else []),
        ],
        output="screen",
    )

    # Developer views, as in companion.launch.py debug_view. Neither is in the bag: the IR
    # images are excluded from recording and the /_debug topics are hidden.
    debug_params: list = [str(yaml_path)]
    if cfg["rover_model"]:
        debug_params.append({"rover_model": cfg["rover_model"]})
    out += [
        companion.field_node(
            package="evader_perception",
            executable="bore_debug_view",
            name="bore_debug_view",
            namespace="uav",
            respawn=False,
            parameters=debug_params,
        ),
        companion.field_node(
            package="evader_estimation",
            executable="foxglove_debug",
            name="foxglove_debug",
            namespace="companion",
            respawn=False,
            parameters=debug_params,
        ),
    ]
    out += [
        companion.field_node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            respawn=False,
            parameters=[str(yaml_path), {"port": 8765, "include_hidden": True}],
        ),
        player,
        RegisterEventHandler(
            OnProcessExit(
                target_action=player,
                on_exit=[EmitEvent(event=Shutdown(reason="bag finished"))],
            )
        ),
    ]
    return out


def generate_launch_description() -> LaunchDescription:
    """Build the replay launch description."""
    args = {
        "bag": None,
        "config": "sim",
        "nodes": "beacon_detector,ugv_estimator,setpoint_controller",
        "replace": "",
        "params": "",
        "rover_model": "",
        "quad_model": "",
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(k) if v is None else DeclareLaunchArgument(k, default_value=v)
            for k, v in args.items()
        ]
        + [OpaqueFunction(function=play)]
    )
