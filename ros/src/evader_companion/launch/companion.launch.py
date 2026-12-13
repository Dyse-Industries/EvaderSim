#!/usr/bin/env python
"""Companion graph. Sim and field differ only by the config file."""

import os
import time
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _positive_alt(raw: str, name: str) -> float | None:
    """A positive altitude, or None when the launch argument is empty."""
    text = raw.strip()
    if not text:
        return None
    value = float(text)
    if value <= 0.0:
        raise ValueError(f"{name} must be positive, got {raw!r}")
    return value


def _env(name: str, fallback: str) -> str:
    """Launch-argument default from the environment evadersim sets. Blank keeps the fallback."""
    value = os.environ.get(name, "").strip()
    return value or fallback


def gz_bridge(context: LaunchContext) -> list:
    """ros_gz_bridge for sim. An operator session uses the operator bridge file."""
    if context.launch_configurations["config"] != "sim":
        return []
    name = (
        "bridge_operator.yaml"
        if os.environ.get("EVADER_ORCHESTRATOR_PROC_ID", "sim") == "sim"
        else "bridge.yaml"
    )
    cfg = f"/opt/evadersim/assets/{name}"
    env = {
        "GZ_PARTITION": os.environ.get("GZ_PARTITION", "evader"),
        "RMW_FASTRTPS_PUBLICATION_MODE": "ASYNCHRONOUS",
    }
    profile = "/opt/evadersim/assets/fastdds_bridge_images.xml"
    if Path(profile).is_file():
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    return [
        ExecuteProcess(
            cmd=[
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "--ros-args",
                "-p",
                f"config_file:={cfg}",
            ],
            additional_env=env,
            output="screen",
        )
    ]


def quad_alt_override(context: LaunchContext) -> list:
    """Track altitude overrides ``follow.height_m``. Coast is stored beside it."""
    override: dict = {}
    track = _positive_alt(context.launch_configurations["quad_alt_m"], "quad_alt_m")
    coast = _positive_alt(context.launch_configurations["quad_alt_coast_m"], "quad_alt_coast_m")
    if track is not None:
        override["follow.height_m"] = track
    if coast is not None:
        override["follow.coast_height_m"] = coast
    return [override] if override else []


def description_path(model: str) -> Path | None:
    """models/<model>/model.urdf in evader_description, or None when it is not there."""
    if not model:
        return None
    try:
        share = Path(get_package_share_directory("evader_description"))
    except PackageNotFoundError:
        return None
    path = share / "models" / model / "model.urdf"
    return path if path.is_file() else None


def mounts(context: LaunchContext) -> list:
    """Static camera mounts for this config, unless the quad's URDF carries them.

    With a quad description, robot_state_publisher puts the camera frames on TF
    (uav/bore_ir_optical and the others). The field mounts are not measured yet.
    """
    quad = context.launch_configurations["quad_model"]
    if description_path(quad) is not None:
        return [LogInfo(msg=[f"companion: camera mounts from the {quad} description"])]
    name = context.launch_configurations["config"]
    path = (
        Path(get_package_share_directory("evader_companion")) / "config" / "mounts" / f"{name}.yaml"
    )
    if not path.exists():
        raise RuntimeError(f"no camera mount calibration for config:={name} ({path})")
    with path.open() as f:
        cams = yaml.safe_load(f)
    out: list = [LogInfo(msg=[f"companion: mounts {path} ({len(cams)} cameras)"])]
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
                            [FindPackageShare("evader_companion"), "config", [name, ".yaml"]]
                        )
                    )
                ],
            )
        )
    return out


def rover_model(context: LaunchContext) -> str:
    """The rover_model argument, else the estimator's rover_model in the config yaml, else ""."""
    arg = context.launch_configurations["rover_model"]
    if arg:
        return arg
    name = context.launch_configurations["config"]
    path = Path(get_package_share_directory("evader_companion")) / "config" / f"{name}.yaml"
    with path.open() as f:
        cfg = yaml.safe_load(f) or {}
    node = cfg.get("/ugv/ugv_estimator") or {}
    return str((node.get("ros__parameters") or {}).get("rover_model") or "")


def description_nodes(context: LaunchContext, model: str, namespace: str) -> list:
    """robot_state_publisher on /<ns>/robot_description (TF frames <ns>/*) + joint states.

    The URDF is the file Gazebo spawns (evader_description). Joint states are all zero:
    nothing measures them in the sim or the field.
    """
    if not model:
        return [
            LogInfo(msg=[f"companion: no {namespace} model, so no /{namespace}/robot_description"])
        ]
    path = description_path(model)
    if path is None:
        return [
            LogInfo(msg=[f"companion: no description for {model} in evader_description (rebuild?)"])
        ]
    name = context.launch_configurations["config"]
    params = str(Path(get_package_share_directory("evader_companion")) / "config" / f"{name}.yaml")
    return [
        LogInfo(msg=[f"companion: /{namespace}/robot_description from {path}"]),
        field_node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=namespace,
            parameters=[
                params,
                {"robot_description": path.read_text(), "frame_prefix": f"{namespace}/"},
            ],
        ),
        field_node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            namespace=namespace,
            parameters=[params],
        ),
    ]


def rover_description(context: LaunchContext) -> list:
    """The rover's URDF on /ugv/robot_description; the estimator's map -> ugv/base_link places it."""
    return description_nodes(context, rover_model(context), "ugv")


def quad_description(context: LaunchContext) -> list:
    """The quad's URDF on /uav/robot_description; mavros' map -> uav/base_link places it."""
    return description_nodes(context, context.launch_configurations["quad_model"], "uav")


# RGB streams stay live for the operator. The sim model poses are Foxglove-only. The
# generated IR views (reproduction, semantic image) are left out too: replay draws them
# again from the recorded inputs. The foxglove_debug views need no entry here: their
# /_debug/ topics are hidden, and ros2 bag record skips hidden topics.
_BAG_EXCLUDE = (
    "/uav/bore_ir/reproduction",
    "/uav/bore_ir/semantic_image",
    "/uav/bore_rgb/image_raw",
    "/uav/fwd_rgb/image_raw",
    "/uav/fpv/bore_rgb",
    "/uav/fpv/mux_rgb",
    "/sim/overview/image_raw",
    "/sim/ugv/pose",
    "/sim/uav/pose",
)


def recorder(context: LaunchContext) -> list:
    """MCAP+zstd bag of all topics except RGB streams, sim model poses and generated views.

    Bore IR stays full rate for detector replay. Same in sim and field.
    """
    if context.launch_configurations["record"] != "true":
        return [LogInfo(msg=["companion: bag recording disabled (record:=false)"])]
    cfg = context.launch_configurations
    stamp = cfg["bag_stamp"] or time.strftime("%Y-%m-%d_%H-%M-%S")
    out = str(Path(cfg["bag_dir"]) / stamp)
    cmd = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        out,
        "--compression-mode",
        "file",
        "--compression-format",
        "zstd",
        "--all-topics",
        "--exclude-topics",
        *_BAG_EXCLUDE,
    ]
    if context.launch_configurations["config"] == "sim":
        cmd.append("--use-sim-time")
    return [
        LogInfo(msg=[f"companion: bag {out}"]),
        ExecuteProcess(cmd=cmd, output="screen"),
    ]


def field_node(**kwargs: object) -> Node:
    """Required field node: respawn on crash so a single death does not end the stack."""
    kwargs.setdefault("output", "screen")
    kwargs.setdefault("respawn", True)
    kwargs.setdefault("respawn_delay", 2.0)
    return Node(**kwargs)


SLOTS = {
    "beacon_detector": {
        "package": "evader_perception",
        "executable": "beacon_detector",
        "namespace": "uav",
        "remappings": [
            ("image_raw", "/uav/bore_ir/image_raw"),
            ("camera_info", "/uav/bore_ir/camera_info"),
            ("observation", "/uav/beacon/observation"),
        ],
    },
    "ugv_estimator": {
        "package": "evader_estimation",
        "executable": "ugv_estimator",
        "namespace": "ugv",
        "remappings": [],
    },
    "setpoint_controller": {
        "package": "evader_guidance",
        "executable": "uav_setpoint_controller",
        "namespace": "uav",
        "remappings": [],
    },
}


def slot_node(
    slot: str,
    parameters: list,
    package: str | None = None,
    executable: str | None = None,
    **kwargs: object,
) -> Node:
    """One companion node by slot. package/executable swap the program; name, namespace, remaps stay."""
    s = SLOTS[slot]
    return field_node(
        package=package or s["package"],
        executable=executable or s["executable"],
        name=slot,
        namespace=s["namespace"],
        parameters=parameters,
        remappings=s["remappings"],
        **kwargs,
    )


def generate_launch_description() -> LaunchDescription:
    """Build the companion launch description."""
    config = LaunchConfiguration("config")
    share = FindPackageShare("evader_companion")
    params = PathJoinSubstitution([share, "config", [config, ".yaml"]])
    router = PathJoinSubstitution([share, "config", "mavlink-router", [config, ".conf"]])

    def mavros(vehicle: str) -> Node:
        return field_node(
            package="mavros",
            executable="mavros_node",
            name="mavros",
            namespace=vehicle,
            parameters=[
                params,
                PathJoinSubstitution([share, "config", "mavros", f"{vehicle}.yaml"]),
            ],
        )

    def operator_ui(context: LaunchContext) -> list:
        """Browser operator console and FPV publisher. Sim remaps car RC to SITL UDP."""
        cfg = context.launch_configurations["config"]
        bridge_args = ["--host", "0.0.0.0", "--port", "8090"]
        if cfg == "sim":
            bridge_args += [
                "--gz-controls",
                "--gz-controls-host",
                "127.0.0.1",
                "--gz-controls-port",
                "8091",
                "--car-rc-backend",
                "udp",
                "--car-rc-udp-host",
                "127.0.0.1",
                "--car-rc-udp-port",
                "5511",
            ]
        else:
            bridge_args += ["--car-rc-backend", "radio", "--car-rc-device", ""]
        op_params = {
            "follow_car.duration_s": float(context.launch_configurations["follow_duration_s"]),
        }
        alt_raw = context.launch_configurations["quad_alt_m"].strip()
        if alt_raw:
            op_params["follow.height_m"] = float(alt_raw)
        return [
            field_node(
                package="evader_operator",
                executable="operator_bridge",
                name="operator_bridge",
                arguments=bridge_args,
                parameters=[op_params],
                # SIGINT holds the page until the goal servers exit. SIGTERM is this
                # window, the same one the quad server uses to finish LAND.
                sigterm_timeout="50",
            ),
            field_node(
                package="evader_operator",
                executable="fpv",
                name="fpv",
                parameters=[
                    params,
                    {"down_reliable": context.launch_configurations["fpv_reliable"] == "true"},
                ],
                sigterm_timeout="50",
            ),
        ]

    def car_view_nodes(context: LaunchContext) -> list:
        """Beacon detector and car estimator. A non-empty rover_model argument replaces the yaml's."""
        rover = context.launch_configurations["rover_model"]
        node_params: list = [params]
        if rover:
            node_params.append({"rover_model": rover})
        return [
            slot_node("beacon_detector", node_params),
            slot_node("ugv_estimator", node_params),
        ]

    def debug_view(context: LaunchContext) -> list:
        """Developer views: the IR reproduction and semantic image, the /_debug views, Foxglove."""
        rover = context.launch_configurations["rover_model"]
        node_params: list = [params]
        if rover:
            node_params.append({"rover_model": rover})
        out: list = [
            field_node(
                package="evader_perception",
                executable="bore_debug_view",
                name="bore_debug_view",
                namespace="uav",
                parameters=node_params,
            ),
            field_node(
                package="evader_estimation",
                executable="foxglove_debug",
                name="foxglove_debug",
                namespace="companion",
                parameters=node_params,
            ),
        ]
        if context.launch_configurations["foxglove"] == "true":
            out.append(
                field_node(
                    package="foxglove_bridge",
                    executable="foxglove_bridge",
                    name="foxglove_bridge",
                    # include_hidden: the foxglove_debug views are on hidden /_debug/ topics.
                    parameters=[
                        params,
                        {
                            "port": 8765,
                            "include_hidden": True,
                            "capabilities": [
                                "clientPublish",
                                "services",
                                "connectionGraph",
                                "assets",
                            ],
                        },
                    ],
                )
            )
        return out

    def guidance_nodes(context: LaunchContext) -> list:
        """UAV setpoint controller and the quad and car goal servers.

        A non-empty quad_alt_m argument overrides follow.height_m (the track altitude).
        quad_alt_coast_m sets follow.coast_height_m. The follow law reads height_m.
        """
        alt_override = quad_alt_override(context)
        return [
            slot_node("setpoint_controller", [params, *alt_override]),
            field_node(
                package="evader_guidance",
                executable="uav_goal_server",
                name="goal_server",
                namespace="uav",
                parameters=[params, *alt_override],
                # shutdown_land waits for disarm while the process is still up.
                sigterm_timeout="50",
            ),
            field_node(
                package="evader_guidance",
                executable="ugv_goal_server",
                name="goal_server",
                namespace="ugv",
                parameters=[params],
            ),
        ]

    # Every node added here takes `parameters=[params]`.
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config", choices=["sim", "field"], description="Environment config: sim or field"
            ),
            DeclareLaunchArgument(
                "record",
                default_value=_env("EVADER_ROS_RECORD", "true"),
                choices=["true", "false"],
                description="Record a bag of the companion's topics",
            ),
            DeclareLaunchArgument(
                "bag_dir",
                default_value=_env("EVADER_ROS_BAG_DIR", "/log"),
                description="Folder for the bag",
            ),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value=_env("EVADER_ORCHESTRATOR_RUN_ID", ""),
                description="Run id in the bag name; empty uses the time at launch",
            ),
            DeclareLaunchArgument(
                "rover_model",
                default_value=_env("EVADER_ROS_ROVER_MODEL", ""),
                description=(
                    "Rover registry name for the detector and estimator "
                    "(evadersim_rover, evadersim_rover_heavy); empty keeps the config's"
                ),
            ),
            DeclareLaunchArgument(
                "quad_model",
                default_value=_env("EVADER_ROS_QUAD_MODEL", ""),
                description=(
                    "Quad description in evader_description (evadersim_quad): published on "
                    "/uav/robot_description and the source of the camera mounts; empty uses "
                    "config/mounts/<config>.yaml"
                ),
            ),
            DeclareLaunchArgument(
                "quad_alt_m",
                default_value=_env("EVADER_ROS_QUAD_ALT_M", ""),
                description="Track altitude setpoint in meters; empty keeps follow.height_m",
            ),
            DeclareLaunchArgument(
                "quad_alt_coast_m",
                default_value=_env("EVADER_ROS_QUAD_ALT_COAST_M", ""),
                description="Coast altitude setpoint in meters; empty keeps follow.coast_height_m",
            ),
            DeclareLaunchArgument(
                "fpv_reliable",
                default_value=_env("EVADER_ROS_FPV_RELIABLE", "false"),
                description="Reliable bore camera feed into the FPV node (operator sim session)",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="true",
                choices=["true", "false"],
                description="Run foxglove_bridge on port 8765 (it sends only what a client subscribes to)",
            ),
            DeclareLaunchArgument(
                "follow_duration_s",
                default_value=_env("EVADER_ROS_FOLLOW_DURATION_S", "3600.0"),
                description="FollowCar duration_s for operator-started follows",
            ),
            LogInfo(msg=["companion: config ", config, " params ", params]),
            OpaqueFunction(function=gz_bridge),
            ExecuteProcess(
                # Ignore launch's SIGINT so the router outlives the goal server's LAND burst;
                # launch's SIGTERM 10 s later stops it.
                cmd=["bash", "-c", 'trap "" INT; exec mavlink-routerd -c "$0"', router],
                output="screen",
                sigterm_timeout="10",
            ),
            mavros("uav"),
            mavros("ugv"),
            OpaqueFunction(function=mounts),
            OpaqueFunction(function=recorder),
            OpaqueFunction(function=operator_ui),
            OpaqueFunction(function=car_view_nodes),
            OpaqueFunction(function=rover_description),
            OpaqueFunction(function=quad_description),
            OpaqueFunction(function=debug_view),
            field_node(
                package="evader_estimation",
                executable="run_stats",
                name="run_stats",
                namespace="companion",
                parameters=[params],
            ),
            field_node(
                package="evader_estimation",
                executable="companion_health",
                name="health",
                namespace="companion",
                parameters=[params],
            ),
            OpaqueFunction(function=guidance_nodes),
        ]
    )
