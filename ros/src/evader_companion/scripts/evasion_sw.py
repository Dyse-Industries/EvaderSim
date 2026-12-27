#!/usr/bin/env python3
"""Single-process companion runtime hosting all Evader Python ROS 2 nodes.

Runs perception, estimation, guidance, and optional debug views on one shared
``MultiThreadedExecutor`` and isolates ``CompanionHealth`` on its own dedicated
executor thread so health monitoring cannot be blocked by algorithm callbacks.
"""

from __future__ import annotations

import argparse
import contextlib
import signal
import threading
from collections.abc import Sequence

import rclpy
from rclpy.duration import Duration
from rclpy.executors import (
    ExternalShutdownException,
    MultiThreadedExecutor,
    SingleThreadedExecutor,
)
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformListener

from evader_estimation.companion_health import CompanionHealth
from evader_estimation.ugv_estimator import UgvEstimator
from evader_estimation.ugv_odom_fusion import UgvOdomFusion
from evader_guidance.uav_goal_server import UavGoalServer
from evader_guidance.ugv_goal_server import UgvGoalServer
from evader_perception.beacon_detector import BeaconDetector

_BEACON_REMAPS: tuple[tuple[str, str], ...] = (
    ("image_raw", "/uav/bore_ir/image_raw"),
    ("camera_info", "/uav/bore_ir/camera_info"),
    ("observation", "/uav/beacon/observation"),
    ("crop", "/uav/beacon/crop"),
)


def _node_kwargs(
    params_file: str,
    *,
    namespace: str,
    use_sim_time: bool,
    node_name: str | None = None,
    remappings: Sequence[tuple[str, str]] = (),
    extra_params: Sequence[Parameter] = (),
) -> dict[str, object]:
    cli_args = ["--ros-args", "--params-file", params_file]
    if node_name is not None:
        cli_args += ["-r", f"__node:={node_name}"]
    for src, dst in remappings:
        cli_args += ["-r", f"{src}:={dst}"]
    overrides = [Parameter("use_sim_time", value=use_sim_time), *extra_params]
    return {
        "namespace": namespace,
        "cli_args": cli_args,
        "parameter_overrides": overrides,
    }


def _parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run all Evader Python companion nodes.")
    parser.add_argument("--params-file", required=True, help="Path to companion.yaml.")
    parser.add_argument("--use-sim-time", action="store_true", help="Enable ROS sim clock.")
    parser.add_argument(
        "--quad-model", default="", help="Quad description name for /uav/goal_server."
    )
    parser.add_argument(
        "--rover-model", default="", help="Rover description name for /ugv/goal_server."
    )
    parser.add_argument(
        "--debug",
        action="store_true",
        help="Also host bore_debug_view and foxglove_debug in this process.",
    )
    parser.add_argument(
        "--threads", type=int, default=4, help="Worker threads for goal-server executor."
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> None:
    """Spin all Evader Python nodes in one process with dedicated health and fast-path threads."""
    ns = _parse_args(argv)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    params = ns.params_file
    sim_time = bool(ns.use_sim_time)

    # One shared TF buffer and listener (no spin_thread) avoids duplicate /tf subscriptions
    # and extra hidden nodes/threads inside the same Python process.
    tf_buffer = Buffer(cache_time=Duration(seconds=10.0))

    health = CompanionHealth(
        **_node_kwargs(params, namespace="/companion", node_name="health", use_sim_time=sim_time)
    )
    detector = BeaconDetector(
        **_node_kwargs(
            params,
            namespace="/uav",
            node_name="beacon_detector",
            use_sim_time=sim_time,
            remappings=_BEACON_REMAPS,
        )
    )
    estimator = UgvEstimator(
        tf_buffer=tf_buffer,
        **_node_kwargs(params, namespace="/ugv", node_name="ugv_estimator", use_sim_time=sim_time),
    )
    odom_fusion = UgvOdomFusion(
        **_node_kwargs(params, namespace="/ugv", node_name="odom_fusion", use_sim_time=sim_time),
    )
    _tf_listener = TransformListener(tf_buffer, estimator, spin_thread=False)
    uav_goal = UavGoalServer(
        **_node_kwargs(
            params,
            namespace="/uav",
            node_name="goal_server",
            use_sim_time=sim_time,
            extra_params=[Parameter("robot", value=ns.quad_model)],
        )
    )
    ugv_goal = UgvGoalServer(
        **_node_kwargs(
            params,
            namespace="/ugv",
            node_name="goal_server",
            use_sim_time=sim_time,
            extra_params=[Parameter("robot", value=ns.rover_model)],
        )
    )

    fast_nodes: list[Node] = [detector, estimator, odom_fusion]
    goal_nodes: list[Node] = [uav_goal, ugv_goal]
    if ns.debug:
        from evader_estimation.foxglove_debug import FoxgloveDebug
        from evader_perception.bore_debug_view import BoreDebugView

        goal_nodes.extend(
            [
                BoreDebugView(
                    tf_buffer=tf_buffer,
                    **_node_kwargs(
                        params,
                        namespace="/uav",
                        node_name="bore_debug_view",
                        use_sim_time=sim_time,
                    ),
                ),
                FoxgloveDebug(
                    tf_buffer=tf_buffer,
                    **_node_kwargs(
                        params,
                        namespace="/companion",
                        node_name="foxglove_debug",
                        use_sim_time=sim_time,
                    ),
                ),
            ]
        )

    health_ex = SingleThreadedExecutor()
    health_ex.add_node(health)
    fast_ex = SingleThreadedExecutor()
    for node in fast_nodes:
        fast_ex.add_node(node)
    goal_ex = MultiThreadedExecutor(num_threads=max(3, ns.threads))
    for node in goal_nodes:
        goal_ex.add_node(node)

    def _spin(executor: SingleThreadedExecutor) -> None:
        with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
            executor.spin()

    health_thread = threading.Thread(
        target=_spin, args=(health_ex,), name="companion_health", daemon=True
    )
    fast_thread = threading.Thread(
        target=_spin, args=(fast_ex,), name="perception_estimation", daemon=True
    )
    health_thread.start()
    fast_thread.start()

    landing = threading.Event()

    def _land_then_stop() -> None:
        uav_goal.shutdown_land()
        rclpy.try_shutdown()

    def _on_signal(_signum: int, _frame: object) -> None:
        if not landing.is_set():
            landing.set()
            threading.Thread(target=_land_then_stop, name="land_on_shutdown", daemon=True).start()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        goal_ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        uav_goal.shutdown_land()
        goal_ex.shutdown()
        fast_ex.shutdown()
        health_ex.shutdown()
        fast_thread.join(timeout=2.0)
        health_thread.join(timeout=2.0)
        del _tf_listener
        for node in (*goal_nodes, *fast_nodes, health):
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
