"""Action client for the quad and rover goal servers.

The operator console dispatches registered AP-mode actions with OPERATOR
authority, cross-client ``~/cancel``, or ``/uav/goal_server/land``.
"""

from __future__ import annotations

import asyncio
import threading
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from evader_py.goals import SWEEP_SHAPES, SWEEP_SIZES, SWEEP_SPEEDS, shape_enu_waypoints

from .action_schema import apply_options, describe_goal

OPERATOR_AUTHORITY = 2
_SHAPE_OPTION_KEYS = frozenset({"shape", "size", "speed", "seed"})


def shape_presets_config() -> dict[str, Any]:
    """JSON-serializable validation/sweep shape presets for ``/config.json``."""
    return {
        "names": list(SWEEP_SHAPES),
        "sizes": dict(SWEEP_SIZES),
        "speeds": dict(SWEEP_SPEEDS),
    }


@dataclass(frozen=True)
class ActionSpec:
    """One operator-invokable ROS action and its introspected option schema."""

    name: str
    label: str
    vehicle: str
    kind: str
    action_type: type[Any]
    client: Any
    schema: dict[str, Any]
    prepare: Callable[[Any, Mapping[str, Any]], None] | None = None


class OperatorClient:
    """Sends registered AP-mode actions on ``/uav/goal_server`` and ``/ugv/goal_server``."""

    def __init__(self, node: Any) -> None:
        """Create the action/service clients, odom sub, and introspected Goal schemas."""
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger

        from evader_interfaces.action import (
            UavFollow,
            UavGuided,
            UavHover,
            UgvAuto,
            UgvGuided,
            UgvManual,
        )
        from evader_interfaces.srv import CancelGoal

        node.declare_parameter("follow_rover.duration_s", 3600.0)
        self._node = node
        self._Trigger = Trigger
        self._CancelGoal = CancelGoal
        self._lock = threading.Lock()
        self._ugv_pose: tuple[float, float] | None = None
        self._vehicles: dict[str, dict[str, Any]] = {
            "uav": {"state": "idle", "goal_phase": "", "handle": None, "done": True, "gen": 0},
            "ugv": {"state": "idle", "goal_phase": "", "handle": None, "done": True, "gen": 0},
        }
        node.create_subscription(Odometry, "/ugv/odom", self._on_ugv_odom, 10)
        self._land = node.create_client(Trigger, "/uav/goal_server/land")
        self._cancel_clients = {
            "uav": node.create_client(CancelGoal, "/uav/goal_server/cancel"),
            "ugv": node.create_client(CancelGoal, "/ugv/goal_server/cancel"),
        }

        specs = (
            ActionSpec(
                name="start_follow_rover",
                label="Follow (UAV)",
                vehicle="uav",
                kind="follow",
                action_type=UavFollow,
                client=ActionClient(node, UavFollow, "/uav/goal_server/follow"),
                schema=describe_goal(
                    "start_follow_rover",
                    "Follow (UAV)",
                    "uav",
                    UavFollow.Goal,
                    builtin_hints={
                        "height_m": "server follow.height_m",
                        "coast_height_m": "server follow.coast_height_m",
                    },
                ),
                prepare=self._prepare_follow,
            ),
            ActionSpec(
                name="hover",
                label="Hover (UAV)",
                vehicle="uav",
                kind="hover",
                action_type=UavHover,
                client=ActionClient(node, UavHover, "/uav/goal_server/hover"),
                schema=describe_goal(
                    "hover",
                    "Hover (UAV)",
                    "uav",
                    UavHover.Goal,
                    builtin_hints={"target.pose.position.z": "last goal altitude"},
                ),
                prepare=self._prepare_hover,
            ),
            ActionSpec(
                name="uav_guided",
                label="Guided (UAV)",
                vehicle="uav",
                kind="guided",
                action_type=UavGuided,
                client=ActionClient(node, UavGuided, "/uav/goal_server/guided"),
                schema=describe_goal(
                    "uav_guided",
                    "Guided (UAV)",
                    "uav",
                    UavGuided.Goal,
                    builtin_hints={"target.pose.position.z": "last goal altitude"},
                ),
                prepare=self._prepare_uav_guided,
            ),
            ActionSpec(
                name="ugv_manual",
                label="Manual (UGV)",
                vehicle="ugv",
                kind="manual",
                action_type=UgvManual,
                client=ActionClient(node, UgvManual, "/ugv/goal_server/manual"),
                schema=describe_goal(
                    "ugv_manual",
                    "Manual (UGV)",
                    "ugv",
                    UgvManual.Goal,
                ),
                prepare=self._prepare_ugv_manual,
            ),
            ActionSpec(
                name="ugv_guided",
                label="Guided (UGV)",
                vehicle="ugv",
                kind="guided",
                action_type=UgvGuided,
                client=ActionClient(node, UgvGuided, "/ugv/goal_server/guided"),
                schema=describe_goal(
                    "ugv_guided",
                    "Guided (UGV)",
                    "ugv",
                    UgvGuided.Goal,
                ),
                prepare=self._prepare_ugv_guided,
            ),
            ActionSpec(
                name="ugv_auto",
                label="Auto (UGV)",
                vehicle="ugv",
                kind="auto",
                action_type=UgvAuto,
                client=ActionClient(node, UgvAuto, "/ugv/goal_server/auto"),
                schema=describe_goal(
                    "ugv_auto",
                    "Auto (UGV)",
                    "ugv",
                    UgvAuto.Goal,
                ),
                prepare=self._prepare_ugv_auto,
            ),
        )
        self._specs: dict[str, ActionSpec] = {spec.name: spec for spec in specs}

    @property
    def state(self) -> str:
        """UAV mission state for status reporting."""
        with self._lock:
            return str(self._vehicles["uav"]["state"])

    @property
    def goal_phase(self) -> str:
        """UAV goal phase for status reporting."""
        with self._lock:
            return str(self._vehicles["uav"]["goal_phase"])

    def vehicle_goal_status(self, vehicle: str) -> dict[str, str]:
        """State and phase for ``uav`` or ``ugv``."""
        with self._lock:
            slot = self._vehicles[vehicle]
            return {"state": str(slot["state"]), "phase": str(slot["goal_phase"])}

    def ugv_pose(self) -> tuple[float, float] | None:
        """Latest rover ENU ``(x, y)`` from ``/ugv/odom``, or None."""
        with self._lock:
            return self._ugv_pose

    def _on_ugv_odom(self, msg: Any) -> None:
        p = msg.pose.pose.position
        with self._lock:
            self._ugv_pose = (float(p.x), float(p.y))

    def schemas(self) -> list[dict[str, Any]]:
        """JSON-serializable action descriptors for ``/config.json``."""
        return [spec.schema for spec in self._specs.values()]

    def shapes(self) -> dict[str, Any]:
        """JSON-serializable sweep shape presets for ``/config.json``."""
        return shape_presets_config()

    def vehicle_for(self, action: str | None) -> str | None:
        """Vehicle latch cleared before dispatching ``action``, or None."""
        if action in ("cancel", "land"):
            return "uav"
        if action == "cancel_ugv":
            return "ugv"
        spec = self._specs.get(action or "")
        return None if spec is None else spec.vehicle

    def build_goal(
        self, action: str, options: Mapping[str, Any] | None = None
    ) -> tuple[ActionSpec, Any]:
        """Validate ``options`` and build the ROS Goal message for ``action``."""
        spec = self._specs.get(action)
        if spec is None:
            raise ValueError(f"unknown mission action {action!r}")
        opts = dict(options) if options else {}
        goal = spec.action_type.Goal()
        if spec.prepare is not None:
            spec.prepare(goal, opts)
        schema_opts = (
            {k: v for k, v in opts.items() if k not in _SHAPE_OPTION_KEYS}
            if action in ("ugv_auto", "ugv_manual") and "shape" in opts
            else opts
        )
        apply_options(goal, schema_opts, spec.schema)
        return spec, goal

    def _prepare_operator_authority(self, goal: Any, options: Mapping[str, Any]) -> None:
        if hasattr(goal, "authority") and "authority" not in options:
            goal.authority = OPERATOR_AUTHORITY

    def _prepare_follow(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        if "duration_s" not in options or options["duration_s"] in (None, ""):
            goal.duration_s = float(self._node.get_parameter("follow_rover.duration_s").value)

    def _prepare_hover(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        goal.target.header.frame_id = "map"
        if hasattr(goal, "current_xy") and "current_xy" not in options:
            goal.current_xy = True
        if "hold_s" not in options or options["hold_s"] in (None, ""):
            goal.hold_s = float(self._node.get_parameter("follow_rover.duration_s").value)
        if not any(k.startswith("target.pose.orientation.") for k in options):
            goal.target.pose.orientation.x = 0.0
            goal.target.pose.orientation.y = 0.0
            goal.target.pose.orientation.z = 0.0
            goal.target.pose.orientation.w = 0.0

    def _prepare_uav_guided(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        goal.target.header.frame_id = "map"
        if not any(k.startswith("target.pose.orientation.") for k in options):
            goal.target.pose.orientation.x = 0.0
            goal.target.pose.orientation.y = 0.0
            goal.target.pose.orientation.z = 0.0
            goal.target.pose.orientation.w = 0.0

    def _prepare_ugv_guided(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        goal.target.header.frame_id = "map"

    def _shape_waypoints_from_odom(
        self, options: Mapping[str, Any]
    ) -> tuple[list[float], list[float], list[float]]:
        pose = self.ugv_pose()
        if pose is None:
            raise ValueError("no rover pose: /ugv/odom not received")
        shape = str(options.get("shape") or "")
        size_label = str(options.get("size") or "small")
        speed_label = str(options.get("speed") or "nominal")
        raw_seed = options.get("seed", 0)
        if isinstance(raw_seed, bool):
            raise ValueError("seed must be an integer")
        try:
            seed = int(raw_seed) if raw_seed not in (None, "") else 0
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid seed {raw_seed!r}") from exc
        return shape_enu_waypoints(
            shape,
            size_label,
            speed_label,
            origin_x=pose[0],
            origin_y=pose[1],
            seed=seed,
        )

    def _prepare_ugv_manual(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        if "shape" not in options:
            return
        xs, ys, vs = self._shape_waypoints_from_odom(options)
        goal.x = xs[1:]
        goal.y = ys[1:]
        if "speed_mps" not in options:
            goal.speed_mps = float(vs[0])

    def _prepare_ugv_auto(self, goal: Any, options: Mapping[str, Any]) -> None:
        self._prepare_operator_authority(goal, options)
        if "shape" not in options:
            return
        xs, ys, vs = self._shape_waypoints_from_odom(options)
        goal.x = xs
        goal.y = ys
        goal.v = vs

    async def call(self, action: str, options: Mapping[str, Any] | None = None) -> tuple[bool, str]:
        """Dispatch a registered action with optional ``options``, or cancel/land."""
        if action == "cancel":
            return await self._cancel("uav")
        if action == "cancel_ugv":
            return await self._cancel("ugv")
        if action == "land":
            return await self._request_land()
        try:
            spec, goal = self.build_goal(action, options)
        except ValueError as exc:
            return False, str(exc)
        return await self._send(spec.vehicle, spec.client, goal, spec.kind)

    async def _send(self, vehicle: str, client: Any, goal: Any, kind: str) -> tuple[bool, str]:
        if not client.server_is_ready():
            ready = await asyncio.get_running_loop().run_in_executor(
                None, client.wait_for_server, 2.0
            )
            if not ready:
                return False, "goal server not ready"
        with self._lock:
            slot = self._vehicles[vehicle]
            slot["gen"] += 1
            gen = int(slot["gen"])
        fut = client.send_goal_async(
            goal, feedback_callback=lambda msg: self._on_feedback(vehicle, gen, msg)
        )
        accepted = await self._wait(fut, 30.0)
        if accepted is None or not accepted.accepted:
            return False, "goal rejected"
        with self._lock:
            slot = self._vehicles[vehicle]
            if gen != slot["gen"]:
                return True, "preempted"
            slot["handle"] = accepted
            slot["done"] = False
            slot["state"] = "active"
            slot["goal_phase"] = kind
        accepted.get_result_async().add_done_callback(lambda r: self._on_result(vehicle, gen, r))
        return True, "accepted"

    def _on_feedback(self, vehicle: str, gen: int, msg: Any) -> None:
        phase = str(getattr(getattr(msg, "feedback", None), "phase", "") or "")
        with self._lock:
            slot = self._vehicles[vehicle]
            if gen != slot["gen"]:
                return
            if phase:
                slot["goal_phase"] = phase

    def _on_result(self, vehicle: str, gen: int, fut: Any) -> None:
        fut.result()
        with self._lock:
            slot = self._vehicles[vehicle]
            if gen != slot["gen"]:
                return
            slot["handle"] = None
            slot["done"] = True
            slot["state"] = "idle"
            slot["goal_phase"] = ""

    async def _cancel(self, vehicle: str = "uav") -> tuple[bool, str]:
        """Cancel the active goal via cross-client ``~/cancel`` with OPERATOR authority."""
        cli = self._cancel_clients[vehicle]
        if cli.service_is_ready() or await asyncio.get_running_loop().run_in_executor(
            None, cli.wait_for_service, 2.0
        ):
            fut = cli.call_async(self._CancelGoal.Request(authority=OPERATOR_AUTHORITY))
            res = await self._wait(fut, 15.0)
            if res is not None:
                with self._lock:
                    slot = self._vehicles[vehicle]
                    slot["gen"] += 1
                    slot["handle"] = None
                    slot["done"] = True
                    slot["state"] = "idle"
                    slot["goal_phase"] = ""
                return bool(res.success), str(res.message or "")
        with self._lock:
            slot = self._vehicles[vehicle]
            handle, done = slot["handle"], slot["done"]
        if handle is None or done:
            return True, "no goal"
        handle.cancel_goal_async()
        return True, "cancel requested"

    async def _request_land(self) -> tuple[bool, str]:
        """Ask the goal server to land. Arrival at the hover point is not required."""
        if not self._land.service_is_ready():
            ready = await asyncio.get_running_loop().run_in_executor(
                None, self._land.wait_for_service, 2.0
            )
            if not ready:
                return False, "goal server not ready"
        fut = self._land.call_async(self._Trigger.Request())
        res = await self._wait(fut, 150.0)
        if res is None:
            return False, "land timed out"
        return bool(res.success), str(res.message or "")

    async def _wait(self, fut: Any, timeout_s: float) -> Any:
        loop = asyncio.get_running_loop()
        end = loop.time() + timeout_s
        while not fut.done() and loop.time() < end:
            await asyncio.sleep(0.05)
        return fut.result() if fut.done() else None
