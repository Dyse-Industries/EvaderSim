"""Configure, activate, and deactivate managed lifecycle nodes over their services."""

from __future__ import annotations

from collections.abc import Sequence

from lifecycle_msgs.msg import State as LifeState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

from evader_ros.mavros import call_service


def _already(state_id: int, transition: int) -> bool:
    """True when ``state_id`` already satisfies ``transition``."""
    inactive = LifeState.PRIMARY_STATE_INACTIVE
    active = LifeState.PRIMARY_STATE_ACTIVE
    if transition == Transition.TRANSITION_CONFIGURE:
        return state_id in (inactive, active)
    if transition == Transition.TRANSITION_ACTIVATE:
        return state_id == active
    if transition == Transition.TRANSITION_DEACTIVATE:
        return state_id != active
    return False


class ManagedNodes:
    """Bring named lifecycle nodes up in order and down in reverse."""

    def __init__(
        self, node: Node, names: Sequence[str], callback_group: object | None = None
    ) -> None:
        """Create get_state and change_state clients for each managed node."""
        self._node = node
        self._names = tuple(names)
        self._life = {
            name: (
                node.create_client(GetState, f"{name}/get_state", callback_group=callback_group),
                node.create_client(
                    ChangeState, f"{name}/change_state", callback_group=callback_group
                ),
            )
            for name in self._names
        }

    def up(self) -> str | None:
        """Configure then activate. The return is an error string, or None."""
        for name in self._names:
            if not self._transition(name, Transition.TRANSITION_CONFIGURE):
                return f"{name}: configure failed"
            self._node.get_logger().info(f"{name} configured")
            if not self._transition(name, Transition.TRANSITION_ACTIVATE):
                return f"{name}: activate failed"
            self._node.get_logger().info(f"{name} activated")
        return None

    def down(self) -> None:
        """Deactivate managed nodes in reverse order. Errors are logged."""
        for name in reversed(self._names):
            if self._transition(name, Transition.TRANSITION_DEACTIVATE):
                self._node.get_logger().info(f"{name} deactivated")
            else:
                self._node.get_logger().error(f"{name}: deactivate failed")

    def _transition(self, name: str, transition: int) -> bool:
        get_cli, change_cli = self._life[name]
        st = call_service(get_cli, GetState.Request())
        if st is None:
            return False
        if _already(st.current_state.id, transition):
            return True
        req = ChangeState.Request()
        req.transition.id = transition
        resp = call_service(change_cli, req)
        return bool(resp and resp.success)
