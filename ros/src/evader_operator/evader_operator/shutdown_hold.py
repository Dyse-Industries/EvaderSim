"""Keep a process up on SIGINT until the goal servers have exited.

``evadersim down`` sends SIGINT to every companion process. The quad goal
server spends that signal landing. The page and the FPV stream use this hold
so they keep serving until both goal servers are gone. SIGTERM, or a second
SIGINT, exits immediately. Launch escalates to SIGTERM after the same 50 s
window as the quad server.
"""

from __future__ import annotations

import signal
import threading
import time
from collections.abc import Callable, Iterable
from typing import Any

# companion.launch.py sigterm_timeout on the quad goal server. shutdown_land stops at 45 s.
HOLD_S = 50.0
POLL_S = 0.2

GOAL_NODES = (("goal_server", "/uav"), ("goal_server", "/ugv"))


def goal_servers_present(nodes: Iterable[tuple[str, str]]) -> bool:
    """True when either goal server is still in the graph."""
    present = set(nodes)
    return any(pair in present for pair in GOAL_NODES)


def hold_until_goal_servers_exit(
    present: Callable[[], bool],
    on_exit: Callable[[], None],
    *,
    hold_s: float = HOLD_S,
    poll_s: float = POLL_S,
    now: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> None:
    """Call ``on_exit`` once both goal servers are gone, or ``hold_s`` elapses."""
    deadline = now() + hold_s
    while now() < deadline:
        try:
            up = present()
        except Exception:
            break
        if not up:
            break
        sleep(poll_s)
    on_exit()


def install_shutdown_hold(
    node: Any,
    on_exit: Callable[[], None],
    *,
    hold_s: float = HOLD_S,
) -> None:
    """SIGINT waits for the goal servers. SIGTERM and a second SIGINT exit now.

    The graph is read when the signal arrives, so the node has to be spinning
    by then. ``on_exit`` shuts the context down and is safe to call more than once.
    """
    armed = threading.Event()

    def present() -> bool:
        return goal_servers_present(node.get_node_names_and_namespaces())

    def wait() -> None:
        hold_until_goal_servers_exit(present, on_exit, hold_s=hold_s)

    def on_sigint(_signum: int, _frame: object) -> None:
        if armed.is_set():
            on_exit()
            return
        armed.set()
        threading.Thread(target=wait, name="hold_for_goal_servers", daemon=True).start()

    def on_sigterm(_signum: int, _frame: object) -> None:
        on_exit()

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigterm)
