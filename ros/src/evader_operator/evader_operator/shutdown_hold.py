"""Keep a process up on SIGINT until the goal servers have exited.

``evadersim down`` sends SIGINT to every companion process. The quad goal
server spends that signal landing. Python nodes (operator page, FPV) call
:func:`install_shutdown_hold`; external processes (MAVROS, mavlink-routerd,
ros_gz_bridge) run under ``python3 -m evader_operator.shutdown_hold -- <cmd>``.
SIGTERM, or a second SIGINT, exits immediately. Launch escalates to SIGTERM
after the same 50 s window as the quad server.
"""

from __future__ import annotations

import contextlib
import os
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterable, Sequence
from typing import Any

# companion.launch.py sigterm_timeout on the quad goal server. shutdown_land stops at 45 s.
HOLD_S = 50.0
POLL_S = 0.2

GOAL_NODES = (("goal_server", "/uav"), ("goal_server", "/ugv"))
WRAPPER_PREFIX = "python3 -m evader_operator.shutdown_hold --"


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


def _terminate_pgrp(proc: subprocess.Popen[Any]) -> None:
    """Send SIGTERM to ``proc``'s process group if it is still running."""
    if proc.poll() is not None:
        return
    with contextlib.suppress(ProcessLookupError):
        os.killpg(proc.pid, signal.SIGTERM)


def run_with_shutdown_hold(
    cmd: Sequence[str],
    *,
    hold_s: float = HOLD_S,
    poll_s: float = POLL_S,
    present: Callable[[], bool] | None = None,
) -> int:
    """Run ``cmd`` in its own session, holding SIGINT until the goal servers exit.

    ``start_new_session=True`` isolates the child from launch's process-group SIGINT
    (even when the child installs its own ``rclcpp`` SIGINT handler). Once both goal
    servers leave the ROS graph (or ``hold_s`` elapses, or SIGTERM / a second SIGINT
    arrives), the child's process group receives SIGTERM.
    """
    node: Any = None
    rclpy_mod: Any = None
    if present is None:
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        rclpy_mod = rclpy
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(f"shutdown_hold_{os.getpid()}")

        def _present() -> bool:
            return goal_servers_present(node.get_node_names_and_namespaces())

        present = _present

    proc = subprocess.Popen(cmd, start_new_session=True)
    armed = threading.Event()
    stopped = threading.Event()

    def stop_child() -> None:
        if not stopped.is_set():
            stopped.set()
            _terminate_pgrp(proc)

    def wait() -> None:
        hold_until_goal_servers_exit(present, stop_child, hold_s=hold_s, poll_s=poll_s)

    def on_sigint(_signum: int, _frame: object) -> None:
        if armed.is_set():
            stop_child()
            return
        armed.set()
        threading.Thread(target=wait, name="hold_for_goal_servers", daemon=True).start()

    def on_sigterm(_signum: int, _frame: object) -> None:
        stop_child()

    prev_int = signal.signal(signal.SIGINT, on_sigint)
    prev_term = signal.signal(signal.SIGTERM, on_sigterm)
    try:
        return proc.wait()
    finally:
        signal.signal(signal.SIGINT, prev_int)
        signal.signal(signal.SIGTERM, prev_term)
        stop_child()
        if node is not None:
            node.destroy_node()
        if rclpy_mod is not None and rclpy_mod.ok():
            rclpy_mod.try_shutdown()


def main(argv: Sequence[str] | None = None) -> None:
    """CLI entry point: ``shutdown_hold [--] <cmd> [args...]``."""
    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] == "--":
        args = args[1:]
    if not args:
        raise SystemExit("usage: shutdown_hold [--] <cmd> [args...]")
    raise SystemExit(run_with_shutdown_hold(args))


if __name__ == "__main__":
    main()
