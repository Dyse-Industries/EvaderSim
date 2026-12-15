"""SIGINT hold: the page stays up while a goal server is still in the graph."""

import os
import signal
import sys
import threading
import time

from evader_operator.shutdown_hold import (
    goal_servers_present,
    hold_until_goal_servers_exit,
    run_with_shutdown_hold,
)


def test_either_goal_server_counts() -> None:
    """The quad server alone, or the rover server alone, keeps the hold."""
    assert goal_servers_present([("goal_server", "/uav")])
    assert goal_servers_present([("goal_server", "/ugv"), ("fpv", "/")])
    assert not goal_servers_present([("fpv", "/"), ("operator_bridge", "/")])


def test_exits_once_both_goal_servers_are_gone() -> None:
    """The hold ends on the first poll that sees neither server."""
    clock = {"t": 0.0}
    seen = {"n": 0}
    exited: list[str] = []

    def present() -> bool:
        seen["n"] += 1
        return seen["n"] < 3

    def sleep(dt: float) -> None:
        clock["t"] += dt

    hold_until_goal_servers_exit(
        present,
        lambda: exited.append("exit"),
        hold_s=10.0,
        poll_s=0.2,
        now=lambda: clock["t"],
        sleep=sleep,
    )
    assert exited == ["exit"]
    assert seen["n"] == 3
    assert clock["t"] == 0.4


def test_timeout_exits_while_a_server_remains() -> None:
    """A server that never leaves ends the hold at the deadline."""
    clock = {"t": 0.0}
    exited: list[str] = []

    def sleep(dt: float) -> None:
        clock["t"] += dt

    hold_until_goal_servers_exit(
        lambda: True,
        lambda: exited.append("exit"),
        hold_s=0.5,
        poll_s=0.2,
        now=lambda: clock["t"],
        sleep=sleep,
    )
    assert exited == ["exit"]
    assert clock["t"] >= 0.5


def test_wrapper_holds_child_on_sigint_until_servers_exit() -> None:
    """SIGINT keeps the child alive while goal servers are present, then stops it."""
    servers_up = threading.Event()
    servers_up.set()
    polled = threading.Event()

    def present() -> bool:
        polled.set()
        return servers_up.is_set()

    def send_sigint_then_release() -> None:
        time.sleep(0.1)
        os.kill(os.getpid(), signal.SIGINT)
        assert polled.wait(timeout=2.0)
        time.sleep(0.15)
        servers_up.clear()

    t = threading.Thread(target=send_sigint_then_release, daemon=True)
    t.start()
    t0 = time.monotonic()
    rc = run_with_shutdown_hold(
        [sys.executable, "-c", "import time; time.sleep(10)"],
        hold_s=5.0,
        poll_s=0.05,
        present=present,
    )
    elapsed = time.monotonic() - t0
    t.join(timeout=2.0)
    assert rc == -signal.SIGTERM
    assert 0.2 <= elapsed < 2.0


def test_wrapper_exits_immediately_on_sigterm() -> None:
    """SIGTERM stops the child without waiting for the goal servers."""

    def send_sigterm() -> None:
        time.sleep(0.1)
        os.kill(os.getpid(), signal.SIGTERM)

    t = threading.Thread(target=send_sigterm, daemon=True)
    t.start()
    t0 = time.monotonic()
    rc = run_with_shutdown_hold(
        [sys.executable, "-c", "import time; time.sleep(10)"],
        hold_s=5.0,
        poll_s=0.05,
        present=lambda: True,
    )
    elapsed = time.monotonic() - t0
    t.join(timeout=2.0)
    assert rc == -signal.SIGTERM
    assert elapsed < 1.5
