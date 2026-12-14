"""SIGINT hold: the page stays up while a goal server is still in the graph."""

from evader_operator.shutdown_hold import goal_servers_present, hold_until_goal_servers_exit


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
