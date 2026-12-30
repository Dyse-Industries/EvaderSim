"""Diagnostics use the MAVROS diagnostic_updater name and hardware id."""

import pytest

pytest.importorskip("rclpy")

from evader_ros.diagnostics import diagnostic_hardware_id, diagnostic_status_name


def test_hardware_id_is_the_mavros_uas() -> None:
    """The quad is uas:///uas1 and the rover is uas:///uas2."""
    assert diagnostic_hardware_id("/uav") == "uas:///uas1"
    assert diagnostic_hardware_id("/ugv") == "uas:///uas2"
    assert diagnostic_hardware_id("/", "uav_goal_server") == "uas:///uas1"
    assert diagnostic_hardware_id("/", "ugv_goal_server") == "uas:///uas2"
    assert diagnostic_hardware_id("/", "evader_estimator") == "uas:///uas2"
    assert diagnostic_hardware_id("/") == "none"


def test_status_name_matches_updater_form() -> None:
    """The status name is the fully qualified node, a colon, and the task."""
    assert diagnostic_status_name("/uav/goal_server", "goal") == "/uav/goal_server: goal"
    assert (
        diagnostic_status_name("/ugv/evader_estimator", "command")
        == "/ugv/evader_estimator: command"
    )
