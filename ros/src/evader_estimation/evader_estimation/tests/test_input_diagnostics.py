"""Estimator diagnostics use the MAVROS diagnostic_updater name and one array."""

import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time

from evader_estimation.input_diagnostics import (
    diagnostic_hardware_id,
    diagnostic_status_name,
    make_diagnostic,
    publish_diagnostics,
)


def test_hardware_id_is_the_mavros_uas() -> None:
    """The quad is uas:///uas1 and the rover is uas:///uas2."""
    assert diagnostic_hardware_id("/uav") == "uas:///uas1"
    assert diagnostic_hardware_id("/ugv") == "uas:///uas2"
    assert diagnostic_hardware_id("/", "ugv_estimator") == "uas:///uas2"
    assert diagnostic_hardware_id("/") == "none"


def test_status_name_matches_updater_form() -> None:
    """The status name is the fully qualified node, a colon, and the task."""
    assert diagnostic_status_name("/ugv/ugv_estimator", "command") == "/ugv/ugv_estimator: command"


class _Pub:
    """Records the one array a publish sends."""

    def __init__(self) -> None:
        self.msg = None

    def publish(self, msg: object) -> None:
        self.msg = msg


def test_tasks_share_one_array() -> None:
    """Command and observation statuses go out in a single DiagnosticArray."""
    pub = _Pub()
    hwid = diagnostic_hardware_id("/ugv")
    publish_diagnostics(
        pub,
        Time(),
        [
            make_diagnostic("/ugv/ugv_estimator", "command", hwid, 0, "ok", rate_hz="10.0"),
            make_diagnostic("/ugv/ugv_estimator", "obs", hwid, 0, "unavailable"),
        ],
    )
    assert pub.msg is not None
    assert [status.name for status in pub.msg.status] == [
        "/ugv/ugv_estimator: command",
        "/ugv/ugv_estimator: obs",
    ]
    assert {status.hardware_id for status in pub.msg.status} == {"uas:///uas2"}
    assert pub.msg.status[0].values[0].key == "rate_hz"
    assert pub.msg.status[0].values[0].value == "10.0"
