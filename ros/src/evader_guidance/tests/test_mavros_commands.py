"""Arm and mode commands return while the service call is in flight."""

from __future__ import annotations

import threading
import unittest
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")

from evader_guidance.mavros_core import UavMavrosClient, VehicleMavrosClient


def _client() -> VehicleMavrosClient:
    client = VehicleMavrosClient.__new__(VehicleMavrosClient)
    client._lock = threading.Lock()
    client._connected = True
    client._inflight = {}
    client._mode_cli = MagicMock()
    client._arm_cli = MagicMock()
    client._mode_cli.service_is_ready.return_value = True
    client._arm_cli.service_is_ready.return_value = True
    return client


def _future(*, done: bool) -> MagicMock:
    future = MagicMock()
    future.done.return_value = done
    return future


class CommandSubmitTest(unittest.TestCase):
    """One in-flight request per client, and no wait for the reply."""

    def test_mode_returns_while_the_request_is_in_flight(self) -> None:
        """A second mode command does not send until the first reply is done."""
        client = _client()
        pending = _future(done=False)
        client._mode_cli.call_async.return_value = pending
        client.command_mode("GUIDED")
        client.command_mode("GUIDED")
        self.assertEqual(client._mode_cli.call_async.call_count, 1)
        pending.done.return_value = True
        client._mode_cli.call_async.return_value = _future(done=False)
        client.command_mode("LAND")
        self.assertEqual(client._mode_cli.call_async.call_count, 2)

    def test_arm_skips_a_down_link_and_an_unready_service(self) -> None:
        """A down link or an undiscovered service does not block or send."""
        client = _client()
        client._connected = False
        client.command_arm(True)
        client._arm_cli.call_async.assert_not_called()
        client._connected = True
        client._arm_cli.service_is_ready.return_value = False
        client.command_arm(True)
        client._arm_cli.call_async.assert_not_called()


def _uav() -> UavMavrosClient:
    client = UavMavrosClient.__new__(UavMavrosClient)
    client._lock = threading.Lock()
    client._connected = None
    client._armed = False
    client._mode = ""
    client._rates_set = False
    client._pose_rate_hz = 50.0
    client.namespace = "/uav/mavros"
    client.node = MagicMock()
    client._interval_cli = MagicMock()
    client._interval_cli.service_is_ready.return_value = True

    def _accept(_hz: float) -> bool:
        client._rates_set = True
        return True

    client.request_pose_rates = MagicMock(side_effect=_accept)
    return client


def _state(*, connected: bool) -> MagicMock:
    msg = MagicMock()
    msg.connected = connected
    msg.armed = False
    msg.mode = ""
    return msg


class PoseStreamTest(unittest.TestCase):
    """The quad link requests the local-position stream when it connects."""

    def test_connect_requests_the_stream(self) -> None:
        """A connected state message asks once, at the stored rate."""
        client = _uav()
        client._on_state(_state(connected=True))
        client._on_state(_state(connected=True))
        client.request_pose_rates.assert_called_once_with(50.0)

    def test_connect_waits_for_the_interval_service(self) -> None:
        """No request until set_message_interval is ready."""
        client = _uav()
        client._interval_cli.service_is_ready.return_value = False
        client._on_state(_state(connected=True))
        client.request_pose_rates.assert_not_called()

    def test_disconnect_asks_again_on_the_next_connect(self) -> None:
        """A dropped link clears the acceptance so the next connect requests."""
        client = _uav()
        client._rates_set = True
        client._on_state(_state(connected=False))
        self.assertFalse(client._rates_set)
        client._on_state(_state(connected=True))
        client.request_pose_rates.assert_called_once_with(50.0)
