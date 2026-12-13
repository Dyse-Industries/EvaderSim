"""Arm and mode commands return while the service call is in flight."""

from __future__ import annotations

import threading
import unittest
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")

from evader_guidance.mavros_core import VehicleMavrosClient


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
