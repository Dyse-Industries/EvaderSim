"""Console tests for the handshake, world pause order, and controller flow."""

import asyncio
import json
import socket
import struct
import unittest
from pathlib import Path

from evader_operator.bridge_test_client import connect, send
from evader_operator.browser_websocket import accept_key, read_frame
from evader_operator.channel_map import ChannelMap
from evader_operator.gz_client import WorldControl
from evader_operator.operator_bridge import OperatorConsole
from evader_operator.rover_radio import UdpRoverRcRadio

MAPS = Path(__file__).resolve().parent.parent / "maps"


class Handshake(unittest.TestCase):
    """The RFC 6455 opening handshake."""

    def test_rfc6455_example(self) -> None:
        """The sample client key from RFC 6455 yields the sample accept value."""
        self.assertEqual(accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")


class FakeWorld(WorldControl):
    """Records pause requests and never talks to Gazebo."""

    def __init__(self) -> None:
        """Initialize the test double."""
        super().__init__(enabled=False)
        self.calls = []

    async def set_paused(self, paused: bool) -> None:
        """Set paused."""
        if paused != self.paused:
            self.calls.append(paused)
        self.paused = paused


class SlowWorld(WorldControl):
    """Gazebo stand-in whose pause answers slower than its resume."""

    def __init__(self) -> None:
        """Initialize the test double."""
        super().__init__(enabled=True)
        self.gazebo_paused = False
        self.sent = []

    async def _send(self, command: str) -> bool:
        """Send."""
        paused = command == "pause"
        self.sent.append(paused)
        await asyncio.sleep(0.1 if paused else 0.01)
        self.gazebo_paused = paused
        return True


class WorldOrder(unittest.IsolatedAsyncioTestCase):
    """Pause and resume stay in the order they were asked for."""

    async def test_resume_after_pause_leaves_the_world_running(self) -> None:
        """Resume after pause leaves the world running."""
        world = SlowWorld()
        await asyncio.gather(world.set_paused(True), world.set_paused(False))
        self.assertEqual(world.sent, [True, False])
        self.assertFalse(world.gazebo_paused)
        self.assertFalse(world.paused)

    async def test_first_resume_is_sent_even_if_the_world_looks_running(self) -> None:
        """First resume is sent even if the world looks running."""
        world = SlowWorld()
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])


class ConsoleFlow(unittest.IsolatedAsyncioTestCase):
    """Controller input, release, timeout, and status against a UDP stand-in."""

    async def asyncSetUp(self) -> None:
        """AsyncSetUp for this test case."""
        self.sitl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sitl.bind(("127.0.0.1", 0))
        self.sitl.setblocking(False)
        rover = ChannelMap.load(MAPS / "rover.toml")
        port = self.sitl.getsockname()[1]
        rover.sitl_rc_port = port
        self.world = FakeWorld()
        self.console = OperatorConsole(
            rover, self.world, timeout=0.2, rover_radio=UdpRoverRcRadio("127.0.0.1", port)
        )
        self.server = await asyncio.start_server(self.console.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.console.run_loops())

    async def asyncTearDown(self) -> None:
        """AsyncTearDown for this test case."""
        self.loop_task.cancel()
        self.server.close()
        self.sitl.close()

    def packets(self) -> list[tuple[int, ...]]:
        """Packets."""
        out = []
        while True:
            try:
                out.append(struct.unpack("<16H", self.sitl.recv(64)))
            except BlockingIOError:
                return out

    async def drive(self, writer: asyncio.StreamWriter, seconds: float, **frame: object) -> None:
        """Drive."""
        end = asyncio.get_running_loop().time() + seconds
        while asyncio.get_running_loop().time() < end:
            send(writer, {"type": "input", "connected": True, **frame})
            await writer.drain()
            await asyncio.sleep(0.02)

    async def test_input_reaches_sitl_port(self) -> None:
        """Input reaches sitl port."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.3, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        pkts = self.packets()
        self.assertGreater(len(pkts), 5)
        self.assertEqual(pkts[-1][2], 2000)
        self.assertEqual(self.world.calls, [])
        writer.close()

    async def test_disconnect_pauses_and_reconnect_resumes(self) -> None:
        """Disconnect pauses and reconnect resumes."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        writer.close()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        self.assertIsNotNone(self.console.rover.error)
        self.packets()
        await asyncio.sleep(0.1)
        idle = self.packets()
        self.assertGreater(len(idle), 0)
        self.assertEqual(idle[-1][2], 1500)
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        self.assertEqual(self.world.calls, [True, False])
        self.assertIsNone(self.console.rover.error)
        writer.close()

    async def test_release_holds_neutral_and_does_not_pause(self) -> None:
        """Release holds neutral and does not pause."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.12)
        rover = self.console.rover
        self.assertTrue(rover.released)
        self.assertIsNone(rover.error)
        self.assertEqual(self.world.calls, [])
        pkts = self.packets()
        self.assertGreater(len(pkts), 0)
        self.assertEqual(pkts[-1][2], 1500)

    async def test_retaking_a_released_rover_is_not_an_error(self) -> None:
        """Retaking a released rover is not an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.4)
        _, again = await connect("127.0.0.1", self.port)
        send(again, {"type": "hello", "vehicle": "rover"})
        await again.drain()
        await asyncio.sleep(0.05)
        self.assertIsNone(self.console.rover.error)
        self.assertEqual(self.world.calls, [])
        again.close()

    async def test_silence_is_an_error(self) -> None:
        """Silence is an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        await asyncio.sleep(0.4)
        self.assertEqual(self.world.calls, [True])
        self.assertIn("no input", self.console.rover.error)
        writer.close()

    async def test_gamepad_unplugged_is_an_error(self) -> None:
        """Gamepad unplugged is an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "rover"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "input", "connected": False})
        await writer.drain()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        writer.close()

    async def test_second_controller_refused(self) -> None:
        """Second controller refused."""
        _, w1 = await connect("127.0.0.1", self.port)
        send(w1, {"type": "hello", "vehicle": "rover"})
        await self.drive(w1, 0.05, source="gamepad", axes={}, buttons={})
        r2, w2 = await connect("127.0.0.1", self.port)
        send(w2, {"type": "hello", "vehicle": "rover"})
        await w2.drain()
        _, payload = await asyncio.wait_for(read_frame(r2), 1)
        self.assertEqual(json.loads(payload)["type"], "refused")
        self.assertIsNone(self.console.rover.error)
        w1.close()
        w2.close()

    async def test_no_input_before_first_controller(self) -> None:
        """Before a controller, the rover radio idles steer and throttle."""
        await asyncio.sleep(0.3)
        pkts = self.packets()
        self.assertGreater(len(pkts), 0)
        self.assertEqual(pkts[-1][0], 1500)
        self.assertEqual(pkts[-1][2], 1500)
        self.assertEqual(self.world.calls, [])

    async def test_status_reports_session_and_goal(self) -> None:
        """Status reports the controller session plus latched track, phase, and health."""
        snap = self.console.status()
        rover = snap["rover"]
        self.assertFalse(rover["connected"])
        self.assertIsNone(rover["error"])
        self.assertNotIn("armed", rover)
        self.assertNotIn("mode", rover)
        self.assertEqual(snap["latches"], {"uav": False, "ugv": False})
        self.assertIsNone(snap["vehicles"]["rover"]["armed"])
        self.assertIsNone(snap["vehicles"]["quad"]["connected"])
        self.console.set_vehicle_state("uav", connected=True, armed=True)
        self.console.set_vehicle_state("rover", connected=True, armed=False)
        snap = self.console.status()
        self.assertEqual(snap["vehicles"]["quad"], {"armed": True, "connected": True})
        self.assertEqual(snap["vehicles"]["rover"], {"armed": False, "connected": True})
        self.assertNotIn("armed", snap["rover"])
        self.assertEqual(snap["health"]["level"], "ok")
        self.assertIsNone(snap["track"])
        self.assertIsNone(snap["phase"])
        self.assertIsNone(snap["goal"])
        self.console.set_track(1)
        self.console.set_phase("follow")
        self.console.set_health({"level": "warn", "checks": []})
        snap = self.console.status()
        self.assertEqual(snap["track"], "LOCKED")
        self.console.add_ros_log(3661, 200_000_000, 30, "/ugv/ugv_estimator", "track COASTING")
        self.assertEqual(
            self.console.ros_logs(),
            [
                {
                    "t": "01:01:01.2",
                    "level": "WARN",
                    "name": "ugv_estimator",
                    "msg": "track COASTING",
                }
            ],
        )
        reader, writer = await asyncio.open_connection("127.0.0.1", self.port)
        writer.write(b"GET /logs.json HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
        await writer.drain()
        raw = await reader.read()
        writer.close()
        body = raw.split(b"\r\n\r\n", 1)[1]
        self.assertEqual(json.loads(body), self.console.ros_logs())
        self.assertEqual(snap["phase"], "follow")
        self.assertEqual(snap["health"]["level"], "warn")
        cfg = self.console.config()
        mode = cfg["rover"]["mode"]
        self.assertEqual(mode["channel"], 8)
        self.assertEqual(mode["positions"], [1165, 1295, 1425, 1555, 1685, 1815])
        self.assertEqual(mode["keys"], ["1", "2", "3", "4", "5", "6"])
        self.assertEqual(mode["slots"], ["Manual", "Acro", "Steering", "Hold", "Loiter", "Auto"])
        self.assertNotIn("driver_cameras", cfg)
        self.assertNotIn("raw_cameras", cfg)

    async def test_latch_post_and_mission_send(self) -> None:
        """POST /latch holds the quad. A mission send clears that latch and leaves the rover latch."""
        await self._post("/latch", {"vehicle": "quad", "held": True})
        self.assertEqual(self.console.control_latches(), {"uav": True, "ugv": False})
        body = await self._post("/mission", {"action": "land"})
        self.assertFalse(body["ok"])
        self.assertEqual(self.console.control_latches(), {"uav": False, "ugv": False})

    async def _post(self, path: str, payload: dict[str, object]) -> dict[str, object]:
        raw_body = json.dumps(payload).encode()
        reader, writer = await asyncio.open_connection("127.0.0.1", self.port)
        writer.write(
            f"POST {path} HTTP/1.1\r\nHost: x\r\nContent-Type: application/json\r\n"
            f"Content-Length: {len(raw_body)}\r\nConnection: close\r\n\r\n".encode()
            + raw_body
        )
        await writer.drain()
        raw = await reader.read()
        writer.close()
        return json.loads(raw.split(b"\r\n\r\n", 1)[1])


class MissionActions(unittest.IsolatedAsyncioTestCase):
    """Operator mission controls dispatch start_follow_rover, hover, cancel, and land."""

    async def test_hover_and_follow_and_cancel_dispatch_to_mission_link(self) -> None:
        """Hover, follow, cancel, and land each call the matching mission link method."""
        calls: list[str] = []

        class FakeMission:
            state = "active"
            goal_phase = "FOLLOW"

            async def call(self, action: str) -> tuple[bool, str]:
                calls.append(action)
                return True, "ok"

        rover = ChannelMap.load(MAPS / "rover.toml")
        rover.sitl_rc_port = 9
        console = OperatorConsole(rover, FakeWorld(), timeout=0.2, mission=FakeMission())
        for act in ("start_follow_rover", "hover", "cancel", "land"):
            ok, reason = await console.run_control(act)
            self.assertTrue(ok)
            self.assertEqual(reason, "")
        self.assertEqual(calls, ["start_follow_rover", "hover", "cancel", "land"])

    async def test_quad_actions_clear_the_quad_latch(self) -> None:
        """Follow, hover, cancel, and land drop the quad latch. Pause does not."""
        rover = ChannelMap.load(MAPS / "rover.toml")
        rover.sitl_rc_port = 9
        console = OperatorConsole(rover, FakeWorld(), timeout=0.2, mission=None)
        console._explicit_latch["uav"] = True
        console._explicit_latch["ugv"] = True
        ok, reason = await console.run_control("pause")
        self.assertTrue(ok)
        self.assertTrue(console.control_latches()["uav"])
        self.assertTrue(console.control_latches()["ugv"])
        ok, reason = await console.run_control("hover")
        self.assertFalse(ok)
        self.assertEqual(reason, "mission client unavailable")
        self.assertFalse(console.control_latches()["uav"])
        self.assertTrue(console.control_latches()["ugv"])

    async def test_rover_latch_follows_the_session_and_an_explicit_hold(self) -> None:
        """The rover session holds the rover latch. Releasing it clears an explicit hold too."""
        rover = ChannelMap.load(MAPS / "rover.toml")
        rover.sitl_rc_port = 9
        console = OperatorConsole(rover, FakeWorld(), timeout=0.2)
        self.assertIsNone(await console.set_latch("nope", True))
        self.assertEqual(await console.set_latch("quad", True), "uav")
        self.assertTrue(console.control_latches()["uav"])
        self.assertEqual(await console.set_latch("rover", True), "ugv")
        self.assertTrue(console.control_latches()["ugv"])
        console.rover.client = object()
        self.assertTrue(console.control_latches()["ugv"])
        await console.release(console.rover)
        self.assertTrue(console.rover.released)
        self.assertFalse(console.control_latches()["ugv"])
        self.assertTrue(console.control_latches()["uav"])
        console.rover.released = False
        console._explicit_latch["ugv"] = True
        self.assertEqual(await console.set_latch("ugv", False), "ugv")
        self.assertTrue(console.rover.released)
        self.assertFalse(console.control_latches()["ugv"])


if __name__ == "__main__":
    unittest.main()
