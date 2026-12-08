"""Bridge tests for the handshake, world pause order, and controller flow."""

import asyncio
import json
import socket
import struct
import unittest
from pathlib import Path
from types import SimpleNamespace

from evader_operator.bridge_test_client import connect, send
from evader_operator.browser_websocket import accept_key, read_frame
from evader_operator.car_radio import UdpCarRcRadio
from evader_operator.channel_map import ChannelMap
from evader_operator.gz_client import WorldControl
from evader_operator.mjpeg_camera_feeds import DRIVER_CAMERAS, RAW_CAMERAS
from evader_operator.operator_bridge import Bridge, Vehicle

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


class BridgeFlow(unittest.IsolatedAsyncioTestCase):
    """Controller input, release, timeout, and status against a UDP stand-in."""

    async def asyncSetUp(self) -> None:
        """AsyncSetUp for this test case."""
        self.sitl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sitl.bind(("127.0.0.1", 0))
        self.sitl.setblocking(False)
        car = ChannelMap.load(MAPS / "car.toml")
        port = self.sitl.getsockname()[1]
        car.sitl_rc_port = port
        self.world = FakeWorld()
        self.bridge = Bridge(
            [car], self.world, timeout=0.2, car_radio=UdpCarRcRadio("127.0.0.1", port)
        )
        self.server = await asyncio.start_server(self.bridge.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.bridge.run_loops())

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
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.3, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        pkts = self.packets()
        self.assertGreater(len(pkts), 5)
        self.assertEqual(pkts[-1][2], 2000)
        self.assertEqual(self.world.calls, [])
        writer.close()

    async def test_disconnect_pauses_and_reconnect_resumes(self) -> None:
        """Disconnect pauses and reconnect resumes."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        writer.close()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        self.assertIsNotNone(self.bridge.vehicles["car"].error)
        self.packets()
        await asyncio.sleep(0.1)
        self.assertEqual(self.packets(), [])
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        self.assertEqual(self.world.calls, [True, False])
        self.assertIsNone(self.bridge.vehicles["car"].error)
        writer.close()

    async def test_release_holds_neutral_and_does_not_pause(self) -> None:
        """Release holds neutral and does not pause."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.12)
        car = self.bridge.vehicles["car"]
        self.assertTrue(car.released)
        self.assertIsNone(car.error)
        self.assertEqual(self.world.calls, [])
        pkts = self.packets()
        self.assertGreater(len(pkts), 0)
        self.assertEqual(pkts[-1][2], 1500)

    async def test_retaking_a_released_car_is_not_an_error(self) -> None:
        """Retaking a released car is not an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.4)
        _, again = await connect("127.0.0.1", self.port)
        send(again, {"type": "hello", "vehicle": "car"})
        await again.drain()
        await asyncio.sleep(0.05)
        self.assertIsNone(self.bridge.vehicles["car"].error)
        self.assertEqual(self.world.calls, [])
        again.close()

    async def test_silence_is_an_error(self) -> None:
        """Silence is an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        await asyncio.sleep(0.4)
        self.assertEqual(self.world.calls, [True])
        self.assertIn("no input", self.bridge.vehicles["car"].error)
        writer.close()

    async def test_gamepad_unplugged_is_an_error(self) -> None:
        """Gamepad unplugged is an error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "input", "connected": False})
        await writer.drain()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        writer.close()

    async def test_second_controller_refused(self) -> None:
        """Second controller refused."""
        _, w1 = await connect("127.0.0.1", self.port)
        send(w1, {"type": "hello", "vehicle": "car"})
        await self.drive(w1, 0.05, source="gamepad", axes={}, buttons={})
        r2, w2 = await connect("127.0.0.1", self.port)
        send(w2, {"type": "hello", "vehicle": "car"})
        await w2.drain()
        _, payload = await asyncio.wait_for(read_frame(r2), 1)
        self.assertEqual(json.loads(payload)["type"], "refused")
        self.assertIsNone(self.bridge.vehicles["car"].error)
        w1.close()
        w2.close()

    async def test_no_input_before_first_controller(self) -> None:
        """No input before first controller."""
        await asyncio.sleep(0.3)
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.world.calls, [])

    async def test_status_reports_link_fields(self) -> None:
        """Status reports link fields plus latched track/phase/health."""
        snap = self.bridge.status()
        car = snap["vehicles"]["car"]
        self.assertIsNone(car["armed"])
        self.assertIsNone(car["mode"])
        self.assertIsNone(car["modes"])
        self.assertEqual(snap["health"]["level"], "ok")
        self.assertIsNone(snap["track"])
        self.assertIsNone(snap["phase"])
        self.assertIsNone(snap["goal"])
        self.bridge.set_track(1)
        self.bridge.set_phase("follow")
        self.bridge.set_health({"level": "warn", "checks": []})
        snap = self.bridge.status()
        self.assertEqual(snap["track"], "LOCKED")
        self.bridge.add_ros_log(3661, 200_000_000, 30, "/ugv/ugv_estimator", "track COASTING")
        self.assertEqual(
            self.bridge.ros_logs(),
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
        self.assertEqual(json.loads(body), self.bridge.ros_logs())
        self.assertEqual(snap["phase"], "follow")
        self.assertEqual(snap["health"]["level"], "warn")
        cfg = self.bridge.config()
        mode = cfg["vehicles"]["car"]["mode"]
        self.assertEqual(mode["channel"], 8)
        self.assertEqual(mode["positions"], [1165, 1295, 1425, 1555, 1685, 1815])
        self.assertEqual(mode["keys"], ["1", "2", "3", "4", "5", "6"])
        self.assertEqual(cfg["driver_cameras"], list(DRIVER_CAMERAS))
        self.assertEqual(cfg["raw_cameras"], list(RAW_CAMERAS))


class Takeover(unittest.TestCase):
    """Taking an armed copter sets mid throttle and a stick-flying mode."""

    def bridge(self) -> Bridge:
        """Bridge."""
        quad = ChannelMap.load(MAPS / "quad.toml")
        return Bridge([quad], WorldControl(enabled=False), timeout=2.0)

    def flying(self, mode: str) -> Vehicle:
        """Flying."""
        bridge = self.bridge()
        v = bridge.vehicles["quad"]
        v.link = SimpleNamespace(
            armed=True,
            mode=mode,
            slots=["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"],
            battery_pct=None,
            voltage_v=None,
        )
        return v

    def test_armed_guided_quad_enters_loiter_at_mid_throttle(self) -> None:
        """Armed guided quad enters loiter at mid throttle."""
        v = self.flying("Guided")
        self.assertEqual(v.input.pwm()[2], 1000)
        Bridge.prepare_takeover(None, v)
        pwm = v.input.pwm()
        self.assertEqual(pwm[4], 1685)
        self.assertEqual(pwm[2], 1500)

    def test_loiter_quad_stays_on_the_loiter_position(self) -> None:
        """Loiter quad stays on the loiter position."""
        v = self.flying("Loiter")
        Bridge.prepare_takeover(None, v)
        self.assertEqual(v.input.pwm()[4], 1685)
        self.assertEqual(v.input.pwm()[2], 1500)

    def test_disarmed_quad_is_left_for_the_arm_gesture(self) -> None:
        """Disarmed quad is left for the arm gesture."""
        bridge = self.bridge()
        v = bridge.vehicles["quad"]
        v.link = SimpleNamespace(
            armed=False,
            mode="Stabilize",
            slots=["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"],
            battery_pct=None,
            voltage_v=None,
        )
        Bridge.prepare_takeover(bridge, v)
        pwm = v.input.pwm()
        self.assertEqual(pwm[4], 1165)
        self.assertEqual(pwm[2], 1000)


class SeatChange(unittest.IsolatedAsyncioTestCase):
    """The world resumes when the operator takes the other vehicle."""

    async def asyncSetUp(self) -> None:
        """AsyncSetUp for this test case."""
        self.world = FakeWorld()
        maps = [ChannelMap.load(MAPS / name) for name in ("car.toml", "quad.toml")]
        for m in maps:
            m.sitl_rc_port = 9
        self.bridge = Bridge(maps, self.world, timeout=0.2)
        self.server = await asyncio.start_server(self.bridge.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.bridge.run_loops())

    async def asyncTearDown(self) -> None:
        """AsyncTearDown for this test case."""
        self.loop_task.cancel()
        self.server.close()

    async def test_taking_the_quad_resumes_after_the_car_drops(self) -> None:
        """Taking the quad resumes after the car drops."""
        _, car = await connect("127.0.0.1", self.port)
        send(car, {"type": "hello", "vehicle": "car"})
        send(
            car,
            {
                "type": "input",
                "source": "gamepad",
                "connected": True,
                "axes": {"right_trigger": 1.0},
                "buttons": {},
            },
        )
        await car.drain()
        await asyncio.sleep(0.05)
        car.close()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        self.assertEqual(self.bridge.vehicles["car"].input.pwm()[2], 2000)

        quad = self.bridge.vehicles["quad"]
        quad.link = SimpleNamespace(
            armed=True,
            mode="Guided",
            slots=["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"],
            battery_pct=None,
            voltage_v=None,
        )
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "quad"})
        send(writer, {"type": "input", "source": "keyboard", "connected": True, "keys": []})
        await writer.drain()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True, False])
        self.assertIsNone(self.bridge.vehicles["car"].error)
        self.assertTrue(self.bridge.vehicles["car"].released)
        self.assertEqual(self.bridge.vehicles["car"].input.pwm()[2], 1500)
        pwm = quad.input.pwm()
        self.assertEqual(pwm[4], 1685)
        self.assertEqual(pwm[2], 1500)
        writer.close()


class MissionActions(unittest.IsolatedAsyncioTestCase):
    """Operator mission controls dispatch start_follow_car, hover, and cancel_and_land."""

    async def test_hover_and_follow_and_cancel_dispatch_to_mission_link(self) -> None:
        """Hover, follow, and cancel each call the matching mission link method."""
        calls: list[str] = []

        class FakeMission:
            state = "active"
            goal_phase = "FOLLOW"

            async def call(self, action: str) -> tuple[bool, str]:
                calls.append(action)
                return True, "ok"

        car = ChannelMap.load(MAPS / "car.toml")
        car.sitl_rc_port = 9
        bridge = Bridge([car], FakeWorld(), timeout=0.2, mission=FakeMission())
        for act in ("start_follow_car", "hover", "cancel_and_land"):
            ok, reason = await bridge.run_control(act)
            self.assertTrue(ok)
            self.assertEqual(reason, "")
        self.assertEqual(calls, ["start_follow_car", "hover", "cancel_and_land"])


if __name__ == "__main__":
    unittest.main()
