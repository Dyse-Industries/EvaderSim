"""Bridge tests for the handshake, world pause order, and controller flow."""

import asyncio
import json
import socket
import struct
import unittest
from pathlib import Path

from evader_web_ui.bridge import Bridge, Vehicle, WorldControl
from evader_web_ui.camera import DRIVER_CAMERAS, RAW_CAMERAS
from evader_web_ui.channel_map import ChannelMap
from evader_web_ui.link import VehicleLink
from evader_web_ui.test_client import connect, send
from evader_web_ui.websocket import accept_key, read_frame

MAPS = Path(__file__).resolve().parent.parent / "maps"


class Handshake(unittest.TestCase):
    """The RFC 6455 opening handshake."""

    def test_rfc6455_example(self) -> None:
        """The sample client key from RFC 6455 yields the sample accept value."""
        # Example key and answer from RFC 6455 section 1.3
        self.assertEqual(accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")


class FakeWorld(WorldControl):
    """Records pause requests and never talks to Gazebo."""

    def __init__(self) -> None:
        """Start unpaused, with no requests recorded."""
        super().__init__(None)
        self.calls = []

    async def set_paused(self, paused: bool) -> None:
        """Record a pause or resume when the state changes."""
        if paused != self.paused:
            self.calls.append(paused)
        self.paused = paused


class SlowWorld(WorldControl):
    """Gazebo stand-in whose pause answers slower than its resume, the order that
    left the world paused while the bridge thought it was running.
    """

    def __init__(self) -> None:
        """Start with the stand-in world running and no requests sent."""
        super().__init__("test")
        self.gazebo_paused = False
        self.sent = []

    async def _request(self, paused: bool) -> bool:
        self.sent.append(paused)
        await asyncio.sleep(0.1 if paused else 0.01)
        self.gazebo_paused = paused
        return True


class WorldOrder(unittest.IsolatedAsyncioTestCase):
    """Pause and resume stay in the order they were asked for."""

    async def test_resume_after_pause_leaves_the_world_running(self) -> None:
        """A resume asked during a slow pause still leaves the world running."""
        world = SlowWorld()
        await asyncio.gather(world.set_paused(True), world.set_paused(False))
        self.assertEqual(world.sent, [True, False])
        self.assertFalse(world.gazebo_paused)
        self.assertFalse(world.paused)

    async def test_first_resume_is_sent_even_if_the_world_looks_running(self) -> None:
        """The first resume is sent even when the world already looks running."""
        world = SlowWorld()
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])


class BridgeFlow(unittest.IsolatedAsyncioTestCase):
    """Controller input, release, timeout, and status against a UDP stand-in."""

    async def asyncSetUp(self) -> None:
        """Serve the car map against a local UDP socket."""
        # Point the car at a local UDP socket standing in for SITL.
        self.sitl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sitl.bind(("127.0.0.1", 0))
        self.sitl.setblocking(False)
        car = ChannelMap.load(MAPS / "car.toml")
        car.sitl_rc_port = self.sitl.getsockname()[1]
        self.world = FakeWorld()
        self.bridge = Bridge([car], self.world, timeout=0.2)
        self.server = await asyncio.start_server(self.bridge.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.bridge.run_loops())

    async def asyncTearDown(self) -> None:
        """Cancel the send loop and close the server and socket."""
        self.loop_task.cancel()
        self.server.close()
        self.sitl.close()

    def packets(self) -> list[tuple[int, ...]]:
        """RC packets waiting on the stand-in socket."""
        out = []
        while True:
            try:
                out.append(struct.unpack("<16H", self.sitl.recv(64)))
            except BlockingIOError:
                return out

    async def drive(self, writer: asyncio.StreamWriter, seconds: float, **frame: object) -> None:
        """Send input frames for a number of seconds."""
        end = asyncio.get_running_loop().time() + seconds
        while asyncio.get_running_loop().time() < end:
            send(writer, {"type": "input", "connected": True, **frame})
            await writer.drain()
            await asyncio.sleep(0.02)

    async def test_input_reaches_sitl_port(self) -> None:
        """A held trigger shows up as a pulse width on the SITL port."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.3, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        pkts = self.packets()
        self.assertGreater(len(pkts), 5)
        self.assertEqual(pkts[-1][2], 2000)
        self.assertEqual(self.world.calls, [])
        writer.close()

    async def test_disconnect_pauses_and_reconnect_resumes(self) -> None:
        """Dropping the page pauses the world, and a new page resumes it."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        writer.close()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        self.assertIsNotNone(self.bridge.vehicles["car"].error)
        self.packets()
        await asyncio.sleep(0.1)
        self.assertEqual(self.packets(), [])  # nothing sent while in error
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        self.assertEqual(self.world.calls, [True, False])
        self.assertIsNone(self.bridge.vehicles["car"].error)
        writer.close()

    async def test_release_holds_neutral_and_does_not_pause(self) -> None:
        """A release holds neutral throttle and does not pause the world."""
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
        """Connecting again after a release is not a controller error."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.4)  # longer than the 0.2 s timeout
        _, again = await connect("127.0.0.1", self.port)
        send(again, {"type": "hello", "vehicle": "car"})
        await again.drain()
        await asyncio.sleep(0.05)  # inside the timeout, before the page sends input
        self.assertIsNone(self.bridge.vehicles["car"].error)
        self.assertEqual(self.world.calls, [])
        again.close()

    async def test_silence_is_an_error(self) -> None:
        """Stopping input for longer than the timeout pauses the world."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        await asyncio.sleep(0.4)  # longer than the 0.2 s timeout
        self.assertEqual(self.world.calls, [True])
        self.assertIn("no input", self.bridge.vehicles["car"].error)
        writer.close()

    async def test_gamepad_unplugged_is_an_error(self) -> None:
        """A gamepad that reports itself disconnected pauses the world."""
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "input", "connected": False})
        await writer.drain()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        writer.close()

    async def test_second_controller_refused(self) -> None:
        """A second controller for the same vehicle is refused."""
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
        """Nothing is sent before the first controller connects."""
        await asyncio.sleep(0.3)
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.world.calls, [])

    async def test_status_reports_link_fields(self) -> None:
        """Status and config carry the link fields and the car mode switch."""
        car = self.bridge.status()["vehicles"]["car"]
        self.assertIsNone(car["armed"])
        self.assertIsNone(car["mode"])
        self.assertIsNone(car["modes"])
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
        """A bridge loaded with the quad map."""
        quad = ChannelMap.load(MAPS / "quad.toml")
        return Bridge([quad], WorldControl(None), timeout=2.0)

    def flying(self, mode: str) -> Vehicle:
        """An armed quad sitting in the given mode."""
        bridge = self.bridge()
        self.addCleanup(bridge.udp.close)
        v = bridge.vehicles["quad"]
        v.link = VehicleLink("copter")
        v.link.armed = True
        v.link.mode = mode
        v.link.slots = ["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"]
        return v

    def test_armed_guided_quad_enters_loiter_at_mid_throttle(self) -> None:
        """An armed Guided quad moves to Loiter at mid throttle."""
        v = self.flying("Guided")
        self.assertEqual(v.input.pwm()[2], 1000)  # keyboard throttle starts low
        Bridge.prepare_takeover(None, v)
        pwm = v.input.pwm()
        self.assertEqual(pwm[4], 1685)  # Loiter, switch position 5
        self.assertEqual(pwm[2], 1500)

    def test_loiter_quad_stays_on_the_loiter_position(self) -> None:
        """A quad already in Loiter stays on the Loiter switch position."""
        v = self.flying("Loiter")
        Bridge.prepare_takeover(None, v)
        self.assertEqual(v.input.pwm()[4], 1685)
        self.assertEqual(v.input.pwm()[2], 1500)

    def test_disarmed_quad_is_left_for_the_arm_gesture(self) -> None:
        """A disarmed quad keeps low throttle for the arm gesture."""
        bridge = self.bridge()
        self.addCleanup(bridge.udp.close)
        v = bridge.vehicles["quad"]
        v.link = VehicleLink("copter")
        v.link.armed = False
        v.link.mode = "Stabilize"
        v.link.slots = ["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"]
        Bridge.prepare_takeover(bridge, v)
        pwm = v.input.pwm()
        self.assertEqual(pwm[4], 1165)
        self.assertEqual(pwm[2], 1000)


class SeatChange(unittest.IsolatedAsyncioTestCase):
    """The world resumes when the operator takes the other vehicle."""

    async def asyncSetUp(self) -> None:
        """Serve a bridge with the car and the quad."""
        self.world = FakeWorld()
        maps = [ChannelMap.load(MAPS / name) for name in ("car.toml", "quad.toml")]
        for m in maps:
            m.sitl_rc_port = 9  # discard; this test checks bridge state, not packets
        self.bridge = Bridge(maps, self.world, timeout=0.2, sitl_host="127.0.0.1")
        self.server = await asyncio.start_server(self.bridge.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.bridge.run_loops())

    async def asyncTearDown(self) -> None:
        """Cancel the send loop and close the server."""
        self.loop_task.cancel()
        self.server.close()

    async def test_taking_the_quad_resumes_after_the_car_drops(self) -> None:
        """Taking the quad after the car drops resumes the world and holds the car."""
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
        quad.link = VehicleLink("copter")
        quad.link.armed = True
        quad.link.mode = "Guided"
        quad.link.slots = ["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"]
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


if __name__ == "__main__":
    unittest.main()
