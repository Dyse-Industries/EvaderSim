import asyncio
import json
import os
import socket
import struct
import unittest
from pathlib import Path

from rc_input.bridge import Bridge, WorldControl
from rc_input.channel_map import ChannelMap
from rc_input.link import VehicleLink
from rc_input.test_client import connect, send
from rc_input.websocket import accept_key, read_frame

MAPS = Path(__file__).resolve().parent.parent / "maps"


class Handshake(unittest.TestCase):
    def test_rfc6455_example(self):
        # Example key and answer from RFC 6455 section 1.3
        self.assertEqual(accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=")


class FakeWorld(WorldControl):
    def __init__(self):
        super().__init__(None)
        self.calls = []

    async def set_paused(self, paused):
        if paused != self.paused:
            self.calls.append(paused)
        self.paused = paused


class SlowWorld(WorldControl):
    """Gazebo stand-in whose pause answers slower than its resume, the order that
    left the world paused while the bridge thought it was running."""

    def __init__(self):
        super().__init__("test")
        self.gazebo_paused = False
        self.sent = []

    async def _request(self, paused):
        self.sent.append(paused)
        await asyncio.sleep(0.1 if paused else 0.01)
        self.gazebo_paused = paused
        return True


class WorldOrder(unittest.IsolatedAsyncioTestCase):
    async def test_resume_after_pause_leaves_the_world_running(self):
        world = SlowWorld()
        await asyncio.gather(world.set_paused(True), world.set_paused(False))
        self.assertEqual(world.sent, [True, False])
        self.assertFalse(world.gazebo_paused)
        self.assertFalse(world.paused)

    async def test_first_resume_is_sent_even_if_the_world_looks_running(self):
        world = SlowWorld()
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])
        await world.set_paused(False)
        self.assertEqual(world.sent, [False])


class BridgeFlow(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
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

    async def asyncTearDown(self):
        self.loop_task.cancel()
        self.server.close()
        self.sitl.close()

    def packets(self):
        out = []
        while True:
            try:
                out.append(struct.unpack("<16H", self.sitl.recv(64)))
            except BlockingIOError:
                return out

    async def drive(self, writer, seconds, **frame):
        end = asyncio.get_running_loop().time() + seconds
        while asyncio.get_running_loop().time() < end:
            send(writer, {"type": "input", "connected": True, **frame})
            await writer.drain()
            await asyncio.sleep(0.02)

    async def test_input_reaches_sitl_port(self):
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.3, source="gamepad", axes={"right_trigger": 1.0}, buttons={})
        pkts = self.packets()
        self.assertGreater(len(pkts), 5)
        self.assertEqual(pkts[-1][2], 2000)
        self.assertEqual(self.world.calls, [])
        writer.close()

    async def test_disconnect_pauses_and_reconnect_resumes(self):
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        writer.close()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        self.assertIsNotNone(self.bridge.vehicles["car"].error)
        self.packets()
        await asyncio.sleep(0.1)
        self.assertEqual(self.packets(), [])   # nothing sent while in error
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        self.assertEqual(self.world.calls, [True, False])
        self.assertIsNone(self.bridge.vehicles["car"].error)
        writer.close()

    async def test_release_holds_neutral_and_does_not_pause(self):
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

    async def test_retaking_a_released_car_is_not_an_error(self):
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "release"})
        await writer.drain()
        writer.close()
        await asyncio.sleep(0.4)   # longer than the 0.2 s timeout
        _, again = await connect("127.0.0.1", self.port)
        send(again, {"type": "hello", "vehicle": "car"})
        await again.drain()
        await asyncio.sleep(0.05)  # inside the timeout, before the page sends input
        self.assertIsNone(self.bridge.vehicles["car"].error)
        self.assertEqual(self.world.calls, [])
        again.close()

    async def test_silence_is_an_error(self):
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        await asyncio.sleep(0.4)   # longer than the 0.2 s timeout
        self.assertEqual(self.world.calls, [True])
        self.assertIn("no input", self.bridge.vehicles["car"].error)
        writer.close()

    async def test_gamepad_unplugged_is_an_error(self):
        _, writer = await connect("127.0.0.1", self.port)
        send(writer, {"type": "hello", "vehicle": "car"})
        await self.drive(writer, 0.1, source="gamepad", axes={}, buttons={})
        send(writer, {"type": "input", "connected": False})
        await writer.drain()
        await asyncio.sleep(0.1)
        self.assertEqual(self.world.calls, [True])
        writer.close()

    async def test_second_controller_refused(self):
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

    async def test_no_input_before_first_controller(self):
        await asyncio.sleep(0.3)
        self.assertEqual(self.packets(), [])
        self.assertEqual(self.world.calls, [])

    async def test_status_reports_link_fields(self):
        car = self.bridge.status()["vehicles"]["car"]
        self.assertIsNone(car["armed"])
        self.assertIsNone(car["mode"])
        self.assertIsNone(car["modes"])
        mode = self.bridge.config()["vehicles"]["car"]["mode"]
        self.assertEqual(mode["channel"], 8)
        self.assertEqual(mode["positions"], [1165, 1295, 1425, 1555, 1685, 1815])
        self.assertEqual(mode["keys"], ["1", "2", "3", "4", "5", "6"])


class Takeover(unittest.TestCase):
    def bridge(self):
        quad = ChannelMap.load(MAPS / "quad.toml")
        return Bridge([quad], WorldControl(None), timeout=2.0)

    def flying(self, mode):
        bridge = self.bridge()
        self.addCleanup(bridge.udp.close)
        v = bridge.vehicles["quad"]
        v.link = VehicleLink("copter")
        v.link.armed = True
        v.link.mode = mode
        v.link.slots = ["Circle", "Land", "RTL", "Auto", "Loiter", "Stabilize"]
        return v

    def test_armed_guided_quad_enters_loiter_at_mid_throttle(self):
        v = self.flying("Guided")
        self.assertEqual(v.input.pwm()[2], 1000)   # keyboard throttle starts low
        Bridge.prepare_takeover(None, v)
        pwm = v.input.pwm()
        self.assertEqual(pwm[4], 1685)   # Loiter, switch position 5
        self.assertEqual(pwm[2], 1500)

    def test_loiter_quad_stays_on_the_loiter_position(self):
        v = self.flying("Loiter")
        Bridge.prepare_takeover(None, v)
        self.assertEqual(v.input.pwm()[4], 1685)
        self.assertEqual(v.input.pwm()[2], 1500)

    def test_disarmed_quad_is_left_for_the_arm_gesture(self):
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
    async def asyncSetUp(self):
        self.world = FakeWorld()
        maps = [ChannelMap.load(MAPS / name) for name in ("car.toml", "quad.toml")]
        for m in maps:
            m.sitl_rc_port = 9   # discard; this test checks bridge state, not packets
        self.bridge = Bridge(maps, self.world, timeout=0.2, sitl_host="127.0.0.1")
        self.server = await asyncio.start_server(self.bridge.handle_connection, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.loop_task = asyncio.create_task(self.bridge.run_loops())

    async def asyncTearDown(self):
        self.loop_task.cancel()
        self.server.close()

    async def test_taking_the_quad_resumes_after_the_car_drops(self):
        _, car = await connect("127.0.0.1", self.port)
        send(car, {"type": "hello", "vehicle": "car"})
        send(car, {"type": "input", "source": "gamepad", "connected": True,
                   "axes": {"right_trigger": 1.0}, "buttons": {}})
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
