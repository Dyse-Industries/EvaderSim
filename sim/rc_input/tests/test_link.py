import asyncio
import struct
import unittest

from rc_input.link import CRC_EXTRA, Parser, VehicleLink, encode, param_request

# Frames generated from the MAVLink 2 common dialect.
ARMED_GUIDED = bytes.fromhex("fd090000040101000000040000000203d90403af4e")
DISARMED_MANUAL = bytes.fromhex("fd090000050101000000000000000a03510303c815")
FLTMODE1_REQUEST = bytes.fromhex("fd0c000000ffbe140000ffff0101464c544d4f444531a406")
MODE5_VALUE = bytes.fromhex("fd19000007020116000000000040200328004d4f444535000000000000000000000002cb44")


def param_frame(name, value, seq=1, sysid=2):
    payload = struct.pack("<fHH16sB", float(value), 10, 0, name.encode().ljust(16, b"\x00"), 2)
    return encode(22, payload, CRC_EXTRA[22], seq, sysid, 1)


class Frames(unittest.TestCase):
    def test_param_request_matches_mavlink(self):
        self.assertEqual(param_request(0, 1, "FLTMODE1"), FLTMODE1_REQUEST)

    def test_heartbeat_and_param_round_trip(self):
        frames = Parser().feed(ARMED_GUIDED + MODE5_VALUE)
        self.assertEqual([f[2] for f in frames], [0, 22])
        link = VehicleLink("copter")
        for frame in frames:
            link.on_frame(*frame)
        self.assertTrue(link.armed)
        self.assertEqual(link.mode, "Guided")

    def test_split_and_leading_garbage(self):
        parser = Parser()
        data = b"\x00\xff" + DISARMED_MANUAL
        self.assertEqual(parser.feed(data[:5]), [])
        frames = parser.feed(data[5:])
        self.assertEqual(len(frames), 1)
        link = VehicleLink("rover")
        link.on_frame(*frames[0])
        self.assertFalse(link.armed)
        self.assertEqual(link.mode, "Manual")

    def test_skips_a_message_it_does_not_decode(self):
        unknown = bytes([0xFD, 1, 0, 0, 0, 1, 1, 99, 0, 0, 0xAB, 0x00, 0x00])
        frames = Parser().feed(unknown + ARMED_GUIDED)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][2], 0)


class Modes(unittest.TestCase):
    def test_rover_switch_names_and_a_position_that_is_not_a_mode(self):
        # SITL rover.parm: MODE3=RTL, MODE4=Auto, MODE5=2 (not a rover mode).
        # MODE1, MODE2 and MODE6 stay at the firmware default, Manual.
        link = VehicleLink("rover")
        values = [("MODE1", 0), ("MODE2", 0), ("MODE3", 11), ("MODE4", 10), ("MODE5", 2), ("MODE6", 0)]
        parser = Parser()
        blob = b"".join(param_frame(name, value, seq=i + 1) for i, (name, value) in enumerate(values))
        self.assertIsNone(link.slots)
        for frame in parser.feed(blob):
            link.on_frame(*frame)
        self.assertEqual(link.slots, ["Manual", "Manual", "RTL", "Auto", None, "Manual"])

    def test_ignores_a_heartbeat_that_is_not_the_autopilot(self):
        link = VehicleLink("copter")
        # Same armed payload, but component 190 (this reader's own heartbeat id).
        payload = struct.pack("<IBBBBB", 4, 2, 3, 217, 4, 3)
        link.on_frame(255, 190, 0, payload)
        self.assertIsNone(link.armed)
        link.on_frame(1, 1, 0, payload)
        self.assertTrue(link.armed)
        self.assertEqual(link.mode, "Guided")

    def test_ignores_another_vehicles_forwarded_heartbeat(self):
        link = VehicleLink("copter", vehicle_sysid=1)
        armed = struct.pack("<IBBBBB", 4, 2, 3, 128 | 81, 3, 3)
        disarmed = struct.pack("<IBBBBB", 0, 10, 3, 81, 3, 3)
        link.on_frame(1, 1, 0, armed)
        link.on_frame(2, 1, 0, disarmed)     # the car's heartbeat, forwarded by the quad
        self.assertTrue(link.armed)
        self.assertEqual(link.sysid, 1)

    def test_unknown_mode_number_has_no_name(self):
        link = VehicleLink("rover")
        link.on_frame(2, 1, 0, struct.pack("<IBBBBB", 2, 10, 3, 81, 3, 3))
        self.assertFalse(link.armed)
        self.assertIsNone(link.mode)

    def test_decoded_param_value(self):
        frame = Parser().feed(MODE5_VALUE)[0]
        link = VehicleLink("rover")
        link.on_frame(*frame)
        self.assertEqual(link.got, {"MODE5": 2})
        self.assertIsNone(link.slots)

    def test_clear_live_keeps_switch_names(self):
        link = VehicleLink("rover")
        link.on_frame(2, 1, 0, struct.pack("<IBBBBB", 0, 10, 3, 128, 4, 3))
        for i, name in enumerate(link.wanted):
            raw = struct.pack("<fHH16sB", 0.0, 1, i, name.encode().ljust(16, b"\x00"), 2)
            link.on_frame(2, 1, 22, raw)
        self.assertTrue(link.armed)
        self.assertEqual(link.slots, ["Manual"] * 6)
        link.clear_live()
        self.assertIsNone(link.armed)
        self.assertEqual(link.slots, ["Manual"] * 6)


class Serve(unittest.IsolatedAsyncioTestCase):
    async def test_connection_reports_armed(self):
        async def handle(reader, writer):
            writer.write(ARMED_GUIDED)
            await writer.drain()
            await asyncio.sleep(0.4)
            writer.close()

        server = await asyncio.start_server(handle, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        link = VehicleLink("copter")
        reader, writer = await asyncio.open_connection("127.0.0.1", port)
        task = asyncio.create_task(link.serve(reader, writer))
        for _ in range(25):
            if link.armed is True:
                break
            await asyncio.sleep(0.02)
        self.assertTrue(link.armed)
        self.assertEqual(link.mode, "Guided")
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        writer.close()
        server.close()
        await server.wait_closed()


if __name__ == "__main__":
    unittest.main()
