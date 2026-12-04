"""Link tests for MAVLink frames, mode names, and the status connection."""

import asyncio
import struct
import unittest

from evader_web_ui.link import CRC_EXTRA, Parser, VehicleLink, encode, param_request

# Frames generated from the MAVLink 2 common dialect.
ARMED_GUIDED = bytes.fromhex("fd090000040101000000040000000203d90403af4e")
DISARMED_MANUAL = bytes.fromhex("fd090000050101000000000000000a03510303c815")
FLTMODE1_REQUEST = bytes.fromhex("fd0c000000ffbe140000ffff0101464c544d4f444531a406")
MODE5_VALUE = bytes.fromhex(
    "fd19000007020116000000000040200328004d4f444535000000000000000000000002cb44"
)


def param_frame(name: str, value: int, seq: int = 1, sysid: int = 2) -> bytes:
    """Build one PARAM_VALUE frame for an integer parameter."""
    payload = struct.pack("<fHH16sB", float(value), 10, 0, name.encode().ljust(16, b"\x00"), 2)
    return encode(22, payload, CRC_EXTRA[22], seq, sysid, 1)


class Frames(unittest.TestCase):
    """Encoded requests and decoded heartbeats match known MAVLink bytes."""

    def test_param_request_matches_mavlink(self) -> None:
        """The FLTMODE1 request bytes match a captured MAVLink frame."""
        self.assertEqual(param_request(0, 1, "FLTMODE1"), FLTMODE1_REQUEST)

    def test_heartbeat_and_param_round_trip(self) -> None:
        """An armed Guided heartbeat and a parameter frame decode in order."""
        frames = Parser().feed(ARMED_GUIDED + MODE5_VALUE)
        self.assertEqual([f[2] for f in frames], [0, 22])
        link = VehicleLink("copter")
        for frame in frames:
            link.on_frame(*frame)
        self.assertTrue(link.armed)
        self.assertEqual(link.mode, "Guided")

    def test_split_and_leading_garbage(self) -> None:
        """A frame with leading garbage, split across two reads, still decodes."""
        parser = Parser()
        data = b"\x00\xff" + DISARMED_MANUAL
        self.assertEqual(parser.feed(data[:5]), [])
        frames = parser.feed(data[5:])
        self.assertEqual(len(frames), 1)
        link = VehicleLink("rover")
        link.on_frame(*frames[0])
        self.assertFalse(link.armed)
        self.assertEqual(link.mode, "Manual")

    def test_skips_a_message_it_does_not_decode(self) -> None:
        """A message this reader does not decode is skipped."""
        unknown = bytes([0xFD, 1, 0, 0, 0, 1, 1, 99, 0, 0, 0xAB, 0x00, 0x00])
        frames = Parser().feed(unknown + ARMED_GUIDED)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][2], 0)


class Modes(unittest.TestCase):
    """Mode-switch names and which heartbeats count."""

    def test_rover_switch_names_and_a_position_that_is_not_a_mode(self) -> None:
        """Rover switch parameters become names, and an unknown number stays empty."""
        # SITL rover.parm: MODE3=RTL, MODE4=Auto, MODE5=2 (not a rover mode).
        # MODE1, MODE2 and MODE6 stay at the firmware default, Manual.
        link = VehicleLink("rover")
        values = [
            ("MODE1", 0),
            ("MODE2", 0),
            ("MODE3", 11),
            ("MODE4", 10),
            ("MODE5", 2),
            ("MODE6", 0),
        ]
        parser = Parser()
        blob = b"".join(
            param_frame(name, value, seq=i + 1) for i, (name, value) in enumerate(values)
        )
        self.assertIsNone(link.slots)
        for frame in parser.feed(blob):
            link.on_frame(*frame)
        self.assertEqual(link.slots, ["Manual", "Manual", "RTL", "Auto", None, "Manual"])

    def test_ignores_a_heartbeat_that_is_not_the_autopilot(self) -> None:
        """A heartbeat from a component other than the autopilot is ignored."""
        link = VehicleLink("copter")
        # Same armed payload, but component 190 (this reader's own heartbeat id).
        payload = struct.pack("<IBBBBB", 4, 2, 3, 217, 4, 3)
        link.on_frame(255, 190, 0, payload)
        self.assertIsNone(link.armed)
        link.on_frame(1, 1, 0, payload)
        self.assertTrue(link.armed)
        self.assertEqual(link.mode, "Guided")

    def test_ignores_another_vehicles_forwarded_heartbeat(self) -> None:
        """A forwarded heartbeat from another system id does not change this vehicle."""
        link = VehicleLink("copter", vehicle_sysid=1)
        armed = struct.pack("<IBBBBB", 4, 2, 3, 128 | 81, 3, 3)
        disarmed = struct.pack("<IBBBBB", 0, 10, 3, 81, 3, 3)
        link.on_frame(1, 1, 0, armed)
        link.on_frame(2, 1, 0, disarmed)  # the car's heartbeat, forwarded by the quad
        self.assertTrue(link.armed)
        self.assertEqual(link.sysid, 1)

    def test_unknown_mode_number_has_no_name(self) -> None:
        """A mode number missing from the rover table has no name."""
        link = VehicleLink("rover")
        link.on_frame(2, 1, 0, struct.pack("<IBBBBB", 2, 10, 3, 81, 3, 3))
        self.assertFalse(link.armed)
        self.assertIsNone(link.mode)

    def test_sys_status_battery(self) -> None:
        """SYS_STATUS stores voltage and remaining battery percentage."""
        link = VehicleLink("copter", vehicle_sysid=1)
        # present, enabled, health, load=500, voltage=12400 mV, current=150 cA, remaining=87%
        payload = struct.pack("<IIIHHhb", 0, 0, 0, 500, 12400, 150, 87)
        payload += bytes(12)  # drop_rate / errors unused here
        frame = encode(1, payload, CRC_EXTRA[1], 1, 1, 1)
        link.on_frame(*Parser().feed(frame)[0])
        self.assertEqual(link.battery_pct, 87.0)
        self.assertAlmostEqual(link.voltage_v, 12.4)

    def test_sys_status_unknown_battery(self) -> None:
        """Unknown battery fields stay None."""
        link = VehicleLink("copter")
        payload = struct.pack("<IIIHHhb", 0, 0, 0, 0, 65535, 32767, -1)
        payload += bytes(12)
        frame = encode(1, payload, CRC_EXTRA[1], 1, 1, 1)
        link.on_frame(*Parser().feed(frame)[0])
        self.assertIsNone(link.battery_pct)
        self.assertIsNone(link.voltage_v)

    def test_decoded_param_value(self) -> None:
        """A parameter frame stores the integer value of that parameter."""
        frame = Parser().feed(MODE5_VALUE)[0]
        link = VehicleLink("rover")
        link.on_frame(*frame)
        self.assertEqual(link.got, {"MODE5": 2})
        self.assertIsNone(link.slots)

    def test_clear_live_keeps_switch_names(self) -> None:
        """Clearing live state drops the arm flag and keeps the switch names."""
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
    """Arm state read from a live TCP connection."""

    async def test_connection_reports_armed(self) -> None:
        """An armed heartbeat on the connection sets the arm flag and the mode."""

        async def handle(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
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
