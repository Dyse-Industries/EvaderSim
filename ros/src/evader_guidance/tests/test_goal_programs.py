"""Unit tests for GoalProgram custom phases and raw MAVLink emergency LAND burst."""

from __future__ import annotations

import socket
import struct
import threading
import unittest
from types import SimpleNamespace

from evader_guidance.emergency_shutdown import encode_land_burst, send_raw_land_burst
from evader_guidance.goal_programs import (
    FollowCarProgram,
    GoalContext,
    HoverAtProgram,
    SetpointMode,
)


def _pose(x: float, y: float, z: float) -> SimpleNamespace:
    return SimpleNamespace(
        pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y, z=z),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )
    )


class GoalProgramsTest(unittest.TestCase):
    """Custom phases and setpoint modes for HoverAt and FollowCar."""

    def test_hover_at_goto_then_hold_then_done(self) -> None:
        """HoverAt goes GOTO, then HOLD near the target, then done after hold_s."""
        target = _pose(10.0, 0.0, 20.0)
        prog = HoverAtProgram(target, hold_s=5.0, phase_timeout_s=30.0)
        self.assertEqual(prog.initial_phase, "GOTO")

        far_ctx = GoalContext(0.0, 0.0, _pose(0.0, 0.0, 20.0), 0.5, lambda: 0.0)
        out1 = prog.tick("GOTO", far_ctx)
        self.assertEqual(out1.phase, "GOTO")
        self.assertEqual(out1.setpoint.mode, SetpointMode.POSE)
        self.assertFalse(out1.done)

        near_ctx = GoalContext(1.0, 1.0, _pose(9.8, 0.0, 20.0), 0.5, lambda: 0.0)
        out2 = prog.tick("GOTO", near_ctx)
        self.assertEqual(out2.phase, "HOLD")
        self.assertFalse(out2.done)

        done_ctx = GoalContext(6.0, 5.0, _pose(9.9, 0.0, 20.0), 0.5, lambda: 0.0)
        out3 = prog.tick("HOLD", done_ctx)
        self.assertEqual(out3.phase, "HOLD")
        self.assertTrue(out3.done)

    def test_follow_car_streams_follow_mode_until_duration(self) -> None:
        """FollowCar streams FOLLOW setpoints until duration_s elapses."""
        prog = FollowCarProgram(duration_s=10.0, climb_height_m=20.0, phase_timeout_s=30.0)
        self.assertEqual(prog.initial_phase, "FOLLOW")

        mid = prog.tick("FOLLOW", GoalContext(4.0, 4.0, _pose(0.0, 0.0, 20.0), 0.5, lambda: 2.5))
        self.assertEqual(mid.phase, "FOLLOW")
        self.assertEqual(mid.setpoint.mode, SetpointMode.FOLLOW)
        self.assertEqual(mid.distance_m, 2.5)
        self.assertFalse(mid.done)

        end = prog.tick("FOLLOW", GoalContext(10.0, 10.0, _pose(0.0, 0.0, 20.0), 0.5, lambda: 1.0))
        self.assertTrue(end.done)


class EmergencyLandBurstTest(unittest.TestCase):
    """Raw MAVLink v2 LAND frames encode cleanly and deliver over TCP."""

    def test_encode_land_burst_frames(self) -> None:
        """The burst is a SET_MODE frame then a COMMAND_LONG frame, MAVLink v2."""
        buf = encode_land_burst(target_system=1, target_component=1, seq_start=4)
        # SET_MODE (10 hdr + 6 payload + 2 crc = 18) + COMMAND_LONG (10 + 33 + 2 = 45) = 63 bytes
        self.assertEqual(len(buf), 63)
        self.assertEqual(buf[0], 0xFD)
        self.assertEqual(buf[4], 4)
        msg_id_1 = buf[7] | (buf[8] << 8) | (buf[9] << 16)
        self.assertEqual(msg_id_1, 11)  # SET_MODE
        custom_mode, target_sys, base_mode = struct.unpack("<IBB", buf[10:16])
        self.assertEqual((custom_mode, target_sys, base_mode), (9, 1, 1))

        f2 = buf[18:]
        self.assertEqual(f2[0], 0xFD)
        msg_id_2 = f2[7] | (f2[8] << 8) | (f2[9] << 16)
        self.assertEqual(msg_id_2, 76)  # COMMAND_LONG

    def test_send_raw_land_burst_delivers_and_ignores_closed_ports(self) -> None:
        """The burst reaches a listening port and closed ports are skipped."""
        received: list[bytes] = []
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(("127.0.0.1", 0))
        srv.listen(4)
        port = srv.getsockname()[1]

        def _accept_loop() -> None:
            for _ in range(2):
                conn, _ = srv.accept()
                with conn:
                    received.append(conn.recv(256))
            srv.close()

        t = threading.Thread(target=_accept_loop, daemon=True)
        t.start()
        sent = send_raw_land_burst(
            endpoints=(("127.0.0.1", port), ("127.0.0.1", 1)),
            repeats=2,
            interval_s=0.005,
            timeout_s=0.05,
        )
        t.join(timeout=1.0)
        self.assertEqual(sent, 63 * 2)
        self.assertEqual(len(received), 2)


if __name__ == "__main__":
    unittest.main()
