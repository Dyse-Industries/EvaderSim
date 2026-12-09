"""Unit tests for car drive aborts, truth tailing, and path-scaled leg limits."""

from __future__ import annotations

import json
import tempfile
import time
import unittest
from pathlib import Path
from typing import Any
from unittest.mock import patch

from evadersim_py import rover_driver as cd
from evadersim_py.rover_driver import (
    TruthTailer,
    apply_drive,
    drive_leg,
    leg_limit_sim_s,
    replay,
    wait_sim,
)


def _car_row(sim_t: float, n: float, e: float, yaw: float = 0.0) -> dict[str, Any]:
    return {"sim_time": sim_t, "rover": {"n": n, "e": e, "yaw_ned": yaw}}


def _write_truth(path: Path, rows: list[dict[str, Any]]) -> None:
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


class FakeSticks:
    """Sticks stand-in that records set() calls without a socket."""

    def __init__(self) -> None:
        """Allocate zero sticks and an empty call log."""
        self.steer = 0.0
        self.throttle = 0.0
        self.calls: list[tuple[float, float]] = []

    def set(self, steer: float, throttle: float) -> None:
        """Record one stick command."""
        self.steer, self.throttle = steer, throttle
        self.calls.append((steer, throttle))

    def stop(self) -> None:
        """Command zero steer and throttle."""
        self.set(0.0, 0.0)


class TruthTailerLifecycle(unittest.TestCase):
    """TruthTailer close, reopen, and row reset."""

    def test_context_closes_handle(self) -> None:
        """Leaving the context manager closes the file handle."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [_car_row(0.0, 0.0, 0.0), _car_row(0.2, 0.1, 0.0)])
            with TruthTailer(str(path)) as tailer:
                self.assertIsNotNone(tailer.state())
                fh = tailer._fh
                self.assertIsNotNone(fh)
            self.assertTrue(fh.closed)
            self.assertIsNone(tailer._fh)

    def test_reopen_after_truncation_clears_rows(self) -> None:
        """Truncated truth file discards prior rows on reopen."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(
                path,
                [_car_row(0.0, 0.0, 0.0), _car_row(0.2, 1.0, 0.0), _car_row(0.4, 2.0, 0.0)],
            )
            tailer = TruthTailer(str(path))
            first = tailer.state()
            self.assertIsNotNone(first)
            assert first is not None
            self.assertAlmostEqual(first[1]["n"], 2.0)
            old_len = len(tailer._rows)
            self.assertGreaterEqual(old_len, 2)

            _write_truth(path, [_car_row(10.0, 50.0, 0.0), _car_row(10.2, 51.0, 0.0)])
            second = tailer.state()
            self.assertIsNotNone(second)
            assert second is not None
            self.assertAlmostEqual(second[0], 10.2)
            self.assertAlmostEqual(second[1]["n"], 51.0)
            # Rows must not span the truncated file (old sim_times discarded).
            self.assertTrue(all(t >= 10.0 for t, _ in tailer._rows))
            tailer.close()


class ComputeSticks(unittest.TestCase):
    """Heading/throttle stick law."""

    def test_large_steer_allows_zero_throttle(self) -> None:
        """Large heading error at speed lets throttle fall to zero (a coasting turn)."""
        car = {"n": 0.0, "e": 0.0, "yaw_ned": 0.0}
        # Target behind the car: ~180 deg heading error, saturated steer, rover above target speed.
        steer, throttle, _ = cd._compute_sticks(car, [-10.0, 0.0], 0.8, 0.8, 0.1, 0.0)
        self.assertGreater(abs(steer), 0.5)
        self.assertEqual(throttle, 0.0)


class BrakeToStop(unittest.TestCase):
    """Stop-and-go braking at a waypoint."""

    def _run(self, speeds: list[float]) -> tuple[dict[str, Any] | None, list[tuple[float, float]]]:
        sticks = FakeSticks()
        states = iter([(10.0 + 0.1 * i, {"n": 0.0, "e": 0.0}, v) for i, v in enumerate(speeds)])
        tailer = type("T", (), {"state": lambda _self: next(states, None)})()
        with patch.object(cd, "wait_sim") as dwell, patch.object(cd.time, "sleep"):
            record = cd.brake_to_stop(sticks, "truth.jsonl", tailer, lambda: False, {})
        self.dwell = dwell
        return record, sticks.calls

    def test_brakes_until_slow_then_neutral(self) -> None:
        """Reverse throttle while fast, neutral once below the stop speed, then a dwell."""
        record, history = self._run([2.0, 1.0, 0.1])
        assert record is not None
        self.assertEqual(history[:2], [(0.0, cd.BRAKE_THROTTLE)] * 2)
        self.assertEqual(history[-1], (0.0, 0.0))
        self.assertTrue(record["stopped"])
        self.assertAlmostEqual(record["speed_mps"], 2.0)
        self.assertAlmostEqual(record["brake_s"], 0.2)
        self.assertEqual(self.dwell.call_args.args[1], cd.STOP_DWELL_S)

    def test_brake_limit_ends_braking(self) -> None:
        """Braking stops after BRAKE_LIMIT_S of sim time even if the rover is still moving."""
        n = int(cd.BRAKE_LIMIT_S / 0.1) + 2
        record, history = self._run([1.0] * n)
        assert record is not None
        self.assertFalse(record["stopped"])
        self.assertEqual(history[-1], (0.0, 0.0))


class LegLimit(unittest.TestCase):
    """Path-scaled sim-time budgets."""

    def test_scales_with_distance(self) -> None:
        """Longer legs get a larger sim-time budget."""
        short = leg_limit_sim_s(4.0, 1.5)
        long = leg_limit_sim_s(100.0, 1.5)
        self.assertEqual(short, cd.LEG_LIMIT_S)
        self.assertGreater(long, short)
        self.assertAlmostEqual(long, 100.0 / 1.5 + 30.0)

    def test_apply_drive_uses_previous_waypoint_for_leg_limit(self) -> None:
        """Each leg limit uses distance from the previous waypoint."""
        pose = {"n": 0.0, "e": 0.0, "yaw_deg": 0.0}
        drive = {
            "speed_mps": 1.0,
            "stop_s": 0.0,
            "waypoints": [[10.0, 0.0], [10.0, 30.0]],
        }
        limits: list[float] = []

        def fake_drive_leg(*_a: Any, leg_limit_sim_s: float = 0.0, **_k: Any) -> bool:
            limits.append(leg_limit_sim_s)
            return True

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "drive_leg", side_effect=fake_drive_leg),
            patch.object(cd, "wait_sim"),
        ):
            tru = str(Path(tmp) / "truth.jsonl")
            Path(tru).write_text("")
            apply_drive(drive, pose, tru, lambda: False, FakeSticks(), {})
        self.assertEqual(len(limits), 2)
        self.assertAlmostEqual(limits[0], leg_limit_sim_s(10.0, 1.0))
        self.assertAlmostEqual(limits[1], leg_limit_sim_s(30.0, 1.0))


class StopAndGo(unittest.TestCase):
    """apply_drive brakes at every waypoint only when the path asks for it."""

    def _drive(self, stop_at_waypoints: bool) -> dict[str, Any]:
        drive = {
            "speed_mps": 1.0,
            "stop_s": 0.0,
            "waypoints": [[5.0, 0.0], [0.0, 0.0]],
            "stop_at_waypoints": stop_at_waypoints,
        }
        run: dict[str, Any] = {}
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "drive_leg", return_value=True),
            patch.object(cd, "brake_to_stop", return_value={"stopped": True}) as brake,
            patch.object(cd, "wait_sim"),
        ):
            tru = str(Path(tmp) / "truth.jsonl")
            Path(tru).write_text("")
            apply_drive(
                drive, {"n": 0.0, "e": 0.0, "yaw_deg": 0.0}, tru, lambda: False, FakeSticks(), run
            )
        run["brake_calls"] = brake.call_count
        return run

    def test_stops_at_every_waypoint(self) -> None:
        """Stop-and-go brakes once per arrived waypoint and records each stop."""
        run = self._drive(True)
        self.assertEqual(run["brake_calls"], 2)
        self.assertEqual(run["stops"], [{"stopped": True}] * 2)

    def test_no_stops_by_default(self) -> None:
        """Closed paths without the flag never brake."""
        run = self._drive(False)
        self.assertEqual(run["brake_calls"], 0)
        self.assertNotIn("stops", run)


class WaitSim(unittest.TestCase):
    """wait_sim abort and None-state handling."""

    def test_none_state_respects_stop(self) -> None:
        """Missing truth returns when stop becomes true."""
        with tempfile.TemporaryDirectory() as tmp:
            tru = str(Path(tmp) / "missing.jsonl")
            stopped = {"n": 0}

            def stop() -> bool:
                stopped["n"] += 1
                return stopped["n"] > 3

            t0 = time.monotonic()
            wait_sim(tru, 5.0, stop=stop, wall_timeout_s=30.0)
            self.assertLess(time.monotonic() - t0, 2.0)

    def test_timeout_records_sim_stalled(self) -> None:
        """Wall timeout writes sim_stalled on the run record."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [_car_row(0.0, 0.0, 0.0), _car_row(0.2, 0.0, 0.0)])
            run: dict[str, Any] = {}
            wait_sim(str(path), 0.2, stop=lambda: False, wall_timeout_s=0.05, run=run)
            self.assertEqual(run["sim_stalled"]["reason"], "wait_sim_timeout")


class ReplayComplete(unittest.TestCase):
    """replay return value and apply_drive.trace_complete."""

    def test_replay_false_on_stop(self) -> None:
        """Immediate stop returns False without completing the trace."""
        rows = [
            {"t": 0.0, "steer": 0.0, "throttle": 0.5},
            {"t": 1.0, "steer": 0.0, "throttle": 0.5},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [_car_row(0.0, 0.0, 0.0), _car_row(0.2, 0.0, 0.0)])
            ok = replay(FakeSticks(), rows, str(path), stop=lambda: True)
            self.assertFalse(ok)

    def test_replay_false_without_truth(self) -> None:
        """Missing truth aborts replay and records no_car_truth."""
        rows = [{"t": 0.0, "steer": 0.0, "throttle": 0.5}]
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "NO_TRUTH_WALL_S", 0.05),
        ):
            tru = str(Path(tmp) / "missing.jsonl")
            run: dict[str, Any] = {}
            ok = replay(FakeSticks(), rows, tru, stop=lambda: False, run=run)
            self.assertFalse(ok)
            self.assertEqual(run["no_progress"]["reason"], "no_car_truth")

    def test_apply_drive_trace_complete_follows_replay(self) -> None:
        """Failed replay clears trace_complete on the run record."""
        rows = [{"steer": 0.1, "throttle": 0.2}]
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "replay", return_value=False) as mocked,
        ):
            tru = str(Path(tmp) / "truth.jsonl")
            Path(tru).write_text("")
            run: dict[str, Any] = {}
            apply_drive(
                {},
                {"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
                tru,
                lambda: False,
                FakeSticks(),
                run,
                rows=rows,
            )
            mocked.assert_called_once()
            self.assertFalse(run["trace_complete"])


class DriveLegAborts(unittest.TestCase):
    """Idle and stall aborts on a drive leg."""

    def test_idle_abort(self) -> None:
        """Stationary car beyond IDLE_SIM_S records car_idle."""
        sim_t = {"t": 0.0}

        def advancing_idle(_self: TruthTailer) -> tuple[float, dict[str, float], float] | None:
            sim_t["t"] += 0.25
            return sim_t["t"], {"n": 0.0, "e": 0.0, "yaw_ned": 0.0}, 0.0

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "IDLE_SIM_S", 0.5),
            patch.object(cd, "IDLE_PROGRESS_M", 0.5),
            patch.object(cd, "NO_TRUTH_WALL_S", 60.0),
            patch.object(cd, "SIM_STALL_WALL_S", 60.0),
            patch.object(TruthTailer, "state", advancing_idle),
        ):
            path = Path(tmp) / "truth.jsonl"
            path.write_text("")
            run: dict[str, Any] = {}
            ok = drive_leg(
                FakeSticks(),
                str(path),
                [10.0, 0.0],
                1.0,
                {"n": 0.0, "e": 0.0},
                run,
                stop=lambda: False,
                leg_limit_sim_s=120.0,
            )
            self.assertFalse(ok)
            self.assertEqual(run["no_progress"]["reason"], "car_idle")

    def test_allow_false_pauses_without_idle_abort(self) -> None:
        """DISARM (allow false) holds idle and does not trip car_idle."""
        sim_t = {"t": 0.0}
        ticks = {"n": 0}

        def advancing(_self: TruthTailer) -> tuple[float, dict[str, float], float] | None:
            sim_t["t"] += 0.25
            return sim_t["t"], {"n": 0.0, "e": 0.0, "yaw_ned": 0.0}, 0.0

        def allow() -> bool:
            ticks["n"] += 1
            return False

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "IDLE_SIM_S", 0.5),
            patch.object(cd, "NO_TRUTH_WALL_S", 60.0),
            patch.object(TruthTailer, "state", advancing),
        ):
            path = Path(tmp) / "truth.jsonl"
            path.write_text("")
            run: dict[str, Any] = {}
            sticks = FakeSticks()
            ok = drive_leg(
                sticks,
                str(path),
                [10.0, 0.0],
                1.0,
                {"n": 0.0, "e": 0.0},
                run,
                stop=lambda: ticks["n"] > 20,
                leg_limit_sim_s=120.0,
                allow=allow,
            )
            self.assertFalse(ok)
            self.assertNotIn("no_progress", run)
            self.assertTrue(all(s == 0.0 and t == 0.0 for s, t in sticks.calls))

    def test_sim_stall_abort(self) -> None:
        """Frozen sim time beyond SIM_STALL_WALL_S records sim_stalled."""
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(cd, "SIM_STALL_WALL_S", 0.05),
            patch.object(cd, "NO_TRUTH_WALL_S", 60.0),
            patch.object(cd, "IDLE_SIM_S", 60.0),
        ):
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [_car_row(1.0, 0.0, 0.0), _car_row(1.2, 0.5, 0.0)])
            run: dict[str, Any] = {}
            ok = drive_leg(
                FakeSticks(),
                str(path),
                [10.0, 0.0],
                1.0,
                {"n": 0.0, "e": 0.0},
                run,
                stop=lambda: False,
                leg_limit_sim_s=120.0,
            )
            self.assertFalse(ok)
            self.assertIn("sim_stalled", run)


class MonotonicClock(unittest.TestCase):
    """Watchdog deadlines use time.monotonic."""

    def test_watchdog_uses_monotonic(self) -> None:
        """Watchdog deadlines are anchored to time.monotonic."""
        run: dict[str, Any] = {}
        with patch("evadersim_py.rover_driver.time.monotonic", return_value=100.0) as mono:
            wd = cd._LegWatchdog({"n": 0.0, "e": 0.0}, [1.0, 0.0], run)
            mono.assert_called()
            self.assertAlmostEqual(wd._truth_deadline, 100.0 + cd.NO_TRUTH_WALL_S)


if __name__ == "__main__":
    unittest.main()
