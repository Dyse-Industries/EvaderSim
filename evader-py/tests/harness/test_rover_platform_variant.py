"""Nominal vs heavy rover platform: URDF/descriptor diffs, group isolation, harness gate."""

from __future__ import annotations

import itertools
import json
import math
import xml.etree.ElementTree as ET
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from evader_py.estimation.car_dynamics import car_descriptor
from evader_py.estimation.defaults import (
    DEFAULT_ROVER_MODEL,
    HEAVY_LED_LAYOUT_BODY,
    HEAVY_ROVER_MODEL,
    SIM_LED_LAYOUT_BODY,
    example_parameters,
    heavy_parameters,
    rover_platform,
)
from evader_py.geom.pinhole_frames import beacon_descriptor
from evader_py.host.manifest import (
    ROVER_DESCRIPTION_MODELS,
    build_run_manifest,
    collect_env_sw,
    file_sha256,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
NOMINAL_URDF = REPO_ROOT / ROVER_DESCRIPTION_MODELS / DEFAULT_ROVER_MODEL / "model.urdf"
HEAVY_URDF = REPO_ROOT / ROVER_DESCRIPTION_MODELS / HEAVY_ROVER_MODEL / "model.urdf"


def _require_sim_rover_sdfs() -> None:
    """Skip when the rover URDFs are absent (package-only tree)."""
    if not NOMINAL_URDF.is_file() or not HEAVY_URDF.is_file():
        pytest.skip("rover URDFs not present (package-only tree)")


def _led_poses(urdf_path: Path) -> dict[str, tuple[float, float, float]]:
    """LED link name -> its fixed-joint offset in base_link."""
    root = ET.parse(urdf_path).getroot()
    out: dict[str, tuple[float, float, float]] = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        name = child.get("link") if child is not None else ""
        if not name or not name.startswith("led_"):
            continue
        xyz = joint.find("origin").get("xyz").split()
        out[name] = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
    return out


def _base_mass(urdf_path: Path) -> float:
    root = ET.parse(urdf_path).getroot()
    mass = root.find("link[@name='base_link']/inertial/mass")
    assert mass is not None
    return float(mass.get("value"))


def _wheel_cmd_max(sdf_path: Path) -> float:
    root = ET.parse(sdf_path).getroot()
    for control in root.findall(".//plugin[@name='ArduPilotPlugin']/control"):
        joint = control.findtext("jointName") or ""
        if "rear_left_wheel_joint" in joint:
            return float(control.findtext("cmd_max") or "nan")
    raise AssertionError(f"no rear_left_wheel control in {sdf_path}")


# Placeholder margin: the heavy rover must need at least this much more throttle at speed,
# or this much more time to reach speed. Not derived from anything yet.
HEAVY_MARGIN = 1.05
SPEED_BAND = 0.10  # samples within 10% of the commanded speed count as "at speed"
THROTTLE_ON = 0.2  # throttle above this starts the acceleration clock
REACHED_FRACTION = 0.8  # acceleration ends at 80% of the commanded speed

Rows = list[dict[str, Any]]


def _jsonl(path: Path) -> Rows:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _truth_speeds(truth: Rows) -> tuple[np.ndarray, np.ndarray]:
    """Midpoint times and finite-difference ground speeds from truth X, Y."""
    times: list[float] = []
    speeds: list[float] = []
    for a, b in itertools.pairwise(truth):
        dt = float(b["t"]) - float(a["t"])
        if dt <= 0.0:
            continue
        dx = float(b["state"][0]) - float(a["state"][0])
        dy = float(b["state"][1]) - float(a["state"][1])
        times.append(0.5 * (float(a["t"]) + float(b["t"])))
        speeds.append(math.hypot(dx, dy) / dt)
    return np.asarray(times, float), np.asarray(speeds, float)


def throttle_at_speed(truth: Rows, inputs: Rows, commanded_mps: float) -> float | None:
    """Median throttle command over input samples taken within 10% of the commanded speed."""
    t_speed, speed = _truth_speeds(truth)
    if speed.size < 2:
        return None
    t_in = np.asarray([float(row["t"]) for row in inputs], float)
    throttle = np.asarray([float(row["command"][1]) for row in inputs], float)
    inside = (t_in >= t_speed[0]) & (t_in <= t_speed[-1])
    at_speed = inside & (
        np.abs(np.interp(t_in, t_speed, speed) - commanded_mps) <= SPEED_BAND * commanded_mps
    )
    if not np.any(at_speed):
        return None
    return float(np.median(throttle[at_speed]))


def time_to_speed(truth: Rows, inputs: Rows, commanded_mps: float) -> float | None:
    """Seconds from the first throttle above 0.2 to 80% of the commanded speed."""
    start = next((float(r["t"]) for r in inputs if float(r["command"][1]) > THROTTLE_ON), None)
    if start is None:
        return None
    t_speed, speed = _truth_speeds(truth)
    reached = np.nonzero((t_speed >= start) & (speed >= REACHED_FRACTION * commanded_mps))[0]
    return None if reached.size == 0 else float(t_speed[reached[0]] - start)


def heavy_needs_more(nominal: float | None, heavy: float | None) -> bool | None:
    """True when heavy exceeds nominal by the margin; None when either is missing."""
    if nominal is None or heavy is None:
        return None
    return heavy > nominal * HEAVY_MARGIN


def compare_pair(nominal: Path, heavy: Path, commanded_mps: float) -> dict[str, Any]:
    """Throttle-at-speed and time-to-speed for one matched pair of run folders."""
    out: dict[str, Any] = {}
    for label, folder in (("nominal", nominal), ("heavy", heavy)):
        truth = _jsonl(folder / "series" / "truth.jsonl")
        inputs = _jsonl(folder / "series" / "inputs.jsonl")
        out[label] = {
            "throttle_at_speed": throttle_at_speed(truth, inputs, commanded_mps),
            "time_to_speed_s": time_to_speed(truth, inputs, commanded_mps),
        }
    out["throttle_higher"] = heavy_needs_more(
        out["nominal"]["throttle_at_speed"], out["heavy"]["throttle_at_speed"]
    )
    out["slower_to_speed"] = heavy_needs_more(
        out["nominal"]["time_to_speed_s"], out["heavy"]["time_to_speed_s"]
    )
    return out


def test_heavy_sdf_differs_from_nominal_as_declared() -> None:
    """Heavy URDF is a larger/heavier chassis with scaled LEDs and reduced drive limits."""
    _require_sim_rover_sdfs()
    assert _base_mass(HEAVY_URDF) > _base_mass(NOMINAL_URDF)
    assert _wheel_cmd_max(HEAVY_URDF) < _wheel_cmd_max(NOMINAL_URDF)

    nominal_leds = _led_poses(NOMINAL_URDF)
    heavy_leds = _led_poses(HEAVY_URDF)
    assert set(nominal_leds) == set(heavy_leds)
    assert len(heavy_leds) == 4
    for name in heavy_leds:
        assert heavy_leds[name] != nominal_leds[name]

    # Declared HEAVY_LED_LAYOUT_BODY matches the URDF LED link poses.
    for i in range(4):
        x, y, z = heavy_leds[f"led_{i}"]
        assert x == pytest.approx(HEAVY_LED_LAYOUT_BODY[i, 0], abs=1e-9)
        assert y == pytest.approx(HEAVY_LED_LAYOUT_BODY[i, 1], abs=1e-9)
        assert z == pytest.approx(HEAVY_LED_LAYOUT_BODY[i, 2], abs=1e-9)


def test_platform_descriptors_differ() -> None:
    """Declared beacon/car params for heavy ≠ nominal."""
    nom = rover_platform(DEFAULT_ROVER_MODEL)
    heavy = rover_platform(HEAVY_ROVER_MODEL)
    assert not np.allclose(nom.led_layout_body, heavy.led_layout_body)
    assert not np.allclose(SIM_LED_LAYOUT_BODY, HEAVY_LED_LAYOUT_BODY)

    p_nom = example_parameters()
    p_heavy = heavy_parameters()
    assert p_heavy.mass > p_nom.mass
    assert p_heavy.lf > p_nom.lf
    assert p_heavy.motor_gain < p_nom.motor_gain
    # Nominal steer_gain was refit from a sim bag (0.195); heavy keeps its own value, so only require a difference.
    assert p_heavy.steer_gain != pytest.approx(p_nom.steer_gain)

    desc_nom = {
        "car": car_descriptor(p_nom, dt_s=0.05),
        "beacon": beacon_descriptor(nom.beacon_height_m, nom.led_layout_body),
    }
    desc_heavy = {
        "car": car_descriptor(p_heavy, dt_s=0.05),
        "beacon": beacon_descriptor(heavy.beacon_height_m, heavy.led_layout_body),
    }
    m_nom = build_run_manifest("nom", desc_nom)
    m_heavy = build_run_manifest("heavy", desc_heavy)
    assert m_nom["group_id"] != m_heavy["group_id"]


def test_active_rover_model_splits_env_group_identity() -> None:
    """Recording rover_model (+ active SDF hash when present) changes group_id."""
    env_nom = collect_env_sw(REPO_ROOT, rover_model=DEFAULT_ROVER_MODEL)
    env_heavy = collect_env_sw(REPO_ROOT, rover_model=HEAVY_ROVER_MODEL)
    assert env_nom["env"]["rover_model"] == DEFAULT_ROVER_MODEL
    assert env_heavy["env"]["rover_model"] == HEAVY_ROVER_MODEL

    # Same descriptors + different env rover identity → different group_id
    # even when SDF files are absent (hashes null); rover_model alone enters the hash.
    shared = {
        "car": car_descriptor(example_parameters(), dt_s=0.05),
        "beacon": beacon_descriptor(0.13, SIM_LED_LAYOUT_BODY),
    }
    cid_a = build_run_manifest("a", shared, env_sw=env_nom)["group_id"]
    cid_b = build_run_manifest("b", shared, env_sw=env_heavy)["group_id"]
    assert cid_a != cid_b

    # SDF hashes are only available in the monorepo (companion image has no sim/).
    if NOMINAL_URDF.is_file() and HEAVY_URDF.is_file():
        assert env_nom["env"]["rover_sdf_sha256"] != env_heavy["env"]["rover_sdf_sha256"]
        assert env_nom["env"]["rover_sdf_sha256"] == file_sha256(NOMINAL_URDF)
        assert env_heavy["env"]["rover_sdf_sha256"] == file_sha256(HEAVY_URDF)


def _row(t: float, x: float, throttle: float) -> tuple[dict[str, Any], dict[str, Any]]:
    truth = {"t": t, "names": ["X", "Y", "phi"], "state": [x, 0.0, 0.0]}
    inputs = {"t": t, "command": [0.0, throttle]}
    return truth, inputs


def _planted_run(root: Path, name: str, *, throttle: float, accel_mps2: float) -> Path:
    """A straight run: accelerate at ``accel`` to 1 m/s, then hold, with a fixed throttle."""
    folder = root / name / "series"
    folder.mkdir(parents=True)
    truth: Rows = []
    inputs: Rows = []
    x = v = 0.0
    for k in range(200):
        t = 0.1 * k
        tr, inp = _row(t, x, throttle)
        truth.append(tr)
        inputs.append(inp)
        v = min(1.0, v + accel_mps2 * 0.1)
        x += v * 0.1
    for name_, rows in (("truth.jsonl", truth), ("inputs.jsonl", inputs)):
        (folder / name_).write_text("".join(json.dumps(r) + "\n" for r in rows))
    return folder.parent


def test_pair_comparison_detects_a_harder_heavy_rover(tmp_path: Path) -> None:
    """Planted pair: heavy needs more throttle and more time; both measures say so."""
    nominal = _planted_run(tmp_path, "nominal", throttle=0.4, accel_mps2=1.0)
    heavy = _planted_run(tmp_path, "heavy", throttle=0.6, accel_mps2=0.5)
    result = compare_pair(nominal, heavy, commanded_mps=1.0)
    assert result["throttle_higher"] is True
    assert result["slower_to_speed"] is True


def test_pair_comparison_negative_control(tmp_path: Path) -> None:
    """Planted pair where heavy is not harder: neither measure may pass."""
    nominal = _planted_run(tmp_path, "nominal", throttle=0.6, accel_mps2=0.5)
    heavy = _planted_run(tmp_path, "heavy", throttle=0.4, accel_mps2=1.0)
    result = compare_pair(nominal, heavy, commanded_mps=1.0)
    assert result["throttle_higher"] is False
    assert result["slower_to_speed"] is False


def _scenario_key(folder: Path) -> tuple[str, float, float] | None:
    """(shape, size_m, speed_mps) from the run's ``stats/mission.json`` scenario block."""
    mission = folder / "stats" / "mission.json"
    if not mission.is_file():
        return None
    path = (json.loads(mission.read_text()).get("scenario") or {}).get("path") or {}
    if not {"shape", "size_m", "speed_mps"} <= set(path):
        return None
    return str(path["shape"]), float(path["size_m"]), float(path["speed_mps"])


def _rover_model(folder: Path) -> str | None:
    manifest = folder / "manifest.json"
    if not manifest.is_file():
        return None
    return (json.loads(manifest.read_text()).get("env") or {}).get("rover_model")


def matched_pairs(runs_dir: Path) -> list[tuple[Path, Path, tuple[str, float, float]]]:
    """Nominal and heavy runs of the same scenario. Quarantined or unlabeled runs never pair."""
    by_key: dict[tuple[str, float, float], dict[str, Path]] = {}
    for folder in sorted(p for p in runs_dir.iterdir() if p.is_dir()):
        if (folder / "quarantine.json").is_file():
            continue
        key = _scenario_key(folder)
        model = _rover_model(folder)
        if key is None or model not in (DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL):
            continue
        by_key.setdefault(key, {}).setdefault(model, folder)
    return [
        (models[DEFAULT_ROVER_MODEL], models[HEAVY_ROVER_MODEL], key)
        for key, models in sorted(by_key.items())
        if DEFAULT_ROVER_MODEL in models and HEAVY_ROVER_MODEL in models
    ]


@pytest.mark.p4
def test_harness_nominal_vs_heavy_platform(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """Matched Gazebo replays: distinct groups, heavy descriptors, and a harder heavy rover.

    Runs pair by (shape, size_m, speed_mps). The heavy rover must need more throttle at the
    commanded speed, or more time to reach it, by the placeholder ``HEAVY_MARGIN``. Mean
    speed is not used: idle time dominates it and the driver holds speed closed-loop.
    """
    runs_dir = require_path(harness_root / "runs")
    pairs = matched_pairs(runs_dir)
    if not pairs:
        require_path(runs_dir / "missing_matched_nominal_heavy_pair")

    for nom, heavy, key in pairs:
        nom_man = json.loads((nom / "manifest.json").read_text())
        heavy_man = json.loads((heavy / "manifest.json").read_text())
        assert nom_man["group_id"] != heavy_man["group_id"], key

        nom_beacon = json.loads((nom / "models" / "beacon.json").read_text())
        heavy_beacon = json.loads((heavy / "models" / "beacon.json").read_text())
        assert (
            nom_beacon["params"]["led_positions_body_m"]
            != heavy_beacon["params"]["led_positions_body_m"]
        ), key

        nom_car = json.loads((nom / "models" / "car.json").read_text())
        heavy_car = json.loads((heavy / "models" / "car.json").read_text())
        assert float(heavy_car["params"]["mass_kg"]) > float(nom_car["params"]["mass_kg"]), key

        result = compare_pair(nom, heavy, commanded_mps=key[2])
        assert result["throttle_higher"] or result["slower_to_speed"], (key, result)
