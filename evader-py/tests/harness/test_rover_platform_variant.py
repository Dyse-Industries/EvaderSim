"""Nominal vs heavy rover platform: URDF/descriptor diffs, cohort isolation, harness gate."""

from __future__ import annotations

import itertools
import json
import math
import xml.etree.ElementTree as ET
from collections.abc import Callable
from pathlib import Path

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


def _mean_speed_mps(truth_path: Path) -> float:
    rows = [json.loads(line) for line in truth_path.read_text().splitlines() if line.strip()]
    if len(rows) < 2:
        return 0.0
    speeds: list[float] = []
    for a, b in itertools.pairwise(rows):
        ta, tb = float(a["t"]), float(b["t"])
        dt = tb - ta
        if dt <= 0.0:
            continue
        sa, sb = a["state"], b["state"]
        dx = float(sb[0]) - float(sa[0])
        dy = float(sb[1]) - float(sa[1])
        speeds.append(math.hypot(dx, dy) / dt)
    return float(np.mean(speeds)) if speeds else 0.0


def assert_heavy_slower_than_nominal(
    *,
    nominal_mean_speed_mps: float,
    heavy_mean_speed_mps: float,
    min_ratio: float = 1.05,
) -> None:
    """Directional check: nominal mean speed exceeds heavy by ``min_ratio``."""
    assert nominal_mean_speed_mps > heavy_mean_speed_mps * min_ratio, (
        f"expected nominal speed {nominal_mean_speed_mps} > "
        f"{min_ratio}× heavy {heavy_mean_speed_mps}"
    )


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
    assert p_heavy.steer_gain < p_nom.steer_gain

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
    assert m_nom["cohort_id"] != m_heavy["cohort_id"]


def test_active_rover_model_splits_env_cohort_identity() -> None:
    """Recording rover_model (+ active SDF hash when present) changes cohort_id."""
    env_nom = collect_env_sw(REPO_ROOT, rover_model=DEFAULT_ROVER_MODEL)
    env_heavy = collect_env_sw(REPO_ROOT, rover_model=HEAVY_ROVER_MODEL)
    assert env_nom["env"]["rover_model"] == DEFAULT_ROVER_MODEL
    assert env_heavy["env"]["rover_model"] == HEAVY_ROVER_MODEL

    # Same descriptors + different env rover identity → different cohort_id
    # even when SDF files are absent (hashes null); rover_model alone enters the hash.
    shared = {
        "car": car_descriptor(example_parameters(), dt_s=0.05),
        "beacon": beacon_descriptor(0.13, SIM_LED_LAYOUT_BODY),
    }
    cid_a = build_run_manifest("a", shared, env_sw=env_nom)["cohort_id"]
    cid_b = build_run_manifest("b", shared, env_sw=env_heavy)["cohort_id"]
    assert cid_a != cid_b

    # SDF hashes are only available in the monorepo (companion image has no sim/).
    if NOMINAL_URDF.is_file() and HEAVY_URDF.is_file():
        assert env_nom["env"]["rover_sdf_sha256"] != env_heavy["env"]["rover_sdf_sha256"]
        assert env_nom["env"]["rover_sdf_sha256"] == file_sha256(NOMINAL_URDF)
        assert env_heavy["env"]["rover_sdf_sha256"] == file_sha256(HEAVY_URDF)


def test_speed_comparison_helper_and_negative_control() -> None:
    """Comparison helper accepts a slower heavy vehicle and rejects inverted stats."""
    assert_heavy_slower_than_nominal(
        nominal_mean_speed_mps=1.5, heavy_mean_speed_mps=0.9, min_ratio=1.05
    )
    with pytest.raises(AssertionError):
        assert_heavy_slower_than_nominal(
            nominal_mean_speed_mps=0.9, heavy_mean_speed_mps=1.5, min_ratio=1.05
        )


def _runs_by_model(runs_dir: Path) -> tuple[list[Path], list[Path]]:
    """Nominal and heavy run folders under ``runs_dir``, by the rover model each recorded."""
    nominal_runs: list[Path] = []
    heavy_runs: list[Path] = []
    for folder in sorted(p for p in runs_dir.iterdir() if p.is_dir()):
        manifest_path = folder / "manifest.json"
        if not manifest_path.is_file():
            continue
        manifest = json.loads(manifest_path.read_text())
        env = manifest.get("env") or {}
        model = env.get("rover_model")
        if model is None:
            # Fall back to params.json / models when older artifacts omit env.rover_model.
            params_path = folder / "params.json"
            if params_path.is_file():
                model = json.loads(params_path.read_text()).get("rover_model")
        if model == HEAVY_ROVER_MODEL:
            heavy_runs.append(folder)
        elif model == DEFAULT_ROVER_MODEL:
            # Unlabeled runs are only taken as nominal by the fallback below.
            nominal_runs.append(folder)

    if not nominal_runs:
        # Secondary: CASE/name contains no heavy suffix but sibling heavy exists.
        for folder in sorted(p for p in runs_dir.iterdir() if p.is_dir()):
            if HEAVY_ROVER_MODEL in folder.name:
                continue
            if (folder / "series" / "truth.jsonl").is_file() or (folder / "truth.jsonl").is_file():
                man = folder / "manifest.json"
                if man.is_file():
                    env = json.loads(man.read_text()).get("env") or {}
                    if env.get("rover_model") in (None, DEFAULT_ROVER_MODEL):
                        nominal_runs.append(folder)
    return nominal_runs, heavy_runs


@pytest.mark.p4
def test_harness_nominal_vs_heavy_platform(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """Matched Gazebo replays: distinct cohorts and heavy mean truth speed is lower."""
    runs_dir = harness_root / "runs"
    if not runs_dir.is_dir():
        require_path(runs_dir)

    nominal_runs, heavy_runs = _runs_by_model(runs_dir)

    require_path(nominal_runs[0] if nominal_runs else runs_dir / "missing_nominal_run")
    require_path(heavy_runs[0] if heavy_runs else runs_dir / "missing_heavy_run")

    nom = nominal_runs[0]
    heavy = heavy_runs[0]
    nom_man = json.loads((nom / "manifest.json").read_text())
    heavy_man = json.loads((heavy / "manifest.json").read_text())
    assert nom_man["cohort_id"] != heavy_man["cohort_id"]

    nom_beacon = json.loads((nom / "models" / "beacon.json").read_text())
    heavy_beacon = json.loads((heavy / "models" / "beacon.json").read_text())
    assert (
        nom_beacon["params"]["led_positions_body_m"]
        != heavy_beacon["params"]["led_positions_body_m"]
    )

    nom_car = json.loads((nom / "models" / "car.json").read_text())
    heavy_car = json.loads((heavy / "models" / "car.json").read_text())
    assert float(heavy_car["params"]["mass_kg"]) > float(nom_car["params"]["mass_kg"])

    def _truth(folder: Path) -> Path:
        for candidate in (folder / "series" / "truth.jsonl", folder / "truth.jsonl"):
            if candidate.is_file():
                return candidate
        raise FileNotFoundError(folder)

    assert_heavy_slower_than_nominal(
        nominal_mean_speed_mps=_mean_speed_mps(_truth(nom)),
        heavy_mean_speed_mps=_mean_speed_mps(_truth(heavy)),
        min_ratio=1.05,
    )
