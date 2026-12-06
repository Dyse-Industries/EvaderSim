"""Versioned parameter and noise checkpoints (Seeds) and model registry."""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from evader_py.estimation.example_coefficients import SIM_LED_LAYOUT_BODY, bore_camera

DEFAULT_ARCH = "ekf_kinematic_v1"


@dataclass(frozen=True)
class ProcessSeeds:
    """Process model timing and vehicle parameters."""

    dt_s: float = 0.0333333333


@dataclass(frozen=True)
class MeasurementSeeds:
    """Camera, LED layout, and pixel-noise parameters."""

    beacon_height_m: float
    gate_px: float
    sigma_c_px: float
    camera_intrinsics: dict[str, float]
    led_positions_body_m: list[list[float]]


@dataclass(frozen=True)
class FilterSeeds:
    """EKF initialization, process noise, and track-loss parameters."""

    initial_std: list[float]
    lost_after_s: float
    process_noise_std: dict[str, float]
    pose_std: list[float]


@dataclass(frozen=True)
class Seeds:
    """Versioned parameter + noise checkpoint compatible with a Model arch."""

    arch: str
    version: str
    process: ProcessSeeds
    measurement: MeasurementSeeds
    filter: FilterSeeds
    provenance: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a plain JSON-compatible dictionary."""
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Seeds:
        """Deserialize from a dictionary."""
        return cls(
            arch=str(data["arch"]),
            version=str(data["version"]),
            process=ProcessSeeds(**data["process"]),
            measurement=MeasurementSeeds(**data["measurement"]),
            filter=FilterSeeds(**data["filter"]),
            provenance=dict(data.get("provenance", {})),
        )


def bringup_seeds() -> Seeds:
    """Return the built-in bring-up Seeds."""
    cam = bore_camera()
    return Seeds(
        arch=DEFAULT_ARCH,
        version="bringup",
        process=ProcessSeeds(dt_s=0.0333333333),
        measurement=MeasurementSeeds(
            beacon_height_m=0.13,
            gate_px=5.0,
            sigma_c_px=0.3,
            camera_intrinsics={
                "fx": float(cam.f_px),
                "fy": float(cam.f_px),
                "cx": float(cam.cx),
                "cy": float(cam.cy),
            },
            led_positions_body_m=SIM_LED_LAYOUT_BODY.tolist(),
        ),
        filter=FilterSeeds(
            initial_std=[0.05, 0.05, 0.02, 0.5],
            lost_after_s=5.0,
            process_noise_std={"X": 0.02, "Y": 0.02, "phi": 0.02, "v": 0.2},
            pose_std=[0.05, 0.05, 0.05, 0.02, 0.02, 0.02],
        ),
        provenance={"source": "bringup"},
    )


def _analysis_root(root: Path | None) -> Path:
    if root is not None:
        return Path(root)
    return Path("sim/results/analysis")


def load_seeds(ref: str = "bringup", *, root: Path | None = None) -> Seeds:
    """Resolve 'bringup', 'best', 'latest', or a JSON file path to a Seeds object."""
    if ref == "bringup":
        return bringup_seeds()

    if ref in ("best", "latest"):
        verdict_path = _analysis_root(root) / "grade_latest" / "verdict.json"
        verdict = json.loads(verdict_path.read_text())
        top = verdict["scored_draws"][0]
        base = bringup_seeds()
        p = top["params"]
        n = top["noise"]
        sigma = float(n.get("cam_sigma_px", p.get("cam_sigma_px", n["centroid_std_px"])))
        q = p.get("process_noise_std") or base.filter.process_noise_std
        return Seeds(
            arch=DEFAULT_ARCH,
            version=str(top["draw"]),
            process=ProcessSeeds(dt_s=float(p["process_dt_s"])),
            measurement=MeasurementSeeds(
                beacon_height_m=float(p["beacon_height_m"]),
                gate_px=float(p["gate_px"]),
                sigma_c_px=sigma,
                camera_intrinsics=base.measurement.camera_intrinsics,
                led_positions_body_m=base.measurement.led_positions_body_m,
            ),
            filter=FilterSeeds(
                initial_std=[float(v) for v in p["initial_std"]],
                lost_after_s=float(p.get("lost_after_s", base.filter.lost_after_s)),
                process_noise_std={name: float(q[name]) for name in ("X", "Y", "phi", "v")},
                pose_std=base.filter.pose_std,
            ),
            provenance={
                "source": str(verdict_path),
                "draw": top["draw"],
                "mean_position_rmse_m": top["mean_position_rmse_m"],
                "reference": verdict.get("reference", "truth"),
            },
        )

    path = Path(ref)
    if path.is_file():
        return Seeds.from_dict(json.loads(path.read_text()))

    raise FileNotFoundError(f"cannot resolve seeds reference: {ref!r}")


def load_model(arch: str = DEFAULT_ARCH, seeds: Seeds | None = None) -> Any:
    """Load an Estimator model for ``arch`` (defaulting to bring-up seeds if omitted)."""
    from evader_py.estimation.ekf import Estimator

    if arch != DEFAULT_ARCH:
        raise ValueError(f"unknown model architecture: {arch!r}")
    return Estimator(arch, seeds or bringup_seeds())
