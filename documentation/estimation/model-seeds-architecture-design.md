# Model & Seeds Architecture

## Purpose

Define a unified, versioned `Model` + `Seeds` interface across `evader_py.estimation` (`process`, `measurement`, `ekf`) so the ROS node (`ugv_estimator`), the P1–P4 verification pipeline, notebooks, and tests all run the exact same model-binding and parameter-loading contract.

This document supersedes the ad-hoc `example_parameters()` and module-global noise constants (`PROCESS_NOISE_STD`, `BRINGUP_SIGMA_C_PX`, `_POSE_STD`) referenced in `car-dynamics-proposal.md`, `ekf-measurement-model-design.md`, and `evader-ekf-design.md`.

---

## Core Abstractions

### 1. `Seeds` (Versioned Parameter + Noise Checkpoint)

A frozen, JSON-serializable data object containing everything needed to drive a compatible `Model` architecture, including stochastic/sampled noise parameters.

```python
@dataclass(frozen=True)
class ProcessSeeds:
    dt_s: float
    # Vehicle / actuator parameters (e.g., wheelbase, gains, delays)


@dataclass(frozen=True)
class MeasurementSeeds:
    beacon_height_m: float
    gate_px: float
    sigma_c_px: float
    camera_intrinsics: dict[str, float]  # fx, fy, cx, cy
    led_positions_body_m: list[list[float]]  # N x 3


@dataclass(frozen=True)
class FilterSeeds:
    initial_std: list[float]  # [X, Y, phi, v]
    lost_after_s: float
    process_noise_std: dict[str, float]  # {"X": ..., "Y": ..., "phi": ..., "v": ...}
    pose_std: list[float]  # 6-element [tx, ty, tz, rx, ry, rz]


@dataclass(frozen=True)
class Seeds:
    arch: str  # e.g. "ekf_kinematic_v1"
    version: str  # e.g. "bringup", "2026-12-05_10-27-31", "draw_05"
    process: ProcessSeeds
    measurement: MeasurementSeeds
    filter: FilterSeeds
    provenance: dict[str, Any]  # source, score (e.g. mean_position_rmse_m), rng_seed
```

### 2. `Model` (Versioned Algorithm Architecture)

A stateless algorithm bundle identified by `arch: str` that binds `ProcessModel`, `MeasurementModel`, and `Estimator` (`ekf`).

```python
class Model(Protocol):
    arch: str

    def validate(self, seeds: Seeds) -> None:
        """Raise ValueError if seeds.arch != self.arch."""

    def step(
        self, state: Estimate, obs: Observation, command: tuple[float, float], seeds: Seeds
    ) -> Estimate: ...

    def run(
        self,
        inputs: Sequence[StepInput],
        observations: Sequence[Observation],
        seeds: Seeds,
        rng: np.random.Generator | None = None,
    ) -> list[Estimate]: ...
```

### 3. Registry (`evader_py.estimation.registry`)

```python
def load_model(arch: str = "ekf_kinematic_v1") -> Model: ...


def load_seeds(ref: str = "bringup", *, root: Path | None = None) -> Seeds:
    """Resolve 'bringup', 'latest', 'best', or a path/run-id to a Seeds object."""
```

- `"bringup"`: Returns the built-in bring-up `Seeds` (replaces `example_parameters()` + `BRINGUP_SIGMA_C_PX` + `PROCESS_NOISE_STD`).
- `"best"` / `"latest"`: Reads `grade_latest/verdict.json` (`scored_draws[0]`) under `sim/results/analysis` (or `root`).
- Explicit path or `<run_id>`: Loads a specific `Seeds` JSON or P4 draw.

### 4. Module Responsibilities

- **`evader_py/estimation/seeds.py`:** Defines `ProcessSeeds`, `MeasurementSeeds`, `FilterSeeds`, `Seeds` (with `.to_dict()` / `.from_dict()`), and `load_seeds` / `load_model`.
- **`evader_py/estimation/process.py`:** Adds `Model.from_seeds(seeds.process)` while keeping `step()` and `jacobian_step()` unchanged.
- **`evader_py/estimation/measurement.py`:** Adds `MeasurementModel(seeds.measurement)` wrapping `CameraGeometry`, `layout_m`, `beacon_height_m`, `sigma_c_px`, and `gate_px` over the existing pure functions.
- **`evader_py/estimation/ekf.py`:** Adds `Estimator(arch, seeds)` binding `ProcessModel`, `MeasurementModel`, `process_noise_std`, `pose_std`, `initial_std`, and `lost_after_s`, exposing `.validate()`, `.step()`, and `.run()`.

---

## Layer Integration

| Layer | Module | Before | After |
| :--- | :--- | :--- | :--- |
| **Process** | `evader_py.estimation.car_dynamics` | `Model(example_parameters(), dt, KINEMATIC, RK2)` | `ProcessModel(arch, seeds.process)` |
| **Measurement** | `evader_py.estimation.measurement` | Loose `geometry`, `cg_height_m`, `sigma_c_px`, `layout_m` args | `MeasurementModel(arch, seeds.measurement)` |
| **Filter** | `evader_py.estimation.ekf` | Module globals `PROCESS_NOISE_STD`, `BRINGUP_SIGMA_C_PX` | `Estimator(arch, seeds.filter)` |
| **ROS Node** | `ugv_estimator` | Manually constructs `Model` + `bore_camera()` + globals | `load_model("ekf_kinematic_v1")` + `load_seeds("bringup")` overlaid by ROS params |
| **Harness** | `evader_py.host` (P1–P4) | P1/P3 duplicate filter loop & `params.json` merging | P1/P3 call `model.run(..., seeds=seeds)`; P2 pools `Seeds` fields; P4 ranks and emits `"best"` `Seeds` |

---

## Developer Usage (Notebooks & Tests)

```python
from evader_py.estimation.registry import load_model, load_seeds

model = load_model("ekf_kinematic_v1")
seeds = load_seeds("best")  # or "bringup", "latest", or a specific path

# Compatibility is enforced automatically (raises if seeds.arch != model.arch)
model.validate(seeds)
```
