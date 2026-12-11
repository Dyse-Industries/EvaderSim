# Model Learning & Analysis

Post-run analysis, system identification, and parameter sizing in `evader-py` are organized **model by model** around one base interface (`Subsystem`) backed by a **single-pass HDF5 extraction** (`run.h5`). Each physical or algorithmic subsystem owns its residual math, flight-code replay, and parameter fit, without re-decoding MCAP bags per model.

## One-shot Extraction (`bag + truth` → `run.h5`)

Decoding an MCAP bag once per model is too slow, and hardcoding topic lists in the extractor couples it to model internals. Instead, each `Subsystem` **declares its extraction targets** (the ROS topics/params and whether it needs truth). The generic extractor (`evader extract`, or the first step of `evader analyze`) pools targets across registered subsystems, reads the closed MCAP bag and `truth_<stamp>.jsonl` **in a single pass**, and writes `runs/<stamp>/run.h5`:

```text
runs/<stamp>/run.h5
├── meta/                  # run_id, group_id, env, sw, resolved_config, camera_info, tf_static, frames
├── streams/               # typed columnar arrays from the bag + truth (read-only after extract)
│   ├── tf                 # t_ns, xyz, quat
│   ├── rc                 # t_ns, channels
│   ├── obs                # t_ns, pose_xyz, pose_quat, pose_valid, centroids, led_ids
│   ├── odom               # t_ns, xyz, yaw, cov
│   ├── cmd                # t_ns, twist
│   ├── track_status       # t_ns, state
│   └── truth/             # sim_time, rover (n, e, d, yaw_ned, ...), quad (n, e, d, ...)
└── models/<name>/         # per-model stage outputs written by analyze / replay
    ├── config             # resolved declared + active params
    ├── stats              # direct bag observables, residuals, noise estimates
    └── replay             # flight-code replay outputs + post-hoc truth error
```

- **Why HDF5:** Typed NumPy arrays with zero JSON-parse overhead on 10k-row time series, hierarchical groups (`/streams/`, `/models/<name>/`), compression, and direct slicing in both `evader-py` and Jupyter notebooks (`h5py`).
- **One decode, many readers:** The extractor knows nothing about model math; it only decodes the union of declared targets into `/streams/`*. Each `Subsystem` is then invoked on `run.h5` **only if all of its declared targets are present**.

## Model Dependency Graph

Five subsystems cover the companion loop in causal order so upstream disturbances are separated before downstream plants, filters, and controllers are fitted:

```mermaid
flowchart LR
    PERC["1. perception\n(camera + LEDs + detector)"]
    QUAD["2. quad\n(plant lag + nav pose error)"]
    CAR["3. car\n(rc_mapping + car_dynamics)"]
    EST["4. estimator\n(ekf + measurement)"]
    FOL["5. follow\n(viewing_follow)"]

    PERC --> EST
    QUAD --> PERC
    QUAD --> EST
    QUAD --> FOL
    CAR --> EST
    EST --> FOL
```

| Subsystem | Flight code | Declared (fixed) | Learned / sized from `run.h5` & replay |
| :--- | :--- | :--- | :--- |
| `perception` | `geom.pinhole_frames`, `estimation.beacon_detector` | `CameraGeometry` ($K$, distortion, mount TF), `BeaconLayout` (3D LED coords, triangles, `beacon_height_m`) | Blob thresholds/area bounds, `SolveLimits`, intrinsic centroid std $\sigma_c$, PnP pose std, dropout/false-blob rates, camera `stamp_lag_s` |
| `quad` | `host.plant.quad` (host surrogate for MAVROS/ArduCopter) | Max tilt (`ANGLE_MAX`), frame conventions | Velocity lag $\tau_s$, drag, reported `/tf` attitude bias & noise, position noise, tilt-coupled common-mode pixel shift |
| `car` | `estimation.rc_mapping`, `estimation.car_dynamics` | RC `.parm` limits/deadzones, URDF mass, yaw inertia, axle distances | Steering/throttle delay & lag, steer/motor gains, coast braking/drag, open-loop horizon residual |
| `estimator` | `estimation.ekf`, `estimation.ekf_measurement` | Process `dt`, upstream `car` / `perception` / `quad` models | Process noise `Q`, per-LED + shared camera-pose `R`, `gate_px`, `initial_std`, `lost_after_s`, `locked_hold_s` |
| `follow` | `guidance.viewing_follow` | Upstream `quad` lag $\tau_s$, speed/altitude envelope | `kp`, `kff`, `kz`, `k_yaw`, `trail` curve, FOV retention & tracking RMS |

`CameraGeometry` (quad-owned) and `BeaconLayout` (rover-owned) remain separate data structures so any camera pairs with any rover (`evadersim_rover`, `evadersim_rover_heavy`), while `perception` evaluates and fits their joint observation equation on `/streams/obs`.

Perception projects LEDs through the true quad pose (`/streams/truth` joined with the rover) and through the reported `/tf` pose of `uav/base_link`. The true pose isolates intrinsic centroid noise $\sigma_c$, PnP accuracy, and `stamp_lag_s`; the reported pose isolates tilt-coupled `du, dv`. The beacon frame sits `beacon_height_m` above the rover origin (`0.13 m` nominal, `0.14 m` heavy). Estimator NEES against truth is 3-DOF on map `(X, Y, phi)`.

## The `Subsystem` Base Interface

Concrete subclasses live in `evader_py/host/subsystems/<name>.py`. Defining the class registers it. Runners ask `Subsystem.registered()` for those classes. Descriptor files carry parameters only and never name a class.

```python
import importlib
import inspect
import pkgutil
from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from typing import Any, ClassVar, Generic, TypeVar

import h5py

ConfigT = TypeVar("ConfigT")
StatsT = TypeVar("StatsT")


class Subsystem(ABC, Generic[ConfigT, StatsT]):
    """Vertical contract for one learnable/evaluatable subsystem."""

    name: str
    topics: tuple[str, ...]
    needs_truth: bool = True
    upstream: tuple[str, ...] = ()

    _registry: ClassVar[dict[str, type[Subsystem]]] = {}

    def __init_subclass__(cls, **kwargs: object) -> None:
        super().__init_subclass__(**kwargs)
        if inspect.isabstract(cls):
            return
        if cls.name in cls._registry:
            raise TypeError(f"duplicate subsystem {cls.name}")
        cls._registry[cls.name] = cls

    @classmethod
    def registered(cls) -> tuple[type[Subsystem], ...]:
        """Import `evader_py.host.subsystems` and return the concrete subclasses."""
        import evader_py.host.subsystems as pkg

        for info in pkgutil.iter_modules(pkg.__path__):
            importlib.import_module(f"{pkg.__name__}.{info.name}")
        return tuple(cls._registry[name] for name in sorted(cls._registry))

    @abstractmethod
    def load_config(self, run: h5py.File) -> ConfigT:
        """Resolve declared geometry/firmware specs and active params from `run.h5:/meta`."""

    @abstractmethod
    def analyze(self, run: h5py.File, cfg: ConfigT) -> StatsT:
        """Compute direct observables, residuals, and noise estimates from `/streams/*`."""

    @abstractmethod
    def replay(self, run: h5py.File, cfg: ConfigT) -> StatsT:
        """Re-execute the flight function on `/streams/*` inputs under `cfg`, joining `/streams/truth` post-hoc."""

    @abstractmethod
    def fit(
        self,
        runs: Sequence[h5py.File],
        initial: ConfigT,
        upstream: Mapping[str, Any],
    ) -> tuple[ConfigT, dict[str, Any]]:
        """Fit plant/noise parameters or size gains/gates across 1..N runs; return (config, fit_report)."""

    @classmethod
    @abstractmethod
    def summary(cls) -> str:
        """Return this model's inputs, outputs, and fixed, learned, and sized parameters."""
```

`models/<name>.json` carries `base` and `params` for that `Subsystem.name`. A run's active set is those file stems. Runners keep a class when `cls.name` is in that set, and `load_config` reads the matching descriptor from `run.h5:/meta`. A descriptor with no subclass is an error. A subclass with no descriptor is omitted from that run.

Extract unions `topics` and `needs_truth` over the active classes. Analyze and replay skip a class whose declared targets are absent. Fit sorts the active classes by `upstream`. Those names are the edges in the dependency graph above.

### Design Invariants

1. One flight implementation. `replay` calls the exact function or state machine the companion node runs—never a simplified re-implementation. On fixed inputs, `replay(run, live_cfg)` reproduces the bag's recorded outputs.
2. Single-run to multi-run without extra layers. `analyze` and `replay` operate on one `run.h5`. Pooling across a sweep is passing `runs: Sequence[h5py.File]` from the same configuration group into `fit`.
3. Identifiability & fixed declarations. `fit` never alters declared physical dimensions, URDF properties, firmware `.parm` limits, or external camera intrinsics/extrinsics. Fitted values record sample count, uncertainty, and provenance.
4. Incremental registration. A subsystem enters the CLI by subclassing `Subsystem` in `evader_py/host/subsystems/` after its vertical slice (`analyze` → `replay` → `fit`) is verified on real `run.h5` data. A class with no descriptor is omitted. A descriptor with no class is an error. Unimplemented subsystems are omitted rather than stubbed.

## Execution & Output Layout

| Stage | Entry | What runs | Output |
| :--- | :--- | :--- | :--- |
| Sim procedure | `evadersim validate` or `evadersim sweep` (from `sim/`) | Gazebo, both autopilots, companion, and scenario driver | `sim/results/<test>/<case>/` (`run.json` with `status_code` 0 or 3, closed MCAP bag, `truth_<stamp>.jsonl`). No accuracy verdict in the runner. |
| Single-pass extract | `evader extract` | Unions `topics` / `needs_truth` across registered subsystems; reads MCAP + `truth_<stamp>.jsonl` once | `runs/<stamp>/run.h5` (`/meta` + `/streams/*`) |
| Per-run analysis | `evader analyze` | `extract` (if needed) + `load_config` → `analyze` → `replay` for each subsystem whose targets are present | `runs/<stamp>/run.h5` (`/models/<name>/*`) + `manifest.json` |
| Group fit & score | `evader score` (or `evader fit`) | Groups valid `runs/*` by `group_id`, runs `fit` and `replay` in dependency order across each group's `run.h5` files | `index.json` and `groups/<group_id>/` (`manifest.json`, `fit.h5`, `verdict.json`) |
| Offline host check | `evader scenario` | Ideal car + quad plant in process (no Gazebo, no ROS) | Multi-seed NEES/NIS consistency summary and offline 3D `replay.html` |

### Run Groups (`group_id`)

Runs pool together when they share the same physical and algorithmic configuration:

- Active model descriptors
- Simulation world content hash (`world_sha256`), active `rover_model` and URDF hash, and ArduPilot `.parm` hashes
- Repository `git_commit` and dirty state

Local container build IDs (`image_digests`) are recorded for diagnostics only and excluded from `group_id` so multi-case sweeps group cleanly by `(rover_model, world, commit)`.

## Who Sees Truth

Gazebo writes `truth_<stamp>.jsonl` beside the run (`truth.jsonl` symlinks the latest). The companion container mounts its log folder, `evader-py`, and `ros/` configs/packages; it never mounts `sim/` and never sees truth.

```mermaid
flowchart LR
    subgraph simrun [Sim session or test run]
        GZ[Gazebo]
        COMP[companion]
        RUN[evadersim_py]
        GZ -->|camera and clock| COMP
        GZ -->|truth jsonl| RUN
        COMP -->|bag| RUN
        RUN --> OUT[run.json]
    end
    subgraph host [Host / analysis container, post-run]
        BAG[MCAP bag]
        TRUTH[truth jsonl]
        EXT[evader extract]
        H5[run.h5]
        SUB["Subsystem\n(analyze → replay → fit)"]
        BAG --> EXT
        TRUTH --> EXT
        EXT --> H5
        H5 --> SUB
    end
```

Inside `Subsystem.replay`, flight algorithms receive only recorded sensor, TF, and RC inputs from `/streams/*`; `/streams/truth` is accessed exclusively by post-step residual, RMSE, and NEES evaluators.

## Frames and Time

Extract writes `/meta/frames` for every run. Subsystems read it. It is not a `load_config` result and it is not stored under `/models/`.

- **World:** Gazebo world is ENU.
- **Truth:** `/streams/truth` carries `sim_time` and rover/quad poses in NED (`n`, `e`, `d`, `yaw_ned`, `roll_enu`, `pitch_enu`). No speed column.
- **Map:** Horizontal coordinates are East/North (`X = e`, `Y = n`). ENU heading is `phi = π/2 − yaw_ned`.
- **Stream time:** `/streams/`* clocks are message stamps `t_ns`.

## Notebooks & Vertical Development Loop

Notebooks under [`../analysis/notebooks/`](../analysis/README.md) are **read-only interactive workbenches**:

- Zero code in `evader-py`, `evadersim-py`, or `ros/` imports or depends on a notebook.
- Notebooks never write or mutate `.py`, `.yaml`, or `sim/results/` files.

The notebooks list runs and print the existing model and stats files through `evader_py.host.replay_io`.
