# EvaderSim system

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. Where this page and the code differ, the code is right and this page is stale.

The running system is one companion ROS 2 graph inside the SITL container stack. A quad (ArduCopter) flies over a 1/8 scale car (ArduRover) with no GPS. The quad's bore IR camera sees a 4-LED infrared beacon on the car's roof, and the companion turns each frame into the car's pose in the map frame. The same companion image runs on the Raspberry Pi 5; sim and field differ only by `config:=sim` or `config:=field`.

To run it, follow the walkthrough in [`../README.md`](../README.md). The rqt layout is [`../sim/rqt/evadersim.perspective`](../sim/rqt/evadersim.perspective).

## The stack that runs

```mermaid
flowchart LR
    subgraph SITL["SITL stack (sim/compose.yaml)"]
        GZ["gz: Gazebo, air_ground.sdf"]
        CP["copter: ArduCopter SITL, instance 0"]
        RV["rover: ArduRover SITL, instance 1"]
        BR["clock-bridge: /clock and bore IR into ROS"]
        OPS["browser session: rc-bridge, fpv, session"]
        RUNS["test runs: harness, scenarios, eval"]
    end
    subgraph COMP["companion container (field image)"]
        MR["mavlink-router"]
        MU["mavros /uav"]
        MG["mavros /ugv"]
        BD["beacon_detector"]
        UE["ugv_estimator"]
        GS["uav_goal_server"]
        PC["uav_position_controller"]
    end
    GZ <--> CP
    GZ <--> RV
    GZ --> BR --> BD --> UE
    CP <--> MR
    RV <--> MR
    MR <--> MU
    MR <--> MG
    MG -- "RC channels" --> UE
    UE -- "/ugv/odom, /ugv/track_status" --> GS
    UE -- "/ugv/odom, /ugv/track_status" --> PC
    GS -- "velocity and position setpoints" --> MU
    PC -- "velocity setpoints" --> MU
    OPS -- "RC receiver packets, car" --> RV
    RUNS -- "RC receiver packets, car (track-car)" --> RV
```

- **The companion flies the quad. It does not drive the car.** No companion node publishes a command to the car. The car is driven through its SITL RC receiver port (UDP 5511): by the browser session's `rc-bridge`, or by the `track-car` scenario. Neither uses RC override.
- **The car estimate.** `beacon_detector` solves the beacon pose in the camera optical frame. `ugv_estimator` places each fix with the camera pose at the frame's capture stamp and publishes it on `/ugv/odom`. It builds the car process model and reads the car's RC sticks, but it does not call the filter yet. See [`companion.md`](companion.md).
- **The quad.** `uav_goal_server` runs one goal at a time (`HoverAt` or `FollowCar`). `uav_position_controller` is always on. Both are in the launch, and both publish `/uav/mavros/setpoint_velocity/cmd_vel` while a follow is locked.
- **The algorithms** the nodes call live in `evader-py` and are imported, not copied. See [`algorithms.md`](algorithms.md).
- **The boundary.** The companion container mounts its own log folder and `evader-py`. It does not mount `sim/` and never sees ground truth. Truth goes only to the evaluators.

## What a run does

| Run | Start | What happens | Result |
| :--- | :--- | :--- | :--- |
| Browser session | `./evader sim` | Gazebo, both autopilots and the companion start. `session` parks the car 3 m north. The `goal` service sends a one-hour `FollowCar`: the quad arms, climbs to 20 m and follows the car. The person drives the car from http://localhost:8090/ | Logs only |
| Smoke | `./evader test smoke` | Gazebo clock and both vehicles reach ROS through mavlink-router and mavros; the quad takes GUIDED, arm and disarm | Records what it saw; no pass line |
| Find the parked car | `./evader test find` | `HoverAt` holds the quad 15 m over the launch point while the car is parked nearby, at four placements | Mission and accuracy per placement, one set verdict |
| Track the moving car | `./evader test track` | `FollowCar` flies the quad; the scenario drives the car round a 5 m square through its RC receiver port, steering from truth | Errors and gaps reported; no pass line |

Each run is described in [`sitl.md`](sitl.md) and [`../sim/README.md`](../sim/README.md).

## Open items

These are open in the code, not decided here.

- The filter (`evader_py.ekf`) is not called by any node. `/ugv/odom` is one beacon fix per message.
- Odometry covariance is not estimated: the node writes `-1` in the first pose and twist covariance entries. Track height variance is also `-1`.
- Height is the PnP range alone. Baro fusion is not in the node.
- Two nodes publish the quad velocity setpoint while a follow is locked. `uav_position_controller` does not check whether a goal is running, so it also publishes during a `HoverAt` hold once the track locks.
- Every follow gain, the trail curve and the stale limit are bring-up values, untuned.
- The detector's match gate, RMS limit and `min_matched` are bring-up values, not tuned on sim or field frames.
- Field values are unmeasured: camera mounts (`config/mounts/` has only `sim.yaml`), the car's RC calibration, and the SiK link device path.
- The beacon layout is the 4-LED dual triangle for now; the layout optimization may replace it.

## Index

**System docs (this set)**

| Doc | Owns |
| :--- | :--- |
| `system.md` | This page: the stack that runs, what a run does, the index |
| [`sitl.md`](sitl.md) | The container subsystem: images, services, ports, models, harness, scenarios, eval, the browser session |
| [`analysis/README.md`](analysis/README.md) | From a SITL bag and truth file to the host report and replay page |
| [`companion.md`](companion.md) | The companion image, node by node, as the launch starts it |
| [`algorithms.md`](algorithms.md) | `evader-py`: modules the nodes call, and modules that exist only for host checks |

**Runbooks** (left where they are)

| File | For |
| :--- | :--- |
| [`../README.md`](../README.md) | Sim walkthrough, eight steps |
| [`../sim/README.md`](../sim/README.md) | Images, quick commands, the scored runs |
| [`../sim/rc_input/README.md`](../sim/rc_input/README.md) | The browser controller |
| [`../ros/README.md`](../ros/README.md) | Building the companion image and workspace |

**Written models** (linked, not copied into the system docs)

| Doc | Model |
| :--- | :--- |
| [`estimation/car-dynamics-proposal.md`](estimation/car-dynamics-proposal.md) | Car process |
| [`estimation/car-ekf-design.md`](estimation/car-ekf-design.md) | Filter contract, including the node wiring still to land |
| [`estimation/ekf-measurement-model-design.md`](estimation/ekf-measurement-model-design.md) | Beacon measurement math |
| [`simulation/quad-plant-design.md`](simulation/quad-plant-design.md) | Quad plant for host checks |
| [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md) | Operator input requirements |
| [`perception/camera-localization-sizing.md`](perception/camera-localization-sizing.md) | Sizing formulas (its LED coordinates are an older layout) |
| [`perception/placement-noise.ipynb`](perception/placement-noise.ipynb), [`../evader-py/notebooks/measurement-model.ipynb`](../evader-py/notebooks/measurement-model.ipynb), [`../evader-py/notebooks/car-dynamics.ipynb`](../evader-py/notebooks/car-dynamics.ipynb) | Notebooks that exercise the models |

**Results and plans** (not descriptions of what runs)

- [`estimation/estimator-report-2026-12-03.md`](estimation/estimator-report-2026-12-03.md): results memo from a host sweep with the old camera path and the old LED layout.
- [`estimation/estimator-analysis-tools-proposal.md`](estimation/estimator-analysis-tools-proposal.md): the host analysis tools.
- [`datasets/run-datasets-design.md`](datasets/run-datasets-design.md) and [`perception/led-layout-optimization.ipynb`](perception/led-layout-optimization.ipynb): work not in the tree yet.

**Citation stores.** The `research/` folders hold JSON and BibTeX sources for the written models. They are not system docs.
