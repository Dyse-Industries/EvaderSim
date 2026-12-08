# Roadmap

## Baseline

The companion stack (`beacon_detector`, `ugv_estimator`, `uav_goal_server`, `uav_setpoint_controller`, `uav_mission`, `evader_operator`) closes the loop on `FollowCar` in SITL using a 4-LED IR beacon, kinematic car prediction with pixel-centroid EKF updates, and bring-up gains/covariances ([`system.md`](system.md), [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md#open-items)). Host tooling (`evadersim` and `evader`) runs smoke/track checks, closed-path sweeps, bag replay, parameter pooling, Monte Carlo sampling, and grading ([`pipelines.md`](pipelines.md)).

The future projects below are ordered by priority and dependency.

```mermaid
flowchart LR
    S0["Priority: Goal-Server State Machine, Guaranteed Land & Hover"]
    S1["Early Slice: Thin Training Console"]
    S2["Early Slice: Driven & Guided Rover Goals"]
    P1["1. ConOps Scenario Gymnasium"]
    P2["2. Operator & Sim Training Interface"]
    P3["3. Fitting, Outdoor IR & High-Speed Estimation"]
    P4["4. Off-board Evasion & Traversal Autonomy"]
    P5["5. Next-Gen Sim & ML Backends (On Hold)"]

    S0 --> S1
    S0 --> S2
    S1 --> P2
    S2 --> P3
    S2 --> P4
    P1 --> P2
    P1 --> P4
    P2 --> P3
    P3 --> P4
    P4 -.-> P5
```

---

## Early Slices

- **Priority — Goal-server state machine, guaranteed-`LAND` shutdown & operator `Hover` ([`uav-goal-server-proposal.md`](guidance/uav-goal-server-proposal.md)):** Formalize mid-air goal preemption (`FollowCar` ↔ `HoverAt` for an operator **Hover** button without landing), guarantee an unconditional shutdown `LAND` burst (bypassing ROS/`mavros` via raw MAVLink if containers are tearing down, backed by FCU heartbeat failsafe), and keep the rover `RELEASE`d for operator takeover at all times across all quad flight states.
- **Thin operator training slice:** Let `evader_operator` launch, pause (reusing existing `gz_client` / `gz-controls` support), and reset the existing tracking scenarios immediately rather than waiting on the full ConOps scenario gymnasium.
- **Scratch off-board rover goals (`Driven` + `Guided` modes):** Provide repeatable rover motion for sweeps and system-ID fits without external driver scripts, and establish the two command modes that later anchor tactical autonomy (Project 4):
  - **Driven mode (direct stick stream, ArduRover `MANUAL`):** The companion sends steering and throttle commands over the same quad-hosted RC radio path (`CarRcRadio`) as the human operator, closed-loop on `/ugv/odom`. Works immediately with `GPS_TYPE 0` / `EK3_SRC1_POSXY 0` in `ugv.parm`, and seeds low-level reactive maneuvers (breakaways, tight corner escapes).
  - **Guided mode (waypoints / path segments, ArduRover `GUIDED`):** The companion sends waypoints or local paths to the rover. Because ArduRover 4.5.7 refuses `GUIDED` while armed without an onboard position source (`ugv.parm` currently sets `GPS_TYPE 0`, `EK3_SRC1_POSXY 0`), native `GUIDED` requires feeding the companion's vision estimate back to ArduRover's EKF3 as an external position/yaw source (e.g., `VISION_POSITION_ESTIMATE` with `EK3_SRC1_POSXY=6`), whereas off-board path tracking can prototype over Driven mode in the interim. Seeds structured route/transit goals.

---

## 1. ConOps Scenario Gymnasium

Turn the two operational concepts—[`closed-area-evasion.md`](conops/closed-area-evasion.md) and [`traversal.md`](conops/traversal.md)—into a repeatable, Gym-style episode environment for evaluating and training the evader stack.

- **Episode lifecycle & API:** Standardized scenario definitions (arena geometry, spawn distributions, nominal paths, obstacle/terrain layouts, adversary count/policies, seed sets, and $T_{\max}$) with deterministic `reset` / rollout execution and structured episode telemetry.
- **Closed-area evasion scenarios:** Bounded GPS-denied arenas with perimeter walls/corners and holonomic lead-pursuit adversaries testing asymmetric speed-vs-agility tradeoffs and corner-pinning hazards.
- **Open-ground traversal scenarios:** Unmapped terrain between start and destination with operator-supplied nominal paths, static adverse terrain discovered online, and non-pursuing dynamic obstacles.
- **Evaluators & strict boundary:** Formal termination detectors (`Captured`, `Stuck`, `Destination reached`, `Timed out`) and component scoring metrics implemented strictly in the simulation harness with negative controls. Companion nodes receive only camera, MAVLink, and radio messages—never truth state, scenario IDs, or fault flags.
- **Pipeline integration:** Multi-seed scenario suites wired into `evadersim` and `evader score` so tracking and autonomy verdicts run over declared seed sets rather than single-seed demonstrations.

## 2. Operator & Sim Training Interface

Expand the early training slice in [`evader_operator`](../ros/src/evader_operator/README.md) and the FPV stack ([`fpv-design.md`](simulation/fpv-design.md), [`rc-operator-input-design.md`](simulation/rc-operator-input-design.md)) into a full human-in-the-loop training and benchmarking interface backed by Project 1 scenarios.

- **Scenario-driven sessions:** Select, launch, pause, and reset Project 1 evasion and traversal episodes from the operator console so human operators practice and benchmark against the exact scenarios used for autonomous evaluation.
- **Driver & pilot ergonomics:** Low-latency physical gamepad/RC-controller support alongside keyboard input, stabilized bore + forward/down mux FPV (`fpv_bore_mux`), and HUD cues (track state, link/arm state, battery, episode clock, and post-episode score breakdown without exposing unmodeled ground truth during active runs).
- **Structured dataset capture:** Tag and record human-driven scenario episodes (MCAP bags + `truth_<stamp>.jsonl`) to supply rich excitation trajectories for parameter fitting (Project 3) and baseline trajectories for autonomy (Project 4).

## 3. Parameter Fitting, Outdoor IR Model & High-Speed Estimation

Push beacon detection, state estimation, and quad following from slow bring-up speeds to full dynamic and outdoor envelopes using [`pipelines.md`](pipelines.md) (`evader design`, `analyze`, `score`).

- **Outdoor 850 nm IR camera & sun/smear sensor model:** Simulate narrowband 850 nm IR image formation with solar background, specular glint, exposure/saturation clipping, shot/read noise, and motion smear under software rendering ([`ir-camera-beacon-model.md`](sensors/ir-camera-beacon-model.md), `perception/research/ir-beacon-sun-sensor-model.json`). Clean-sim passes do not accept the outdoor IR design. *Open architecture choice:* C++ Gazebo sensor/render plugin vs. Python image-degradation node.
- **System identification (`Pre: Declare → Fit → Synthesize`):** Replace placeholder car and sensor parameters with fitted descriptors (`models/*.json`)—dynamic single-track tire/mass/inertia parameters and steering/throttle delay + lag ([`car-dynamics-proposal.md`](estimation/car-dynamics-proposal.md)), RC PWM-to-command calibration, camera extrinsics, and empirically calibrated process/measurement noise covariances.
- **Misconfigured-model anomaly detection & parameter-recovery test:** Deliberately run or replay with a wrong config/URDF (e.g., nominal rover config/URDF against the heavy rover or perturbed camera/car descriptors) and assert two by-products of the pipeline: (1) live `/companion/run_stats` (gate-rejection / residual spikes) and `evader analyze` consistency metrics (NIS/NEES, horizon residuals) flag the statistical anomaly, and (2) starting the pipeline from those incorrect values causes `analyze` / `score` fits and draws to identify the mismatch and produce updated, better-calibrated parameter values.
- **Detector & beacon upgrades:** Finalize LED beacon layout optimization, harden centroid association and PnP under motion blur, steep quad bank angles, and partial drop-outs, and support forward-camera observation when high-speed maneuvers carry the rover toward the edge of the downward bore FOV.
- **Estimator & follow-loop synthesis:** Fuse barometric/range height, validate NEES/NIS consistency across speed sweeps, and derive `viewing_follow` and trail/lead gains from plant models rather than hand-tuned bring-up constants.

## 4. Off-board Evasion & Traversal Autonomy

Close the autonomous rover-driving loop over the quad-mounted radio link once the scenario gymnasium and high-speed estimator are solid. **Off-board** means off the rover. The computer that localizes the rover and plans its moves is the companion on the quad, which commands the rover over a radio link. The rover runs only ArduRover on its flight controller.

- **Dual maneuver & goal hierarchy (`Driven` + `Guided`):** Build tactical behaviors atop both off-board command interfaces introduced in the early slice—**Driven** goals streaming direct steering/throttle trajectories for high-agility evasive arcs, reversals, and corner escapes, and **Guided** goals issuing waypoints/paths for open-interior transit and nominal traversal legs.
- **Overhead scene perception:** Detect and track arena walls/corners, adverse terrain patches, and moving obstacles/adversaries in the map frame from the quad's RGB and IR cameras.
- **Evasion & corner-avoidance planner:** Implement the closed-area evasion tactical state machine (`Acquire` → `OpenTransit` → `EvasiveManeuver` ↔ `CornerEscape`) selecting between Driven evasive maneuvers and Guided transit legs to preserve turning margin against holonomic pursuers.
- **Mapless traversal planner:** Implement nominal path-following with online local detours around discovered terrain and moving obstacles (`Acquire` → `PathFollow` ↔ `Detour`).
- **Coordinated quad vantage control:** Couple quad positioning/altitude setpoints with planner lookahead so both the rover and upcoming hazards/pursuers remain inside camera coverage.

## 5. Next-Gen Simulation, ML Backends & Field Bring-Up

Longer-horizon infrastructure, learned components, and hardware progression. **Bevy + Rapier3D and ML backends are currently on hold** until high-speed tracking, outdoor IR modelling, and ConOps scenarios land.

- **Hardware & field progression:** Staged bring-up on the Raspberry Pi 5 companion (`config:=field`)—bench + SiK radio link → fixed mast → hovering drone → open-area follow → field traversal and evasion with formal link-loss, geofence, and battery failsafes.
- **High-throughput SITL — *On hold* ([`bevy-rapier-sitl-design.md`](simulation/bevy-rapier-sitl-design.md)):** Evaluate replacing Gazebo with Bevy + Rapier3D for faster-than-real-time scenario rollouts and streamlined URDF vehicle/arena assets.
- **Opt-in learned models — *On hold* ([`ml-model-backend-proposal.md`](simulation/ml-model-backend-proposal.md)):** Optional `[ml]` training backend at the `models/<name>.json` artifact boundary for learned dynamics residuals, neural perception, or policy learning exported to lightweight companion runtimes (reconcile `.tflite` vs. ONNX Runtime on Raspberry Pi when reviewed).
  - *Exploratory sub-note:* Distill a compact lockstep transformer surrogate for ArduCopter/ArduRover SITL—and potentially a unified vehicle-and-physics world model behind the SITL interface—for extreme rollout throughput, keeping real ArduPilot SITL as the verification reference.
