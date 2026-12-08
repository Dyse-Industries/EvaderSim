# Bevy + Rapier3D SITL Simulator (`bevy-rapier-sitl`)

![Date Badge](https://img.shields.io/badge/Date-Dec_7,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@mitchelldscott-blueviolet)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

---

### 1. Introduction

This document specifies the initial design for replacing Gazebo Harmonic (`gz`, `ardupilot_gazebo`, `ros_gz_bridge`, and `gz.transport13` helpers) in `sim/compose.yaml` with a Rust Bevy + `bevy_rapier3d` simulator using Dyse Robotics URDF models (see [ADR-0001](../adr/0001-bevy-rapier-sitl-simulator.md)).

Primary usage scenarios:

- **Interactive SITL session (`evadersim sim`)**: Operator flies/drives the quad and rover via the companion UI with live bore IR/RGB feeds, overview camera (or embedded Bevy WASM view), and pause/play/step controls. Failure is broken MAVLink/FDM lock, missing camera feeds, or unplayable RTF.
- **Automated smoke and track tests (`evadersim validate smoke|track`)**: Fresh headless stack runs `evadersim_py.smoke_track_runner`, records `truth_<STAMP>.jsonl` and companion bags, and enforces `MIN_EXPECTED_RTF`. Failure is timeout, missing truth/clock/image topics, or RTF below floor.
- **URDF visual and physical fidelity**: Dyse Robotics rover and quad URDFs load with full PBR textures, meshes, colliders, inertials, and joints, while the 4-LED IR beacon remains detectable by `beacon_detector`.

---

### 2. Requirements

#### 2.1 Functional Requirements

- **FR-1 - ArduPilot JSON FDM link**: Serve ArduPilot's `--model JSON` UDP protocol on port `9002` (Copter) and port `9012` (Rover), receiving 16-channel PWM servo packets and returning IMU, attitude, velocity, and position state in NED/FRD.
- **FR-2 - Vehicle rigid-body and actuator dynamics**: Simulate quadrotor 4-rotor thrust/torque/drag dynamics and 1/8-scale Ackermann rover steering (`ch 0`) and rear-wheel drive (`ch 2`) in Rapier3D.
- **FR-3 - Dyse Robotics URDF loading**: Load URDF models with visual meshes (`.dae`, `.stl`, `.glb`/`.gltf`, `.obj`), PBR materials and UV textures, plus Rapier colliders, inertial properties, and joints.
- **FR-4 - Offscreen sensor cameras and ROS 2 bridge**: Publish `/clock`, `/uav/bore_ir/image_raw` (`1280x800` `L8`, `30 Hz`, `60°` HFOV, Gaussian noise `stddev=0.007`), `/uav/bore_ir/camera_info`, `/uav/bore_rgb/image_raw` (`640x360` `R8G8B8`, `30 Hz`), and `/sim/overview/image_raw` (`1280x800` `R8G8B8`, `5–20 Hz`) on `ROS_DOMAIN_ID=11`.
- **FR-5 - Ground-truth logging and world controls**: Write local-NED `truth_<STAMP>.jsonl` at `50 Hz` (`rover` and `iris` poses) and accept UDP `8091` JSON commands (`{"command": "pause|play|step"}`).
- **FR-6 - Startup placement and readiness**: Accept `ROVER_NORTH`, `ROVER_EAST`, `ROVER_HEADING`, and world selection at startup, and bind UDP `9002` and `9012` before SITL containers connect.

#### 2.2 Non-Functional Requirements

- **NFR-1 - Real-time factor**: Sustain RTF `>= 0.8` in headless Docker during `track` runs with bore IR and bore RGB cameras active.
- **NFR-2 - Physics determinism**: Run Rapier3D on a fixed `1000 Hz` (`1 ms`) step matching the current `air_ground.sdf` / `offroad_drive.sdf` physics configuration.

#### 2.3 Constraints

- **C-1 - Unchanged companion and SITL boundary**: The companion container (`evader-companion:dev`), ArduPilot SITL binaries (`arducopter`, `ardurover`), car RC UDP `5511` path, and `analysis` container must require no interface changes.
- **C-2 - Simulation integrity**: Ground truth is written outside the companion container's mounted paths; the companion receives only `/clock` and camera topics.
- **C-3 - Shared URDF pipeline**: Reuse and extend the `dyse-robotics/dyse-bevy` URDF/mesh loader port in `research/viewer/src/urdf/`.

---

### 3. Technical Overview

The Bevy + Rapier3D binary replaces the `gz`, `rover-spawn`, `clock-bridge`, `truth`, `gz-controls`, and `simcam` services in `sim/compose.yaml`. ArduPilot SITL (`copter`, `rover`), `companion`, `estimate-recorder`, `test`, and `analysis` stay intact.

```mermaid
flowchart LR
    subgraph BEVY["Bevy + Rapier3D Simulator"]
        URDF["URDF + PBR Loader (dyse-bevy)"]
        PHY["Rapier3D 1 kHz Physics + Actuators"]
        FDM["ArduPilot JSON UDP (9002 / 9012)"]
        CAM["Offscreen Cameras + RenderLayers"]
        CTL["UDP 8091 Controls + Truth JSONL"]
    end
    CP["copter SITL (5760)"]
    RV["rover SITL (5770)"]
    ROS["ROS 2 Bridge (/clock, cameras)"]
    COMP["companion container"]

    URDF --> PHY
    PHY <--> FDM
    FDM <--> CP
    FDM <--> RV
    PHY --> CAM --> ROS --> COMP
    PHY --> CTL
```

---

### 4. Architecture

#### 4.1 Physics & ArduPilot JSON FDM Link

Serves: [FR-1, FR-2, NFR-2]

- **Physics schedule**: `bevy_rapier3d` fixed step at `1 ms` (`1000 Hz`) with `lock_step = 0` semantics (wall-clock paced unless paused/stepped via UDP `8091`).
- **Coordinate frames**: Bevy uses Y-up right-handed coordinates (`+X` right, `+Y` up, `+Z` back); convert explicitly between Bevy world, ENU (`+X` east, `+Y` north, `+Z` up), NED (`+X` north, `+Y` east, `+Z` down), and body FRD (`+X` forward, `+Y` right, `+Z` down) for FDM packets and `truth.jsonl`.
- **FDM UDP servers**: Two non-blocking UDP sockets (`127.0.0.1:9002` for Copter, `127.0.0.1:9012` for Rover). Each tick drains incoming 16-channel PWM packets and replies with JSON `timestamp`, `imu` (`gyro`, `accel_body` from rigid-body state minus gravity), `position`, `attitude`, and `velocity`.
- **Quadrotor model**: Replaces `iris_with_ardupilot/model.sdf` (`LiftDrag` + `ApplyJointForce`). Maps PWM channels `0..3` (`1100..1900 µs`, `CW`/`CCW` spin) to rotor angular velocity, thrust along body `+Z` (ENU) / `+Y` (Bevy), reaction yaw torque, and quadratic body drag.
- **Rover model**: Replaces `evadersim_rover/model.sdf`. Maps `ch 0` to front-left/front-right steering revolute joints (`[-0.6, 0.6]` rad, position PD) and `ch 2` to rear-left/rear-right wheel revolute joints (velocity PI), with ground friction `mu = 1.0`.

#### 4.2 Dyse Robotics URDF, PBR Materials & Worlds

Serves: [FR-3, C-3]

- **Shared crate**: Extract `research/viewer/src/urdf/` and `research/viewer/src/loaders/` into a shared workspace crate for the live simulator.
- **Physics spawning**: Extend `spawn.rs` to instantiate Rapier `RigidBody`, `Collider` (box, cylinder, sphere, convex/trimesh from `<collision>`), `ColliderMassProperties` (from `<inertial>`), and `ImpulseJoint` / `MultibodyJoint` (from `<joint>`).
- **Rich visuals**: Support UV-mapped textures (`.png`/`.jpg`), PBR `StandardMaterial` properties, and `.dae`/`.gltf`/`.glb`/`.stl` meshes referenced by the Dyse Robotics URDFs.
- **Vehicles & beacon**:
  - Quad URDF preserves `downcam` mount at `(0, 0, -0.05)` pitched `+90°` and `borecam_rgb` at `(0, 0.03, -0.05)`.
  - Rover URDF mounts the 4-LED roof beacon `0.25 m` above ground (`0.035 m` radius emissive disks matching `SIM_LED_LAYOUT_BODY` in `evader-py/evader_py/scenes.py`).
- **Worlds**: Replace `air_ground.sdf` (flat ground + dark 1 m / 5 m grid) and `offroad_drive.sdf` (grass plane, 3 mud patches, oak/pine trees) with Bevy scene definitions and static Rapier colliders.

#### 4.3 Offscreen Cameras & ROS 2 Transport

Serves: [FR-4, C-1]

- **Render-to-texture cameras**: Attach Bevy `Camera3d` entities rendering to `Image` targets with GPU readback at their configured rates (`30 Hz` bore IR/RGB, `5–20 Hz` overview).
- **IR band isolation**: Assign the 4-LED emissive beacon and dark ground to an IR `RenderLayers` mask so `/uav/bore_ir/image_raw` renders clean bandpass-filtered imagery (plus `stddev = 0.007` Gaussian noise) while `/uav/bore_rgb/image_raw` and `/sim/overview/image_raw` render full PBR lighting and textures.
- **ROS 2 publishing**: Publish `/clock`, `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`, `/uav/bore_rgb/image_raw`, and `/sim/overview/image_raw` onto `ROS_DOMAIN_ID=11` (UDPv4 Fast DDS) either directly via a Rust ROS 2 client (`r2r`/`rclrs`) or via a local socket to a thin Python ROS 2 publisher container.

#### 4.4 Sim Helpers, Scripts & Compose Orchestration

Serves: [FR-5, FR-6, C-1, C-2]

- **Truth logger**: Replace `evadersim_py/truth_logger.py` (`truth` service) with in-process `50 Hz` local-NED JSONL writer (`truth_<STAMP>.jsonl` + `truth.jsonl` symlink).
- **World controls**: Replace `evadersim_py/gz_controls.py` (`gz-controls` service) with an in-process UDP `8091` listener toggling Bevy physics pause/play/step (`evader_operator/gz_client.py` stays unchanged).
- **Follow camera**: Replace `evadersim_py/gz_follow_camera.py` (`simcam` service) with a Bevy camera-tracking system (or drop `/sim/overview/image_raw` if the operator UI embeds the Bevy WASM viewport).
- **Startup & readiness**: Remove `rover-spawn` (`gz_rover_spawn.py`, `rover_spawn.sh`). Update `gz_ready.sh` and `sitl_world_boot.py` / `rover_model_spawner.py` to check UDP `9002` and `9012` without `gz topic -l` or `gz service`.
- **Docker**: Replace `gazebo` and `bridge` targets in `sim/docker/Dockerfile` with a Bevy simulator image (with Vulkan/EGL `lavapipe`/`llvmpipe` fallback for headless containers) and remove `gz-harmonic` from `harness`.

#### 4.5 Dependencies

| Crate | Features | Justification |
|:------|:---------|:--------------|
| `bevy` | `0.14.x` (matching `research/viewer`) | Renderer, ECS, asset pipeline, offscreen cameras, `RenderLayers` |
| `bevy_rapier3d` | `simd-stable` | Fixed-step 3D rigid-body and articulated joint physics |
| `urdf-rs` | default | URDF XML parsing (already in `research/viewer`) |
| `roxmltree` / `stl_io` | default | Collada/STL mesh loading (already in `research/viewer`) |
| `serde` / `serde_json` | `derive` | ArduPilot JSON FDM packets, UDP `8091` control, `truth.jsonl` |

---

### 5. Alternatives

| Alternative | Rejected Because |
|:------------|:-----------------|
| Retain Gazebo Harmonic + `ardupilot_gazebo` | Low software-rendered RTF, dual SDF/URDF asset maintenance, root-only `gz.transport13` coupling (see [ADR-0001](../adr/0001-bevy-rapier-sitl-simulator.md)). |
| `avian3d` instead of `bevy_rapier3d` | User requested Bevy + Rapier; Rapier has mature multibody/revolute joint support for Ackermann steering and wheels. |
| Spawn separate Python ROS 2 bridge vs. in-process `r2r`/`rclrs` | Open choice (see §8); thin local-socket Python publisher avoids linking ROS 2 C libraries into the Rust build at the cost of one small container. |

---

### 6. Verification & Validation

#### 6.1 Verification

| Condition | Requirement | Method | Target | Criterion |
|:----------|:------------|:-------|:-------|:----------|
| VC-1.1 | FR-1, FR-6 | test | `evadersim validate smoke` | Both SITLs connect on `9002`/`9012`, enter `GUIDED`, arm, and disarm cleanly. |
| VC-2.1 | FR-2, FR-4, FR-5, NFR-1 | test | `evadersim validate track` | `FollowCar` locks onto the 4-LED beacon, tracks the driven rover, writes `truth.jsonl`, and meets `MIN_EXPECTED_RTF=0.8`. |
| VC-3.1 | FR-3 | inspection | `urdf` loader tests | Dyse Robotics rover and quad URDFs load with textures, meshes, colliders, and joints without error. |
| VC-4.1 | C-1, C-2 | review | `sim/compose.yaml` | Companion container mounts and topics are unchanged; no ground truth is exposed to the companion. |

#### 6.2 Limits

- Does not validate aerodynamic fidelity beyond parity with the current `iris_with_ardupilot` hover/tracking envelope; parameter provenance for Dyse Robotics URDF inertials and tire friction must be recorded separately.

---

### 7. Performance & Resource Considerations

- Physics runs at `1000 Hz` on CPU via `bevy_rapier3d`; camera rendering runs at `30 Hz` (bore IR/RGB) and `5–20 Hz` (overview) on separate render schedules to avoid blocking the `1 ms` FDM loop.
- Headless Docker containers without GPU passthrough use Mesa `lavapipe` (Vulkan software rasterizer); GPU passthrough is optional for higher RTF.

---

### 8. Risks & Open Questions

1. **ROS 2 bridge transport (§4.3)**: Decide between in-process Rust ROS 2 (`r2r`/`rclrs`) vs. a thin local-socket Python ROS 2 publisher container.
2. **Overview feed vs. embedded Bevy WASM (§4.3, §4.4)**: Decide whether `evader_operator` continues consuming `/sim/overview/image_raw` (MJPEG) or embeds the Bevy WASM viewport streaming live poses.
3. **Headless Vulkan in Docker (§4.4, §7)**: Verify `bevy` `0.14` headless offscreen readback performance under `lavapipe` inside Ubuntu 24.04 Docker on macOS/Linux hosts.
4. **Quadrotor & rover parameter calibration (§4.1)**: Confirm thrust/torque constants and Ackermann steering/wheel gains against `analysis/notebooks/quad.ipynb` and `car.ipynb`.

---

### 9. Development Plan

| Phase | Delivers | Requirements | Status |
|:------|:---------|:-------------|:-------|
| 1. Shared URDF + Rapier crate | Extract `research/viewer/src/urdf/` into shared crate; add Rapier colliders, inertials, joints, and PBR texture support | FR-3, C-3 | Planned |
| 2. Physics + ArduPilot JSON FDM | 1 kHz Rapier world, UDP `9002`/`9012` FDM servers, quadrotor & Ackermann rover dynamics, `truth.jsonl`, UDP `8091` controls | FR-1, FR-2, FR-5, FR-6, NFR-2 | Planned |
| 3. Offscreen cameras + ROS 2 bridge | `RenderLayers` IR/RGB cameras, Gaussian noise, `/clock` and image topic publishing | FR-4, C-1, C-2 | Planned |
| 4. Compose & Docker cutover | Replace `gz`/`bridge`/`rover-spawn`/`truth`/`gz-controls`/`simcam` in `sim/compose.yaml`, update readiness scripts, pass `smoke` and `track` | NFR-1, C-1 | Planned |

---

### 10. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 1.0 | Dec 7, 2026 | @mitchelldscott | Initial design document for replacing Gazebo with Bevy + Rapier3D. |
