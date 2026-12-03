# EvaderSim

![Status: Prototype](https://img.shields.io/badge/status-prototype-orange)
![Layer: 3](https://img.shields.io/badge/layer-3-blue)

A cooperative air-to-ground robotics prototype. A Pixhawk quadcopter (ArduCopter) flies above a 1/8 scale off-road RC car (ArduRover), tracks an infrared beacon on the car's roof, and steers the car over MAVLink. The car carries **no GPS**. Its position and heading come entirely from the drone's overhead view.

![sim](image.png)

## System at a glance

```mermaid
flowchart LR
    GCS["Ground Control Station<br/>Mission Planner / QGC / custom UI"]
    subgraph UAV["UAV (ArduCopter)"]
        CAM["USB cameras<br/>bore IR (global shutter, 850 nm)<br/>bore RGB (H.264)<br/>forward RGB (later)"]
        PI["Raspberry Pi 5<br/>IR detection + PnP pose<br/>baro + PnP height fusion<br/>Pure Pursuit guidance<br/>mavlink-router"]
        FC1["Pixhawk<br/>GPS, compass, IMU, baro"]
        CAM --> PI
        FC1 <--> PI
    end
    subgraph UGV["UGV, 1/8 off-road car (ArduRover)"]
        LED["Asymmetric IR beacon<br/>4-5 LEDs, 850 nm"]
        FC2["Pixhawk<br/>no GPS, compass off"]
        ACT["Steering servo + brushless ESC"]
        RC["Manual RC receiver<br/>(safety override)"]
        FC2 --> ACT
        RC --> FC2
    end
    GCS <-->|"5.8 GHz Wi-Fi<br/>MAVLink + video"| PI
    PI <-->|"915 MHz SiK or ESP-NOW<br/>MAVLink v2"| FC2
    LED -. "seen by bore IR camera" .-> CAM
```

Key design choices (see the architecture proposal for detail and rationale):

- **No rangefinder.** Height is fused from the drone's barometer and the range measured from the beacon's known LED layout (solvePnP).
- **Low-cost USB cameras on a Raspberry Pi 5.** The tracking camera is a global-shutter mono OV9281 with an 850 nm bandpass filter. The operator video camera outputs H.264 itself because the Pi 5 has no hardware video encoder.
- **Heading from vision, not magnetometer.** The car's compass is disabled because it sits next to the brushless motor.
- **Two guidance options.** Option A sends yaw-rate and throttle targets (`SET_ATTITUDE_TARGET`). Option B feeds the car's EKF with `VISION_POSITION_ESTIMATE` so ArduRover's own waypoint navigation can run.

## Mission scenarios

| # | Scenario | Summary |
| :- | :--- | :--- |
| 1 | Preprogrammed waypoint traversal | Drone guides the car along an uploaded course. |
| 2 | Click-to-navigate | Operator draws a path on the drone's live video. |
| 3 | Follow-me overwatch | Drone moves to keep the car in frame over long routes. |
| 4 | Obstacle avoidance and re-routing | Drone spots hazards and plans a detour (future). |

Full definitions, operational modes and failsafes are in the ConOps.

## Documentation

| Document | Purpose |
| :--- | :--- |
| [`documentation/ConOps.md`](documentation/ConOps.md) | Concept of operations: purpose, system elements, modes, scenarios, failsafes |
| [`documentation/system_architecture_proposal.md`](documentation/system_architecture_proposal.md) | Hardware, communications, vision math, ArduRover control strategy, phased roadmap |
| [`documentation/multi_vehicle_gazebo_ardupilot_sitl_guide.md`](documentation/multi_vehicle_gazebo_ardupilot_sitl_guide.md) | Two-vehicle ArduPilot SITL + Gazebo setup and the simulation test matrix |

The ConOps is the operational concept for this product. Per-topic research and design documents go under `documentation/<project>/`, with research in `documentation/<project>/research/`.

## Development approach

Each topic moves through research, then design, then implementation, with review between steps. Simulation verifies a design against its requirements before field testing; it does not by itself demonstrate the system. Hardware testing follows the architecture roadmap: bench, fixed mast, hovering drone, then follow-me.

## Getting started

Start in simulation: `sim/README.md` runs everything in Docker. The SITL guide is the original plan (toolchain, both vehicles, no-GPS rover parameters, tests SIM-1 to SIM-4); where it differs from `sim/`, `sim/` is current.

## Current status and open items

- The simulation (Docker Compose, Gazebo Harmonic, ArduCopter and ArduRover SITL) is in `sim/`; the companion it tests is the ROS workspace in `ros/`; see `sim/README.md`.
- Simulation runs (`sim/run_set.sh`): a smoke check, find the parked car and track the moving car, all with the ROS companion; plus the training sim (`training` profile). GUIDED is accepted only while disarmed.
- File logging is off in SITL: this ArduPilot build raises SIGFPE in the file logger (open).
- The ConOps and the SITL guide still describe a LiDAR / altimeter. Bring them in line with the architecture, which has removed it.
- Camera parts, lens field of view and operating altitude need to be fixed together, along with a top-speed requirement.
- The documents disagree on altitude band, guidance update rate and LED wavelength (850 vs 940 nm).
- The evasive behaviour is not yet defined in any document.

## Safety

Two vehicles operate together. Every test needs a pilot who can take manual control of the drone, a separate manual RC override for the car, and a check of the local drone regulations for the test site. Failsafe behaviour is specified in the ConOps and must be verified in simulation before field use.
