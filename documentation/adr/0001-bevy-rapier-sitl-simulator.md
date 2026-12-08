# ADR-0001: Replace Gazebo with Bevy + Rapier3D for SITL simulation

![Date Badge](https://img.shields.io/badge/Date-Dec_7,_2026-blue)
![Status Badge](https://img.shields.io/badge/Status-Proposed-orange)
![Author Badge](https://img.shields.io/badge/Author-@mitchelldscott-blueviolet)

---

## Context

The SITL stack in `sim/compose.yaml` currently runs Gazebo Harmonic (`gz`), `ardupilot_gazebo`, `ros_gz_bridge`, and four Python/shell Gazebo helper services (`rover-spawn`, `truth`, `gz-controls`, `simcam`). Software rendering of Ogre2 cameras (`downcam`, `borecam_rgb`, `simcam`) inside Docker limits real-time factor (RTF), requires a heavy `gz-harmonic` + `ardupilot_gazebo` image, and couples host helpers to root-only `gz.transport13` partitions.

A local Bevy experiment under `research/viewer/` (untracked) ports `dyse-robotics/dyse-bevy` URDF loading (`UrdfLoader`, `StlPlugin`, `ColladaPlugin`). Bevy provides higher rendering efficiency, stronger PBR/material support, and a Rust renderer for the live simulator.

Should EvaderSim replace Gazebo Harmonic with a Bevy + Rapier3D simulator that loads Dyse Robotics URDF models while keeping the existing ArduPilot SITL (`--model JSON`) and ROS 2 companion boundaries intact?

---

## Decision

Replace Gazebo Harmonic, `ardupilot_gazebo`, `ros_gz_bridge`, and the `gz.transport13` helper services with a native Rust Bevy + `bevy_rapier3d` simulator. The simulator preserves the existing external interfaces—ArduPilot JSON FDM over UDP (`9002` Copter, `9012` Rover), ROS 2 `/clock` and camera topics, UDP `8091` world controls, and local-NED `truth.jsonl` output—so the companion container, ArduPilot SITL binaries, and analysis pipeline remain unchanged.

---

## Consequences

- Good: Single Rust rendering and URDF pipeline for the live SITL simulator, starting from the local loader port in `research/viewer/`.
- Good: Native PBR material, texture, and mesh support for Dyse Robotics URDF models, plus Bevy `RenderLayers` to isolate the 850 nm IR beacon view from full-color RGB/overview views.
- Good: Eliminates `gz-harmonic`, `ardupilot_gazebo`, `ros_gz_bridge`, root-only `gz.transport13` workarounds, and separate `rover-spawn`, `gz-controls`, `simcam`, and `truth` containers.
- Bad: EvaderSim must implement and maintain the ArduPilot JSON FDM UDP bridge, quadrotor rotor/drag dynamics, Ackermann steering/wheel actuation, and headless offscreen camera-to-ROS-2 publishing in Rust.
- Bad: Headless Docker execution still requires a Vulkan/EGL software rasterizer (`lavapipe`/`llvmpipe`) or GPU passthrough for offscreen Bevy camera readback.
- Follow-up: Complete and approve [`bevy-rapier-sitl-design.md`](../simulation/bevy-rapier-sitl-design.md) before modifying `sim/compose.yaml` or `sim/docker/Dockerfile`.

---

## Rejected Options

- Keep Gazebo Harmonic and only use Bevy for replay: Retains dual asset pipelines (SDF + Ogre2 materials vs. URDF + Bevy PBR), slow software rendering, and `gz.transport13` orchestration complexity.
- Replace ArduPilot SITL with an in-process Rust flight controller: Breaks parity with field hardware (`ArduCopter`/`ArduRover` MAVLink and parameter behavior).
