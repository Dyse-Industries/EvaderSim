# EvaderSim

![Status: Prototype](https://img.shields.io/badge/status-prototype-orange)
![Layer: 3](https://img.shields.io/badge/layer-3-blue)

A quadcopter (ArduCopter) flies above a 1/8 scale RC rover (ArduRover) and tracks an infrared beacon on the rover's roof. The rover has **no GPS**: its position and heading come from the drone's camera. This repository holds the simulation, the companion computer software that runs on the drone, the `evader-py` algorithms, and the host analysis tools. Evasion is **off-board**: the planning computer is the companion on the quad, which drives the rover over a radio link. The rover carries no companion computer.

![sim](image.png)

## Quick links

| Document | Covers |
| :--- | :--- |
| [`documentation/quickstart.md`](documentation/quickstart.md) | Build containers, run the sim, drive the rover, open Foxglove, and run smoke/track tests |
| [`documentation/roadmap.md`](documentation/roadmap.md) | High-level project roadmap: ConOps scenario gymnasium, operator training UI, fitting, and autonomy |
| [`evadersim-py/README.md`](evadersim-py/README.md) | The simulation stack, Docker Compose orchestration, runner contract, and goal-server ownership |
| [`ros/ARCHITECTURE.md`](ros/ARCHITECTURE.md) | Companion nodes, interfaces, and open items |
| [`analysis/README.md`](analysis/README.md) | Notebooks that step each model |
| [`documentation/README.md`](documentation/README.md) | Quickstart, roadmap, compose, and conops |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) | Editor devcontainer setup, Python/C++ style rules, and pre-commit |

## Repository layout

| Path | Contents |
| :--- | :--- |
| `evadersim-py/` | Simulation harness & Docker/Compose orchestration (`evadersim` CLI, `evader:gazebo` Dockerfile, SITL runner, worlds/params). See [`evadersim-py/README.md`](evadersim-py/README.md). |
| `sim/` | Runtime output only, git-ignored: `sim/runs/` and `sim/replays/`. No source lives here. |
| `ros/` | Companion ROS 2 workspace: beacon detector, rover estimator, quad controller, goal server, and operator console. See [`ros/README.md`](ros/README.md) and [`ros/ARCHITECTURE.md`](ros/ARCHITECTURE.md). |
| `evader-py/` | Pure-Python algorithms the ROS nodes import, plus host replay and verification CLI. See [`evader-py/README.md`](evader-py/README.md). |
| `analysis/` | Interactive GNC/algorithm notebooks. See [`analysis/README.md`](analysis/README.md). |
| `documentation/` | Quickstart, roadmap, compose, and conops. See [`documentation/README.md`](documentation/README.md). |

## About the system

The quad's downward IR camera sees a 4-LED infrared beacon on the rover's roof, and the companion turns each frame into the rover's position and heading in the map frame. The same companion image runs on the drone's Raspberry Pi 5; the sim and the field differ only by `config:=sim` or `config:=field`.

- **The companion flies the quad** through the goal server and hosts the operator console. The console drives the rover. **Rover sticks** go through the quad-mounted RC radio (sim remaps that to SITL UDP so the rover still hears a receiver).
- **The rover estimate** is the filter mean on `/ugv/odom`: predict on the rover's RC command, then a pixel update from the beacon centroids. Height on `/ugv/track_status` comes from the beacon range alone.
- **The algorithms** live in `evader-py` and the nodes import them, so the sim and the field run the same code.

## Development approach

Model derivations are the notebooks under [`analysis/notebooks/`](analysis/README.md). How the companion and the sim are wired is in [`ros/ARCHITECTURE.md`](ros/ARCHITECTURE.md) and [`evadersim-py/README.md`](evadersim-py/README.md). Simulation verifies a design against its requirements before field testing; it does not by itself demonstrate the system. Hardware testing follows the architecture roadmap: bench, fixed mast, hovering drone, then follow-me.

## Safety

Two vehicles operate together. Every test needs a pilot who can take manual control of the drone, a separate manual control of the rover, and a check of the local drone regulations for the test site. The operational concepts are [`documentation/conops/traversal.md`](documentation/conops/traversal.md) and [`documentation/conops/closed-area-evasion.md`](documentation/conops/closed-area-evasion.md). Field failsafes are not specified yet.

![sim](flower-power.png)
