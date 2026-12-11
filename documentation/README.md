# Documentation

Start the sim first: [`quickstart.md`](quickstart.md). How each model extracts bag data, replays flight code, and fits parameters is [`model-learning.md`](model-learning.md).

## Overview

| Page | Covers |
| :--- | :--- |
| [`quickstart.md`](quickstart.md) | Docker build, browser driving session, rqt, and smoke/track tests |
| [`roadmap.md`](roadmap.md) | High-level project priorities: ConOps scenario gymnasium, operator training UI, fitting, and autonomy |
| [`system.md`](system.md) | The stack that runs and component boundaries |
| [`model-learning.md`](model-learning.md) | Model-by-model bag analysis, replay, automated fitting, and host runner |
| [`compose.md`](compose.md) | Docker Compose files, profiles, services, images, ports and raw commands |

## Design & research

| Folder | Covers |
| :--- | :--- |
| [`sensors/`](sensors/README.md) | IR camera + LED beacon model, quad IMU/compass pose sensors, and camera attitude dynamics |
| [`estimation/`](estimation/README.md) | Car model, filter, measurement, and model verification harness |
| [`guidance/`](guidance/README.md) | Quad goal-server state machine, guaranteed-land shutdown, and off-board control proposals |
| [`perception/`](perception/README.md) | Beacon detector, camera localization sizing, and LED layout study |
| [`simulation/`](simulation/README.md) | Quad plant, operator RC, FPV, and Bevy + Rapier3D SITL proposal |
| [`adr/`](adr/0001-bevy-rapier-sitl-simulator.md) | Architecture Decision Records |
| [`conops/`](conops/README.md) | Field operational concepts |

## Code & operations

- [`../sim/README.md`](../sim/README.md) — evadersim CLI and test procedures
- [`../ros/README.md`](../ros/README.md) & [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md) — Companion ROS 2 workspace, nodes, interfaces, and open items
- [`../evader-py/README.md`](../evader-py/README.md) — Pure-Python algorithms, module map, and host verification CLI
- [`../analysis/README.md`](../analysis/README.md) — Interactive GNC and algorithm notebooks
- [`../CONTRIBUTING.md`](../CONTRIBUTING.md) — Editor devcontainer and style rules
