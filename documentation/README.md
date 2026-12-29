# Documentation

Start the sim first: [`quickstart.md`](quickstart.md). Model derivations are the notebooks in [`../analysis/README.md`](../analysis/README.md).

| Page | Covers |
| :--- | :--- |
| [`quickstart.md`](quickstart.md) | Docker build, browser driving session, Foxglove, and smoke/track tests |
| [`roadmap.md`](roadmap.md) | High-level project priorities: ConOps scenario gymnasium, operator training UI, fitting, and autonomy |
| [`compose.md`](compose.md) | Docker Compose files, profiles, services, images, ports and raw commands |
| [`conops/`](conops/README.md) | Field operational concepts |

How the stack is wired:

- [`../evadersim-py/README.md`](../evadersim-py/README.md) — compose stack, orchestrator, runner, and goal-server ownership
- [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md) — companion nodes, interfaces, and open items
- [`../evader-py/README.md`](../evader-py/README.md) — algorithms the nodes import, and the `evader` command
- [`../CONTRIBUTING.md`](../CONTRIBUTING.md) — editor devcontainer and style rules
