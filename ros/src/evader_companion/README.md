# evader_companion

Companion assembly: launch, sim/field config, and the rqt perspective. No algorithm.

| Path | What it is |
| :--- | :--- |
| `launch/companion.launch.py` | Starts mavlink-router, both mavros instances, the camera mount, field nodes (respawn on crash), and companion health. Argument `config:=sim` or `config:=field`. |
| `launch/rqt.launch.py` | Opens the saved rqt layout (`perspectives/evadersim.perspective`). Needs a display. |
| `config/sim.yaml`, `config/field.yaml` | Parameters every node takes. Sim sets `use_sim_time`. |
| `config/mavros/` | Plugin lists for `/uav/mavros` and `/ugv/mavros` |
| `config/mavlink-router/` | Upstreams. Sim is SITL TCP. Field is the Pi UART; the car link is not filled in. |
| `config/mounts/sim.yaml` | Static camera mounts. Field mounts are not in the tree; the launch fails without the file for the config you asked for. |
| `perspectives/evadersim.perspective` | Saved rqt window layout (console, cameras, plots). |

```bash
ros2 launch evader_companion companion.launch.py config:=sim
ros2 launch evader_companion rqt.launch.py
```

Node behavior is [`documentation/companion.md`](../../../documentation/companion.md). Image build is [`../../README.md`](../../README.md).
