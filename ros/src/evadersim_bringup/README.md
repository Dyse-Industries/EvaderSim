# evadersim_bringup

Launch and config. No algorithm.

| Path | What it is |
| :--- | :--- |
| `launch/companion.launch.py` | Starts mavlink-router, both mavros instances, the camera mount, and the four nodes. Argument `config:=sim` or `config:=field`. |
| `config/sim.yaml`, `config/field.yaml` | Parameters every node takes. Sim sets `use_sim_time`. |
| `config/mavros/` | Plugin lists for `/uav/mavros` and `/ugv/mavros` |
| `config/mavlink-router/` | Upstreams. Sim is SITL TCP. Field is the Pi UART; the car link is not filled in. |
| `config/mounts/sim.yaml` | Static camera mounts. Field mounts are not in the tree; the launch fails without the file for the config you asked for. |

```bash
ros2 launch evadersim_bringup companion.launch.py config:=sim
```

Node behavior is [`documentation/companion.md`](../../../documentation/companion.md). Image build is [`../../README.md`](../../README.md).
