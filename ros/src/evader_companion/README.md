# evader_companion

Companion assembly: launch, sim/field config, and the rqt perspective. No algorithm.

| Path | What it is |
| :--- | :--- |
| `launch/companion.launch.py` | Starts mavlink-router, both mavros instances, the camera mount, field nodes (respawn on crash), and companion health. Argument `config:=sim` or `config:=field`. |
| `launch/rqt.launch.py` | Opens the saved rqt layout (`perspectives/evadersim.perspective`). Needs a display. |
| `launch/play.launch.py` | Plays one MCAP with `/clock` and starts the named companion nodes. `replace:=slot:package/executable` swaps one node; the slot keeps its remaps and parameter files. |
| `config/companion.yaml` | Parameters every node takes. A sim launch sets `use_sim_time`. A field launch leaves the system clock. |
| `config/mavros/` | Plugin lists for `/uav/mavros` and `/ugv/mavros` |
| `config/mavlink-router/` | Upstreams. Sim is SITL TCP. Field is the Pi UART; the rover link is not filled in. |
| `config/mounts/sim.yaml` | Static camera mounts. Field mounts are not in the tree; the launch fails without the file for the config you asked for. |
| `perspectives/evadersim.perspective` | Saved rqt window layout (console, cameras, plots). |

```bash
ros2 launch evader_companion companion.launch.py config:=sim
ros2 launch evader_companion rqt.launch.py
```

## Bag replay

`play.launch.py` uses the node builders in `companion.launch.py`. It starts no mavlink router, no mavros, and no operator bridge. `config:=sim` keeps `use_sim_time`.

    ros2 launch evader_companion play.launch.py bag:=<mcap> \
      nodes:=beacon_detector,ugv_estimator \
      replace:=ugv_estimator:my_pkg/my_estimator \
      params:=overlay.yaml

The default `nodes` are `beacon_detector` and `ugv_estimator`. A slot left out is supplied by the bag. Playback omits topics the live nodes publish, including their TF, so the substitute is the only publisher and must use that slot's topic names. `params` is a YAML overlay on each live node. `rover_model` selects the `/ugv/description` robot and `quad_model` passes through, as in `companion.launch.py`; the bag's `/parameter_events` and `/ugv/robot_description` stay out. A mounted edit of the same executable needs no `replace`.

`beacon_detector` starts unconfigured. The goal servers call MAVROS services a bag does not carry, so they stay out of the default `play.launch.py` set; recorded UAV and UGV commands play back from the bag. The launch configures and activates `beacon_detector`.

The launch plays the bag and does not record. Nodes do not see truth.

Node behavior is [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md). Image build is [`../../README.md`](../../README.md).
