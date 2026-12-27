# evader_companion

Companion assembly: launch, sim/field config, and the Foxglove layout. No algorithm.

| Path | What it is |
| :--- | :--- |
| `launch/companion.launch.py` | Live sim and field: mavlink-router, both mavros instances, robot_state_publisher, `evasion_sw` (detector, estimator, goal servers, health), and the bag recorder. `config:=sim` or `config:=field`; field also needs `quad_model:=<name>`, whose URDF has the camera mounts. |
| `launch/play.launch.py` | Plays one MCAP with `/clock` into the live detector and estimator. |
| `config/companion.yaml` | Parameters every node takes. A sim launch sets `use_sim_time`. A field launch leaves the system clock. |
| `config/mavros/` | Plugin lists for `/uav/mavros` and `/ugv/mavros` |
| `config/mavlink-router/` | Upstreams. Sim is SITL TCP, added by the launch from `mavlink_host`. Field is the Pi UART; the rover link is not filled in. |
| `foxglove/evadersim.json` | Saved Foxglove desktop layout ([`foxglove/README.md`](foxglove/README.md)). |

```bash
ros2 launch evader_companion companion.launch.py config:=sim
```

## Bag replay

`play.launch.py` starts no mavlink router, no mavros, and no operator bridge. Every node uses the bag's clock.

    ros2 launch evader_companion play.launch.py bag:=<mcap> \
      nodes:=beacon_detector,ugv_estimator \
      params:=overlay.yaml

The default `nodes` are `beacon_detector` and `ugv_estimator`. A node left out is supplied by the bag. Playback omits the topics that the live nodes publish. `params` is a YAML overlay on each live node. `rover_model` selects the `/ugv/description` robot; the bag's `/parameter_events`, `/ugv/robot_description` and `/ugv/description/models` stay out.

`beacon_detector` starts unconfigured. The goal servers call MAVROS services a bag does not carry, so they stay out of the default `play.launch.py` set; recorded UAV and UGV commands play back from the bag. The launch sets `autostart`, so `beacon_detector` activates itself when the LED layout arrives from `/ugv/description`.

The launch plays the bag and does not record. Nodes do not see truth.

Node behavior is [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md). Image build is [`../../README.md`](../../README.md).
