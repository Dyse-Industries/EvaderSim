# Assets

Static simulation content (not Python): Gazebo worlds, Gazebo models (`model://…` from `GZ_SIM_RESOURCE_PATH`), and ArduPilot SITL parameter files.

## Worlds (`worlds/`)

`evadersim sim` defaults to `offroad_drive.sdf`; `evadersim test` and `scripts/run_set.sh` default to `air_ground.sdf`. Compose and `evadersim` take `--world` under `sim/`. File stem must match `<world name>`.

| World | Use |
| :--- | :--- |
| `offroad_drive.sdf` | Sim default: flat grass texture, mud patches, trees for operator drive practice. World frame is ENU. |
| `air_ground.sdf` | Test default: 1 ms physics step, RTF 1, 200 m dark flat grid ground (IR stand-in). Quad (`quad`) starts at the origin, nose north. |

## Models (`models/`)

| Model | Role |
| :--- | :--- |
| `iris_downcam` | `iris_with_ardupilot` plus four 30 Hz cameras (60° HFOV): bore IR 1280×800 mono (companion input), bore RGB, forward IR, forward RGB |
| `iris_with_ardupilot` | Local overlay of ArduPilot Gazebo model (`fdm_port_in` 9002, `lock_step` 0) |
| `grid_plane` | Dark flat ground with 1 m / 5 m grid (tiled PBR; `air_ground`) |
| `grass_plane` | Flat dry-grass ground (Fuel `grass_dry` texture, tiled PBR) |
| `mud_box` | Flat mud patch (Fuel texture, PBR) |
| `Oak tree`, `Pine Tree` | Fuel OpenRobotics trees for `offroad_drive` landmarks |

The rovers (`evadersim_rover`, `evadersim_rover_heavy`) are URDFs in `ros/src/evader_description/models/`, because the companion publishes the same file on `/ugv/robot_description`. `sim/compose.yaml` mounts that folder at `/description/models`, and the spawner creates the rover from `/description/models/<rover_model>/model.urdf` (Gazebo converts URDF on load).

## Parameters (`params/`)

ArduPilot parameter files used by SITL in compose:

- `ugv.parm`: car vehicle configuration, shared with the field (system id 2, no GPS, no compass).
- `ugv_sim.parm`: sim only (GPS disabled, arming checks off, servo mapping to the Gazebo plugin).
- `sitl_nolog.parm`: SITL file logging off, because this SITL build aborts in the file logger.
