# Assets

Static simulation content (not Python): Gazebo worlds, Gazebo models (`model://…` from `GZ_SIM_RESOURCE_PATH`), and ArduPilot SITL parameter files.

## Worlds (`worlds/`)

`evadersim sim`, `evadersim validate`, and `scripts/run_set.sh` default to `air_ground.sdf`. The file stem must match `<world name>`.

| World | Use |
| :--- | :--- |
| `offroad_drive.sdf` | Flat grass texture, mud patches, trees for operator drive practice. World frame is ENU. |
| `air_ground.sdf` | Default: 1 ms physics step, RTF 1, 200 m dark flat grid ground (IR stand-in). Quad (`quad`) starts at the origin, nose north. |

## Models (`models/`)

| Model | Role |
| :--- | :--- |
| `grid_plane` | Dark flat ground with 1 m / 5 m grid (tiled PBR; `air_ground`) |
| `grass_plane` | Flat dry-grass ground (Fuel `grass_dry` texture, tiled PBR) |
| `mud_box` | Flat mud patch (Fuel texture, PBR) |
| `Oak tree`, `Pine Tree` | Fuel OpenRobotics trees for `offroad_drive` landmarks |

Vehicle files are shared with the companion, so they live in `evader-py/src/evader_py/assets/` (`models/`, `urdf/`, `params/`); this directory holds sim-only files. One name selects a vehicle everywhere: `rover`, `rover_heavy`, or `quad` is the `models/` directory, the `urdf/<name>.urdf.xacro` source, and, for the rovers, `params/<name>.json`. The Gazebo image copies `models/` to `/opt/evader/models`, and the spawner creates the vehicles from `<model>/model.urdf` there (Gazebo converts URDF on load).

## Parameters (`params/`)

ArduPilot parameter files used by SITL inside `evadersim_py.gz.stack`:

- `ugv.parm`: rover vehicle configuration, shared with the field (system id 2, no GPS, no compass).
- `ugv_sim.parm`: sim only (GPS disabled, EKF3 instead of sim truth, arming checks off, servo mapping to the Gazebo plugin).
- `sitl_nolog.parm`: SITL file logging off, because this SITL build aborts in the file logger.
