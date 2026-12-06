# Worlds

Gazebo world SDF files. `./evadersim sim` defaults to `offroad_drive.sdf`;
`./evadersim test` and `scripts/run_set.sh` default to `air_ground.sdf`.
Compose and `./evadersim` take `--world` under `sim/`. File stem must match `<world name>`.

| World | Use |
| :--- | :--- |
| `offroad_drive.sdf` | Sim default: flat grass texture, mud patches, trees for operator drive practice. |
| `air_ground.sdf` | Test default: dark flat grid ground (IR stand-in). |

Scenery models live under `../models/` (`grid_plane` for `air_ground`; `grass_plane`, `mud_box`, `Oak tree`, `Pine Tree` for `offroad_drive`; Fuel OpenRobotics textures/meshes where noted).
