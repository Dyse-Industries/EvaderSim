# evader_description

Each goal server holds its vehicle's `robot` parameter and publishes that robot's URDF latched on `robot_description`. In a replay `DescriptionNode` does this in place of `/ugv/goal_server`. A node that needs the rover reads `robot` (and `terrain`, for the planning model) from `/ugv/goal_server` once at startup and passes it to `RoverPlanningModel.load` or `BeaconParams.from_robot`.

All vehicle URDFs, xacro macros, and JSON model parameter files live in [`../../../evader-py/src/evader_py/assets/`](../../../evader-py/src/evader_py/assets/):

- `urdf/rover_macro.xacro` and `urdf/<rover_model>.urdf.xacro` → `models/<rover_model>/model.urdf`
- `urdf/quad_macro.xacro` and `urdf/quad.urdf.xacro` → `models/quad/model.urdf`
- `params/rover.json`, `params/rover_heavy.json`, and `params/beacon.json`

After editing a `.urdf.xacro` file under `evader-py/src/evader_py/assets/`, regenerate its checked-in `model.urdf` from that `assets/` directory:

```bash
cd evader-py/src/evader_py/assets
xacro urdf/rover.urdf.xacro > models/rover/model.urdf
xacro urdf/rover_heavy.urdf.xacro > models/rover_heavy/model.urdf
xacro urdf/quad.urdf.xacro > models/quad/model.urdf
```

`evader-py/tests/vehicles/test_rover_description.py` fails whenever a `model.urdf` differs from its `xacro` output.

## Consumers of `evader_py/assets/models/`

- **Gazebo (`evader:gazebo`)** copies `evader-py/src/evader_py/assets/models` to `/opt/evader/models` (and mounts it read-only in compose) and spawns `<model>/model.urdf`. `libsdformat` converts it to SDFormat on load.
- **`DescriptionNode` (`evader_description.node`)** publishes `<robot>/model.urdf`.
- **`companion.launch.py`** passes `model_urdf_text(model)` to `robot_state_publisher` (namespace `/uav` and `/ugv`, frame prefixes `uav/` and `ugv/`).
- **`evader_py.estimation.description`** (`bore_camera`) and `BeaconParams` derive camera mounts and LED geometry directly from these URDFs with zero duplicate numeric literals.

Frames: `base_link` is the beacon frame and the frame the estimator publishes (`map` -> `ugv/base_link`). `base_footprint` is the ground point under it. Gazebo's model origin is `base_link`, so the spawner raises the rover by the beacon height and Gazebo truth `d` for the rover is about minus the beacon height, not 0.
