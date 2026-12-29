# evader_description

Pure-Python ROS 2 package (`VehicleDescription`, `DescriptionNode`, and `Ros2ModelParamClient`) that publishes vehicle URDFs latched on `robot_description` and serves vehicle/sensor JSON models latched on `description/models`.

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
- **`VehicleDescription` (`evader_description.node`)** loads `<robot>/model.urdf` and `params/<model>.json` via `evader_py.estimation.description.load_vehicle_models`, overrides URDF-owned fields (`beacon_height_m`, `leds_beacon_m`, `led_radius_m`), declares each model as a ROS string parameter, and publishes them latched on `description/models`.
- **`companion.launch.py`** passes `model_urdf_text(model)` to `robot_state_publisher` (namespace `/uav` and `/ugv`, frame prefixes `uav/` and `ugv/`).
- **`evader_py.estimation.description`** (`bore_camera`, `load_vehicle_models`) and `BeaconParams` derive camera mounts and LED geometry directly from these URDFs with zero duplicate numeric literals.

Frames: `base_link` is the beacon frame and the frame the estimator publishes (`map` -> `ugv/base_link`). `base_footprint` is the ground point under it. Gazebo's model origin is `base_link`, so the spawner raises the rover by the beacon height and Gazebo truth `d` for the rover is about minus the beacon height, not 0.
