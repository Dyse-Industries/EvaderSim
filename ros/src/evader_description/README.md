# evader_description

One URDF per rover. The source is xacro: `urdf/rover.urdf.xacro` (the macro) and `urdf/<rover_model>.urdf.xacro` (that rover's values). The generated `models/<rover_model>/model.urdf` is checked in, so Gazebo and tests need no ROS tools. After editing a xacro file, regenerate from this folder:

    xacro urdf/evadersim_rover.urdf.xacro > models/evadersim_rover/model.urdf
    xacro urdf/evadersim_rover_heavy.urdf.xacro > models/evadersim_rover_heavy/model.urdf

A test (`evader-py/tests/test_rover_description.py`) fails while a `model.urdf` differs from its xacro output.

The same `model.urdf` is used by:

- **Gazebo**, which spawns it by file path (`/opt/evader/share/evader_description/models/<rover_model>/model.urdf`; the Gazebo image copies `models/` there). libsdformat converts it to SDFormat on load. The `<gazebo>` blocks carry what URDF has no place for: the ArduPilot plugin, the joint state publisher system, the IMU, wheel friction, and the LEDs' emissive material.
- **The description node** (`/ugv/description`, `robot` = the rover), which builds the rover's xacro and publishes it latched on `/ugv/robot_description`, and **robot_state_publisher** (namespace `/ugv`, frame prefix `ugv/`), which puts every link on TF. `joint_state_publisher` publishes every joint at zero, so the wheels show straight and still. RViz, Foxglove and the research viewer all read URDF.
- **The `rover` and `beacon` models** the description node serves: the LED positions (links `led_<i>`, `i` = LED index) and the beacon height (`base_link` above `base_footprint`), read with `evader_py.estimation.description.rover_geometry_from_urdf`.

Frames: `base_link` is the beacon frame and the frame the estimator publishes (`map` -> `ugv/base_link`). `base_footprint` is the ground point under it. Gazebo's model origin is `base_link`, so the spawner raises the rover by the beacon height and Gazebo truth `d` for the rover is about minus the beacon height, not 0.

| Model | What it is |
| --- | --- |
| `evadersim_rover` | 1/8 scale Ackermann rover with the 4-LED shared-edge beacon. Steering on servo 1, throttle on servo 3 (`fdm_port_in` 9012, `lock_step` 0). Chassis, mass and wheel values are placeholders, not measured. |
| `evadersim_rover_heavy` | Synthetic heavier, slower variant: larger chassis, 0.30 m LED pitch, reduced drive gains. Not measured. Select it with `EVADER_ORCHESTRATOR_ROVER_MODEL=evadersim_rover_heavy`. |

The rover dynamics parameters are not in URDF; they live in `assets/rover.json` and `assets/rover_heavy.json` (`RoverParams`). `evader-py/tests/vehicles/test_rover_description.py` checks that the declared LED layout and beacon height in `evader_py.estimation.defaults` match these files.

Not yet checked in Gazebo (converted from the SDF models on 2026-12-07, never spawned): that the LEDs stay emissive and cast no shadow through the `<gazebo reference="led_<i>">` blocks, that the IMU lands on `base_link` as `imu_sensor`, and that driving matches the SDF models. The old SDF files are in `sim/results/rover-description/replaced/`.

The field rover has no description yet. Its file has to be measured before the companion can run against it.

## Models

Each `assets/<model>.json` is one model's parameters: `rover.json` and `rover_heavy.json` (`RoverParams`, chosen by robot name: `evadersim_rover_heavy` loads `rover_heavy.json`) and `beacon.json` (`BeaconParams`), loaded with `from_json`/`load` and written with `to_json`/`save`. The description node declares each one as string parameter `<model>`, with the fields its URDF sets replaced (`rover`: beacon height; `beacon`: LED layout and disk radius). Nodes read them with `evader_description.client.Ros2ModelParamClient` (`get(model)`, `on_update(model, callback)`). Each node publishes the models it applied on its latched `~/models` (`evader_ros.models.ModelRecord`); extraction keeps every message in the replay file's `models` attribute.

## Quad

`urdf/quad.urdf.xacro` (the Iris macro and a camera macro) and `urdf/evadersim_quad.urdf.xacro` (the simulation quad's cameras) generate `models/evadersim_quad/model.urdf`:

    xacro urdf/evadersim_quad.urdf.xacro > models/evadersim_quad/model.urdf

The frame, rotors, lift-drag, IMU and ArduPilot plugin are ported from ardupilot_gazebo's `iris_with_standoffs` plus the `iris_with_ardupilot` overlay, with flat names (`rotor_0_joint`, `imu_link::imu_sensor`). Each camera is a link `<name>_link` (Gazebo camera convention) with an `<optical>_optical` child frame (`bore_ir_optical`, `bore_rgb_optical`, `fwd_rgb_optical`, `fwd_ir_optical`).

The companion publishes it on `/uav/robot_description` (frame prefix `uav/`) with `quad_model:=evadersim_quad` (the default in sim). It is the only source of the camera mounts.

Gazebo spawns it like the rover: `evadersim_py.gz.stack` creates model `quad` from `/opt/evader/share/evader_description/models/$EVADER_GZ_QUAD_MODEL/model.urdf` at the world origin, nose north, legs on the ground, and waits for UDP 9002; copter SITL starts after it. The worlds no longer include a quad. Visuals are simple shapes (hub box, arm rods, rotor discs) so RViz and Foxglove can draw them; only the base collision keeps the Iris mesh (Gazebo only).
