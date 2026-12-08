# evader_description

One URDF per rover. The source is xacro: `urdf/rover.urdf.xacro` (the macro) and `urdf/<rover_model>.urdf.xacro` (that rover's values). The generated `models/<rover_model>/model.urdf` is checked in, so Gazebo and tests need no ROS tools. After editing a xacro file, regenerate from this folder:

    xacro urdf/evadersim_rover.urdf.xacro > models/evadersim_rover/model.urdf
    xacro urdf/evadersim_rover_heavy.urdf.xacro > models/evadersim_rover_heavy/model.urdf

A test (`evader-py/tests/test_rover_description.py`) fails while a `model.urdf` differs from its xacro output.

The same `model.urdf` is used by:

- **Gazebo**, which spawns it by file path (`/description/models/<rover_model>/model.urdf`; `sim/compose.yaml` mounts `models/` there). libsdformat converts it to SDFormat on load. The `<gazebo>` blocks carry what URDF has no place for: the ArduPilot plugin, the joint state publisher system, the IMU, wheel friction, and the LEDs' emissive material.
- **robot_state_publisher** in the companion (namespace `/ugv`, frame prefix `ugv/`), which publishes it on `/ugv/robot_description` and puts every link on TF. `joint_state_publisher` publishes every joint at zero, so the wheels show straight and still. RViz, Foxglove and the research viewer all read URDF.
- **The beacon detector and the rover estimator**, which read the LED positions (links `led_<i>`, `i` = LED index) and the beacon height (`base_link` above `base_footprint`) through `evader_py.estimation.rover_config.rover_geometry_from_urdf`.

Frames: `base_link` is the beacon frame and the frame the estimator publishes (`map` -> `ugv/base_link`). `base_footprint` is the ground point under it. Gazebo's model origin is `base_link`, so the spawner raises the rover by the beacon height and Gazebo truth `d` for the rover is about minus the beacon height, not 0.

| Model | What it is |
| --- | --- |
| `evadersim_rover` | 1/8 scale Ackermann rover with the 4-LED shared-edge beacon. Steering on servo 1, throttle on servo 3 (`fdm_port_in` 9012, `lock_step` 0). Chassis, mass and wheel values are placeholders, not measured. |
| `evadersim_rover_heavy` | Synthetic heavier, slower variant: larger chassis, 0.30 m LED pitch, reduced drive gains. Not measured. Select it with `ROVER_MODEL=evadersim_rover_heavy`. |

The rover dynamics coefficients are not in URDF. They stay in the rover registry (`evader_py.estimation.defaults`), and the same test checks that the registry's LED layout and beacon height match these files.

Not yet checked in Gazebo (converted from the SDF models on 2026-12-07, never spawned): that the LEDs stay emissive and cast no shadow through the `<gazebo reference="led_<i>">` blocks, that the IMU lands on `base_link` as `imu_sensor`, and that driving matches the SDF models. The old SDF files are in `sim/results/rover-description/replaced/`.

The field rover has no description yet. Its file has to be measured before the companion can run against it.

## Quad

`urdf/quad.urdf.xacro` (the Iris macro and a camera macro) and `urdf/evadersim_quad.urdf.xacro` (the simulation quad's cameras) generate `models/evadersim_quad/model.urdf`:

    xacro urdf/evadersim_quad.urdf.xacro > models/evadersim_quad/model.urdf

The frame, rotors, lift-drag, IMU and ArduPilot plugin are ported from ardupilot_gazebo's `iris_with_standoffs` plus our `sim/assets/models/iris_with_ardupilot` overlay, with flat names (`rotor_0_joint`, `imu_link::imu_sensor`). Each camera is a link `<name>_link` (Gazebo camera convention) with an `<optical>_optical` child frame (`bore_ir_optical`, `bore_rgb_optical`, `fwd_rgb_optical`, `fwd_ir_optical`).

The companion publishes it on `/uav/robot_description` (frame prefix `uav/`) with `quad_model:=evadersim_quad`, and then takes the camera mounts from it instead of `config/mounts/sim.yaml`. `evader-py/tests/test_quad_description.py` checks the xacro output, the plugin names, the bore IR mount against `config/mounts/sim.yaml`, and every camera against `sim/assets/models/iris_downcam/model.sdf`.

Gazebo spawns it like the rover: the `quad-spawn` compose service (`sim/scripts/quad_spawn.sh`, `evadersim_py.gz_rover_spawn.spawn_quad`) creates model `quad` from `/description/models/$QUAD_MODEL/model.urdf` at the world origin, nose north, legs on the ground, and waits for UDP 9002; copter SITL starts after it. The worlds no longer include a quad. Switched 2026-12-08 before it had flown (person's choice). The old SDF (`sim/assets/models/iris_downcam`, `iris_with_ardupilot`) stays as the reference the camera test compares against until the URDF quad has flown. Visuals are simple shapes (hub box, arm rods, rotor discs) so RViz and Foxglove can draw them; only the base collision keeps the Iris mesh (Gazebo only).
