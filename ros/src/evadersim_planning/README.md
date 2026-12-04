# evadersim_planning

The quad's MAVROS goal server, and the setpoint controller it activates. See [`documentation/companion.md`](../../../documentation/companion.md).

| File | Does |
| :--- | :--- |
| `evadersim_planning/uav_goal_server.py` | One goal at a time: `HoverAt` or `FollowCar`. Mode, arm, takeoff, land, and lifecycle of the detector and the setpoint controller. |
| `evadersim_planning/uav_setpoint_controller.py` | The only publisher of the quad position and velocity setpoints, while a goal has activated it. |

The goal server does not publish setpoints. Command gains are `follow.*` on `/uav/setpoint_controller` in `config/sim.yaml`. `kff` is 1. The goal server keeps `follow.height_m` and `follow.trail_m` for the climb and the feedback distance. `battery_low_fraction` is required and unset. `config/field.yaml` has no follow block. Taking the sticks moves an armed Guided quad to Loiter; the goal server then publishes `idle` and deactivates the controller.
