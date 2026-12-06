# evader_guidance

The quad's MAVROS goal server, the setpoint controller it activates, and the mission client that starts FollowCar. See [`documentation/companion.md`](../../../documentation/companion.md).

| File | Does |
| :--- | :--- |
| `evader_guidance/uav_goal_server.py` | One goal at a time: `HoverAt` or `FollowCar`. Mode, arm, takeoff, land, and lifecycle of the detector and the setpoint controller. |
| `evader_guidance/uav_setpoint_controller.py` | The only publisher of the quad position and velocity setpoints, while a goal has activated it. |
| `evader_guidance/uav_mission.py` | Sole `FollowCar` action client: auto-start from config, `start_follow_car` / `cancel_and_land` services for the operator UI. |

The goal server does not publish setpoints. Command gains are `follow.*` on `/uav/setpoint_controller` in `config/sim.yaml`. `kff` is 1. The goal server keeps `follow.height_m` and `follow.trail_m` for the climb and the feedback distance. `battery_low_fraction` is set in config. Taking the sticks moves an armed Guided quad to Loiter; the goal server then publishes `idle` and deactivates the controller. UI cancel-and-land cancels the action so the server lands.
