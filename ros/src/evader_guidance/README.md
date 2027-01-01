# evader_guidance

Quad and rover goal servers and their ROS setpoint adapters. MAVROS clients, diagnostics, and QoS are in [`evader_ros`](../evader_ros/README.md). See [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md).

| File | Does |
| :--- | :--- |
| `evader_guidance/goal_server_base.py` | One goal at a time: operator latch, startup, run, teardown. While its own battery is under the required `battery_low_fraction` (in [0, 1]), the server calls the other vehicle's `~/low_power`, then its own. `~/low_power` aborts the goal or runs the idle response; a held latch refuses it. |
| `evader_guidance/uav_goal_server.py` | `HoverAt` and `FollowRover`. GUIDED, arm, takeoff, land, detector lifecycle, and quad setpoints via `SpectatorController` + `UavMavrosClient`. |
| `evader_guidance/ugv_goal_server.py` | `UgvManual`, `UgvGuided` and `UgvAuto`, then a short-delay disarm. |
| `evader_guidance/ugv_controller.py` | `RoverInputs`: pose from the rover's EKF3 (`/ugv/mavros/local_position/odom`) and the track status. `UgvManualController`: plans the waypoints, tracks the plan with `evader_py.guidance.path_tracker.PathTracker`, and sends sticks on `/ugv/mavros/manual_control/send`. `Ros2UgvController`: plan debug markers. |
| `evader_guidance/uav_controller.py` | `HoverController` and `FollowController`: action contract, parameters, setpoints, and hold pose for each quad goal. |
| `evader_guidance/flight_phase.py` | `FlightPhaseReport`: the quad goal's phase on `/uav/flight_phase`, logged on change. |
| `evader_guidance/track_watch.py` | `TrackWatch`: latest `/ugv/track_status` lost flag and state. |

The goal servers are the only setpoint publishers. Each publishes `connected`, `goal_status`, and `goal_phase` on `/diagnostics` as `<fully qualified node>: goal`, with the vehicle's MAVROS UAS hardware id. The follow law's parameters, including height, coast, and trail, are `follow.*` on `/uav/goal_server`. `battery_low_fraction` is set in config. A finished goal leaves the quad hovering or landed. A low battery lands it. The UAV operator latch preempts a goal without landing. Only the operator asserts that latch. UI cancel ends the goal and does not land.

## Vehicle policies

Start-up and tear-down live only in the goal server for that vehicle. A client sends a goal or cancels it. The server decides what that means for the vehicle.

| Vehicle | Action | Start-up | Tear-down |
| :--- | :--- | :--- | :--- |
| Quad | `HoverAt` | Connect, activate detector and setpoints, GUIDED, arm, take off to target height | Hold the pose if airborne. Stay landed if it never left the ground. Operator latch preempts and does not land |
| Quad | `FollowRover` | Connect, activate detector and setpoints, arm, take off clear of the ground | Same as `HoverAt` |
| Quad | this vehicle's operator latch | — | Preempt. Publish `idle`, deactivate setpoints then detector, and do not land |
| Quad | `~/low_power` or `~/land` | — | Stop the setpoint stream, then command LAND. Arrival at the hover point is not required |
| Rover | `UgvManual`, `UgvGuided`, `UgvAuto` | Cancel a pending disarm, enter the mode, then arm | Release manual control, then disarm after `disarm_delay_s` unless a new goal is accepted |
| Rover | rudder-arm corner | Arm through MAVROS after the corner is held. The left corner does not disarm | — |
| Rover | `~/low_power` with no goal running | — | Release manual control and disarm |
| Both | own battery low | — | Call the other vehicle's `~/low_power`, then this one's. Refused while that vehicle's latch is held |
