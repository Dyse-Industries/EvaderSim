# evader_guidance

Quad and rover goal servers, and the setpoint controller the quad server activates. See [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md).

| File | Does |
| :--- | :--- |
| `evader_guidance/mavros_core.py` | MAVROS connection, mode, arm, and battery for one vehicle namespace. The quad subclass adds pose, takeoff, and land. |
| `evader_guidance/goal_server_base.py` | One goal at a time: operator latch, startup, run, teardown. |
| `evader_guidance/uav_goal_server.py` | `HoverAt` and `FollowRover`. GUIDED, arm, takeoff, land, and lifecycle of the detector and the setpoint controller. |
| `evader_guidance/ugv_goal_server.py` | `DriveTrajectory` as latched `/ugv/drive_ff`, then a short-delay disarm. Also arms the rudder-arm corner. |
| `evader_guidance/uav_setpoint_controller.py` | The only publisher of the quad position and velocity setpoints, while a goal has activated it. |

The goal servers do not publish setpoints. Each publishes `connected`, `goal_status`, and `goal_phase` on `/diagnostics` as `<fully qualified node>: goal`, with the vehicle's MAVROS UAS hardware id. The follow law's parameters, including height, coast, and trail, are `follow.*` on `/uav/setpoint_controller`. The playback schedule is `evader_py.guidance.playback`. `battery_low_fraction` is set in config. A finished goal leaves the quad hovering or landed. A low battery lands it. The UAV operator latch preempts a goal without landing. Only the operator asserts that latch. UI cancel ends the goal and does not land.

## Vehicle policies

Start-up and tear-down live only in the goal server for that vehicle. A client sends a goal or cancels it. The server decides what that means for the vehicle.

| Vehicle | Action | Start-up | Tear-down |
| :--- | :--- | :--- | :--- |
| Quad | `HoverAt` | Connect, activate detector and setpoints, GUIDED, arm, take off to target height | Hold the pose if airborne. Stay landed if it never left the ground. Operator latch preempts and does not land |
| Quad | `FollowRover` | Connect, activate detector and setpoints, arm, take off clear of the ground | Same as `HoverAt` |
| Quad | this vehicle's operator latch | — | Preempt. Publish `idle`, deactivate setpoints then detector, and do not land |
| Quad | low battery, or an explicit land | — | Stop the setpoint stream, then command LAND. Arrival at the hover point is not required |
| Rover | `DriveTrajectory` | Cancel a pending disarm, then arm | Neutral `/ugv/drive_ff`, then disarm after `disarm_delay_s` unless a new goal is accepted |
| Rover | rudder-arm corner | Arm through MAVROS after the corner is held. The left corner does not disarm | — |
| Both | low battery | — | Abort the goal. The quad lands if it is still armed in GUIDED |
