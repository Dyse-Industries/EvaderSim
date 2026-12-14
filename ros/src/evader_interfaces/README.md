# evader_interfaces

Custom messages and actions for the companion, plus the shared ROS message helpers
(`evader_msg_io`).

| Path | Role |
| :--- | :--- |
| `msg/BeaconObservation` | Detector → estimator |
| `msg/TrackStatus` | Estimator → goal server and setpoint controller |
| `msg/FlightPhase` | Goal server → setpoint controller. `mode` is `idle`, `pose`, `velocity`, or `follow`. `phase` is the goal's own name |
| `msg/ModelParam` | `/companion/run_stats`. Also defined for `/ugv/model_param` (not published yet) |
| `msg/RoverReprojection` | Estimator → bore debug view, on `/ugv/ugv_estimator/reprojection` |
| `msg/RoverDriveCommand` | `ugv_goal_server` → operator rover RC mux, on `/ugv/drive_ff` |
| `action/HoverAt` | Quad goal server |
| `action/FollowRover` | Quad goal server |
| `action/DriveTrajectory` | Rover goal server |
| `evader_msg_io/` | Publishers and conversions at the ROS edge |

Operator control latches are `std_msgs/Bool` on `/operator/uav_control_latch` and
`/operator/ugv_control_latch`, published by `operator_bridge`. They are not types
in this package.

Nodes `exec_depend` on this package only; import helpers with `from evader_msg_io import …`.
