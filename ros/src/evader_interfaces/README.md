# evader_interfaces

Custom messages and actions for the companion. The message builders and
publishers are `evader_ros.msg_io` in [`evader_ros`](../evader_ros/README.md).

| Path | Role |
| :--- | :--- |
| `msg/BeaconObservation` | Detector → estimator |
| `msg/CropRegion` | Detector → FPV, on `/uav/beacon/crop` (normalized image plane) |
| `msg/TrackStatus` | Estimator → goal server |
| `msg/FlightPhase` | Goal server → operator console (status). `phase` is the goal's own name |
| `msg/ModelParam` | `/companion/run_stats`. Also defined for `/ugv/model_param` (not published yet) |
| `msg/RoverReprojection` | Estimator → bore debug view, on `/ugv/evader_estimator/reprojection` |
| `msg/RoverDriveCommand` | `ugv_goal_server` → operator rover RC mux, on `/ugv/drive_ff` |
| `action/HoverAt` | Quad goal server |
| `action/FollowRover` | Quad goal server |
| `action/DriveTrajectory` | Rover goal server |

Operator control latches are `std_msgs/Bool` on `/operator/uav_control_latch` and
`/operator/ugv_control_latch`, published by `operator_bridge`. They are not types
in this package.
