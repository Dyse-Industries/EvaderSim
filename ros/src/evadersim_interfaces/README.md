# evadersim_interfaces

Messages and actions. No node lives here. `ament_cmake` generates the Python modules; they show up in the editor after the companion image is rebuilt.

| File | From | To |
| :--- | :--- | :--- |
| `msg/BeaconObservation.msg` | `beacon_detector` | `ugv_estimator` |
| `msg/TrackStatus.msg` | `ugv_estimator` | goal server, setpoint controller |
| `msg/FlightPhase.msg` | goal server | setpoint controller |
| `msg/ModelParam.msg` | Defined for the filter's calibration output | Nothing publishes it yet |
| `action/HoverAt.action` | Nothing in the sim sends it | `uav_goal_server` |
| `action/FollowCar.action` | Test harness, browser-session goal | `uav_goal_server` |

Field meanings are in the `.msg` and `.action` files. How the nodes fill them is [`documentation/companion.md`](../../../documentation/companion.md).
