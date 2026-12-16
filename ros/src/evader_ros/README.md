# evader_ros

Shared ROS edge for the companion nodes. Nodes `exec_depend` on `evader_ros` and import its modules.

| Module | Does |
| :--- | :--- |
| `evader_ros/qos.py` | `LATCHED`: keep-last 1, reliable, transient local. |
| `evader_ros/mavros.py` | `VehicleMavrosClient`: connection, mode, arm, and battery for one vehicle namespace. `UavMavrosClient` adds pose, velocity, takeoff, land, and setpoint publishing (`send_pose`, `send_vel_alt`). `BatteryMonitor` holds one vehicle's latest battery percentage. `DelayedDisarm` disarms a vehicle after a delay. `call_service` is one blocking service call. |
| `evader_ros/diagnostics.py` | `DiagnosticsPublisher`: a node's statuses on `/diagnostics` as `<fully qualified node>: <task>` with the vehicle's MAVROS UAS hardware id. `RateTracker`: per-input arrival rate and age. |
| `evader_ros/lifecycle.py` | `ManagedNodes`: configure and activate lifecycle nodes in order, deactivate in reverse. |
| `evader_ros/models.py` | `ModelRecord`: latched `~/models`, the JSON of every model the node is running with, republished on each change. Extraction stores each message. |
| `evader_ros/msg_io.py` | Message builders and publishers for the `evader_interfaces` and standard messages. |
