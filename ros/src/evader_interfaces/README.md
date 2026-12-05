# evader_interfaces

Custom messages and actions for the companion, plus the shared ROS message helpers
(`evader_msg_io`) used to publish them.

| Path | Role |
| :--- | :--- |
| `msg/`, `action/` | IDL |
| `evader_msg_io/` | Publishers and conversions at the ROS edge |

Nodes `exec_depend` on this package only; import helpers with `from evader_msg_io import …`.
