# Guidance

Quad goal server, flight-phase state machine, and off-board vehicle command orchestration. The ROS 2 package is `ros/src/evader_guidance`; shared follow laws live in `evader_py.guidance`.

| Page | Covers |
| :--- | :--- |
| [`uav-goal-server-proposal.md`](uav-goal-server-proposal.md) | Priority proposal: preemptible `FollowCar` ↔ `HoverAt` state machine, guaranteed-`LAND` shutdown routine, and continuous rover operator release |

Back to [`../README.md`](../README.md).
