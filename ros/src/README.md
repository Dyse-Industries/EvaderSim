# Companion packages

ROS 2 Jazzy packages the companion image builds. How to build them is [`../README.md`](../README.md). What each node does once launched is [`../../documentation/companion.md`](../../documentation/companion.md).

| Package | Start here |
| :--- | :--- |
| [`evadersim_interfaces`](evadersim_interfaces/README.md) | Messages and actions shared by the nodes |
| [`evadersim_bringup`](evadersim_bringup/README.md) | Launch file and sim / field config |
| [`evadersim_perception`](evadersim_perception/README.md) | Beacon detector |
| [`evadersim_estimation`](evadersim_estimation/README.md) | Car estimator |
| [`evadersim_planning`](evadersim_planning/README.md) | Goal server (`HoverAt`, `FollowCar`, lifecycle) and the setpoint controller |

Launch order is the table in `companion.md`. Algorithms the nodes import live in [`evader-py`](../../evader-py/README.md).
