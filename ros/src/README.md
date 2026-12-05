# Companion packages

ROS 2 Jazzy packages the companion image builds. How to build them is [`../README.md`](../README.md). What each node does once launched is [`../../documentation/companion.md`](../../documentation/companion.md).

| Package | Start here |
| :--- | :--- |
| [`evader_interfaces`](evader_interfaces/README.md) | Messages, actions, and `evader_msg_io` publishers |
| [`evader_companion`](evader_companion/README.md) | Companion assembly: launch, sim / field config, and the rqt perspective |
| [`evader_perception`](evader_perception/README.md) | Beacon detector |
| [`evader_estimation`](evader_estimation/README.md) | Car estimator |
| [`evader_guidance`](evader_guidance/README.md) | Goal server (`HoverAt`, `FollowCar`, lifecycle) and the setpoint controller |
| [`evader_operator`](evader_operator/README.md) | Operator console (browser RC, cameras, FPV) |

Launch order is the table in `companion.md`. Algorithms the nodes import live in [`evader-py`](../../evader-py/README.md).
