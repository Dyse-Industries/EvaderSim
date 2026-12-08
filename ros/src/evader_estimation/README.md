# evader_estimation

The car filter on the companion.

| File | Does |
| :--- | :--- |
| `evader_estimation/ugv_estimator.py` | Pairs each beacon observation with the camera pose, predicts on the car's RC command, updates from associated centroids, publishes `/ugv/odom` and `/ugv/track_status`. |

The filter is `evader_py.estimation.ekf`. This package does not copy it. What the node does and does not do (no `/ugv/model_param`, height from the pose fix only) is [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md). The filter contract is [`documentation/estimation/evader-ekf-design.md`](../../../documentation/estimation/evader-ekf-design.md).

`run_stats` accumulates within-run estimands and publishes `/companion/run_stats` for host cross-run pooling ([`pipelines.md`](../../../documentation/pipelines.md)).

`companion_health` watches required field nodes and the `/ugv/track_status` heartbeat, publishes latched JSON on `/companion/health`, and logs ERROR when the estimator or other field nodes are missing or silent.

`foxglove_debug` is a developer view and only subscribes. It publishes trails, the detector pose in the map and a drawable copy of `/ugv/odom` on hidden `/_debug/` topics, which bags skip ([Foxglove layout](../evader_companion/foxglove/README.md)). Its trail and covariance helpers are `evader_py.estimation.debug_views`.
