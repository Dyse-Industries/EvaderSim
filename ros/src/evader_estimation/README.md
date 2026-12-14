# evader_estimation

The rover filter on the companion.

| File | Does |
| :--- | :--- |
| `evader_estimation/ugv_estimator.py` | Pairs each beacon observation with the camera pose, predicts on the rover's RC command, updates from associated centroids, publishes `/ugv/odom` and `/ugv/track_status`. |

The filter is `evader_py.estimation.ekf`. This package does not copy it. What the node does and does not do (no `/ugv/model_param`, height from the pose fix only) is [`ros/ARCHITECTURE.md`](../../ARCHITECTURE.md). The process and the pixel update are in [`estimator.ipynb`](../../../analysis/notebooks/estimator.ipynb).

`run_stats` accumulates within-run estimands and publishes `/companion/run_stats`. Host `evader_py.host.stats.param_stats` pools the last sample in each bag.

`companion_health` checks a hardcoded node list and that `/ugv/track_status` meets 1 Hz. It publishes latched JSON on `/companion/health`. Goal connection, status, and phase are on each goal server's `/diagnostics` status.

`foxglove_debug` is a developer view and only subscribes. It publishes trails, the detector pose in the map and a drawable copy of `/ugv/odom` on hidden `/_debug/` topics, which bags skip ([Foxglove layout](../evader_companion/foxglove/README.md)). Its trail and covariance helpers are `evader_py.estimation.debug_views`.
