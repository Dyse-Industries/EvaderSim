# evadersim_estimation

The car filter on the companion.

| File | Does |
| :--- | :--- |
| `evadersim_estimation/ugv_estimator.py` | Pairs each beacon observation with the camera pose, predicts on the car's RC command, updates from associated centroids, publishes `/ugv/odom` and `/ugv/track_status`. |

The filter is `evader_py.ekf`. This package does not copy it. What the node does and does not do (no `correct_pose`, no `/ugv/model_param`, height from the pose fix only) is [`documentation/companion.md`](../../../documentation/companion.md). The filter contract is [`documentation/estimation/car-ekf-design.md`](../../../documentation/estimation/car-ekf-design.md).
