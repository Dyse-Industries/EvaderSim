# Estimation

Written models for the car and the filter. The code is [`evader-py`](../../evader-py/README.md). The node that runs the filter is [`ugv_estimator`](../../ros/src/evader_estimation/README.md).

| Page | Read it for |
| :--- | :--- |
| [`car-dynamics-proposal.md`](car-dynamics-proposal.md) | The planar car model (`evader_py.estimation.car_dynamics`) |
| [`evader-ekf-design.md`](evader-ekf-design.md) | The filter contract (`evader_py.estimation.ekf`) |
| [`ekf-measurement-model-design.md`](ekf-measurement-model-design.md) | Beacon pixels, pose, and association (`evader_py.estimation.measurement`) |
| [`stabilizer-design.md`](stabilizer-design.md) | Nadir derotation for association / bore images |
| [`model-verification-harness-design.md`](model-verification-harness-design.md) | P1–P4 replay, pooling, MC simulation, and cohort scoring (`evader_py.host`) |
| [`model-seeds-architecture-design.md`](model-seeds-architecture-design.md) | Unified `Model` + `Seeds` interface across `process`, `measurement`, `ekf`, and `host` |

`research/` holds the cited sources for these pages. It is not a description of what runs.

The index of the whole documentation tree is [`../system.md`](../system.md).
