# Estimation

Written models for the car and the filter. The code is [`evader-py`](../../evader-py/README.md). The node that runs the filter is [`ugv_estimator`](../../ros/src/evadersim_estimation/README.md).

| Page | Read it for |
| :--- | :--- |
| [`car-dynamics-proposal.md`](car-dynamics-proposal.md) | The planar car model (`evader_py.process`) |
| [`car-ekf-design.md`](car-ekf-design.md) | The filter contract (`evader_py.ekf`) |
| [`ekf-measurement-model-design.md`](ekf-measurement-model-design.md) | Beacon pixels, pose, and association (`evader_py.measurement`) |
| [`estimator-analysis-tools-proposal.md`](estimator-analysis-tools-proposal.md) | Host checks: NEES, NIS, the scenario runner, replay |

`research/` holds the cited sources for these pages. It is not a description of what runs.

The index of the whole documentation tree is [`../system.md`](../system.md).
