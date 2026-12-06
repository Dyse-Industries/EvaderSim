# evader-py

Import name: `evader_py`. **Flight and analysis algorithms** for the companion: beacon detection math, car EKF, follow guidance, and host bag/harness tools. No module here imports ROS or Gazebo. The ROS nodes import this package, so the sim and the field run the same code. A sim run mounts the source tree into the companion, so an edit takes effect on the next start without rebuilding the image.

The other Python package, [`evadersim-py`](../sim/evadersim-py/README.md) (`evadersim_py`), is **sim-only harness** (SITL procedures, truth/estimate recorders, Gazebo helpers). It drives and records a run; it does not implement the filter or guidance the vehicle flies. Prefer this package for anything that should ship on the Pi.

| Path | What it is |
| :--- | :--- |
| [`evader_py/`](evader_py/README.md) | Algorithms (`estimation`, `guidance`) and host tools (`host`) |
| [`tests/`](tests/README.md) | Checks that cite a written model figure; verification harness under `tests/harness/` |

Module map: [`documentation/algorithms.md`](../documentation/algorithms.md). Filter contract: [`documentation/estimation/evader-ekf-design.md`](../documentation/estimation/evader-ekf-design.md). Model verification pipeline: [`documentation/estimation/model-verification-harness-design.md`](../documentation/estimation/model-verification-harness-design.md).

## Install

Python 3.11 or newer. From the repository root:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

That installs the package in editable mode and the host analyze extras (Matplotlib, MCAP). The package alone is `pip install -e "./evader-py"`.

The formatter and the style check are host tools. Python versions, the rules, and the sub-project report are in [`documentation/developers.md`](../documentation/developers.md).

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/pre-commit install
```

```bash
.venv/bin/python -m pytest evader-py/tests
```

## Using the model and filter from Python

`example_parameters()` is the one coefficient set. Where the sim model sets a value, that value replaces the round number: mass, yaw inertia, and the axle distances are the sim placeholders, and every other coefficient stays a round number. Build a `Model` with an explicit sample time, chassis (`kinematic` or `dynamic`), and integrator (`euler` or `rk2`). A command is `(steer_command, throttle_command)` in the units of the parameter gains. When `longitudinal_accel` is omitted, the kinematic step computes it from the achieved throttle with the dynamic force law divided by mass. A passed value overrides. Pure delay is a shift register: the command that has finished the delay is the one the lags see on that step.

```python
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.example_coefficients import example_parameters

process = Model(example_parameters(), 0.05, KINEMATIC, RK2)
state = process.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
state = process.step(state, (0.2, 0.5), longitudinal_accel=0.0)
```

The filter uses that same step. `predict` propagates the mean and covariance and adds no process noise. `correct_pixels` updates from the centroids that associate with the predicted LEDs. `correct_pose` updates from one detector pose, translation then a Rodrigues vector. Both corrections take the camera pose at the capture stamp. A frame with no association, or no camera pose, stays on the prediction.

```python
import numpy as np

from evader_py.estimation.ekf import Estimate, predict, with_calibration

estimate = with_calibration(Estimate(state.names, state.values, np.eye(process.n)))
estimate = predict(estimate, (0.2, 0.5), process, longitudinal_accel=0.0)
```
