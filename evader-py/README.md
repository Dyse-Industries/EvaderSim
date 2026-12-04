# evader-py

Algorithms the companion imports, and the host checks that stay off the vehicle. Import name: `evader_py`. No module here imports ROS.

| Path | What it is |
| :--- | :--- |
| [`evader_py/`](evader_py/README.md) | The package. One file, one job. |
| [`tests/`](tests/README.md) | Algebra checks. Not flight trials. |
| [`notebooks/`](notebooks/README.md) | The same models, exercised by hand. |
| [`scripts/`](scripts/README.md) | Host sweeps and the figures they feed. |

Install, the pytest command, and a short Python example are in the repository [`README`](../README.md#evader-py). Which module a node calls, and which exist only on the host, is [`documentation/algorithms.md`](../documentation/algorithms.md).

The beacon solver the detector calls is not in this tree. It is `beacon.py` in [`evadersim_perception`](../ros/src/evadersim_perception/README.md).
