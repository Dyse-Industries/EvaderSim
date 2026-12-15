# Analysis

Notebooks that step an `evader-py` model on a synthetic input, then optionally print one analyzed run. Nothing in `evader-py`, `evadersim-py`, or `ros/` imports a notebook. A notebook does not write `.py`, `.yaml`, or `sim/results/`.

Parameter studies belong in the notebook for that model. Do not fit them anywhere else and copy the number back.

## Running (`analysis/notebooks/`)

Start Jupyter with `evadersim notebook start`, then open http://127.0.0.1:8888/ (see [`../documentation/compose.md`](../documentation/compose.md)).

Recorded-run cells use `evader_py.host.replay_io`: `describe_runs()` lists analyzed runs, `pick_run()` takes the newest (or a given stamp), `describe_stats()` prints that model's stats, `describe_config()` prints the companion `companion.yaml` blocks, and `describe_bag()` prints the bag `source.json` names.

| Notebook | Steps |
| :--- | :--- |
| `rover.ipynb` | `evader_py.vehicles.rover` |
| `quad.ipynb` | `evader_py.vehicles.quad` |
| `camera.ipynb` | `evader_py.perception.model` (forward image projection & IR intensity) |
| `detector.ipynb` | `evader_py.perception.solvers` (IR blob detection, pixel noise & dropout) |
| `reprojection.ipynb` | `evader_py.perception.model`, `evader_py.perception.solvers` (inverse 6DoF PnP pose) |
| `estimator.ipynb` | `evader_py.vehicles.rover`, `evader_py.perception` (8-state EKF, NEES & NIS) |
| `ground.ipynb` | `evader_py.estimation.ground` |
| `waypoint.ipynb` | `evader_py.vehicles.rover`, `evader_py.goals` |

Host commands that read bags without starting the sim are the `evader` CLI in [`../evader-py/README.md`](../evader-py/README.md#the-evader-command).
