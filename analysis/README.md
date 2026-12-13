# Analysis

Notebooks that step an `evader-py` model on a synthetic input, then optionally print one analyzed run. Nothing in `evader-py`, `evadersim-py`, or `ros/` imports a notebook. A notebook does not write `.py`, `.yaml`, or `sim/results/`.

Parameter studies belong in the notebook for that model. Do not fit them anywhere else and copy the number back.

## Running (`analysis/notebooks/`)

Start Jupyter in Docker: `cd sim && docker compose --profile notebook up notebook`, then open the `http://127.0.0.1:8888/` URL with the token printed in its log (see [`../documentation/compose.md`](../documentation/compose.md)).

Recorded-run cells use `evader_py.host.replay_io`: `describe_runs()` lists analyzed runs, `pick_run()` takes the newest (or a given stamp), `describe_stats()` prints that model's stats, `describe_config()` prints the companion `sim.yaml` blocks, and `describe_bag()` prints the bag `source.json` names.

| Notebook | Steps |
| :--- | :--- |
| `rover.ipynb` | `evader_py.vehicles.rover` |
| `quad.ipynb` | `evader_py.vehicles.quad`, `evader_py.host.plant.quad` |
| `perception.ipynb` | `evader_py.perception.model`, `evader_py.estimation.camera_attitude` |
| `estimator.ipynb` | `evader_py.estimation.car_dynamics`, `ekf`, `ekf_measurement` |
| `ground.ipynb` | `evader_py.estimation.ground` |
| `follow.ipynb` | `evader_py.guidance.viewing_follow` |

Host commands that read bags without starting the sim are the `evader` CLI in [`../evader-py/README.md`](../evader-py/README.md#the-evader-command).
