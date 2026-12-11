# Analysis

Read-only interactive notebooks for inspecting `evader-py` models on real bags and simulation runs. Automated post-run analysis and parameter fitting live in `evader-py` (`evader` CLI) under [`../documentation/model-learning.md`](../documentation/model-learning.md).

- Zero code in `evader-py`, `evadersim-py`, or `ros/` imports or depends on any notebook.
- Notebooks never write or mutate `.py`, `.yaml`, or `sim/results/` files.

## Running (`analysis/notebooks/`)

Start Jupyter in Docker: `cd sim && docker compose --profile notebook up notebook`, then open the `http://127.0.0.1:8888/` URL with the token printed in its log (see [`../documentation/compose.md`](../documentation/compose.md)).

Each notebook uses `evader_py.host.replay_io`: `describe_runs()` lists the analyzed runs in `sim/results/analysis/runs`, `pick_run()` takes the newest (or a given stamp), `describe_stats()` prints that subsystem's `stats/models/` files (the run's `models/` file plus its metrics), `describe_config()` prints the companion `sim.yaml` blocks for its nodes, and `describe_bag(bag_dir(run))` prints duration and per-topic message counts of the bag `source.json` names. Parameter objects that have `describe()` print their tables.

| Notebook | Stats it prints |
| :--- | :--- |
| `perception.ipynb` | `camera`, `beacon`, `detector` |
| `quad.ipynb` | `quad` |
| `car.ipynb` | `car`, `rc_mapping` |
| `estimator.ipynb` | `estimator`, `mission` |
| `follow.ipynb` | `follow`, `mission` |
