# evader_py

| Package | Modules |
| :--- | :--- |
| `geom` | `pinhole_frames`, `param_provenance` |
| `estimation` | `car_dynamics`, `measurement`, `ekf`, `beacon`, `rover_manual_rc`, `example_coefficients`, `run_stats`, `stabilizer`, `attitude_warp`, `model_checkpoints` |
| `guidance` | `viewing_follow`, `fpv_zoom_center` |
| `host.plant` | `quad` |
| `host.stats` | `consistency`, `tracking`, `param_stats` |
| `host.scenario` | `filter_scenario_runner`, `scenario_replay_page` |
| `host.analyze` | `companion_bag_reader`, `bag_filter_replay`, `replay_folder_writer`, `bag_analyze_cli` |

A node imports `estimation` and `guidance`. Everything under `host` stays on the host.

```bash
python -m evader_py.host.analyze PATH
python -m evader_py.host.scenario
python -m evader_py.host.scenario.scenario_replay_page PATH
python -m evader_py.host.stats.param_stats
```

Models: [`documentation/algorithms.md`](../../documentation/algorithms.md).
