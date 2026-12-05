# evader_py

| Package | Modules |
| :--- | :--- |
| `geom` | `geometry`, `record` |
| `estimation` | `process`, `measurement`, `ekf`, `beacon`, `rc`, `scenes`, `run_stats` |
| `guidance` | `follow`, `zoom` |
| `host.plant` | `quad` |
| `host.stats` | `consistency`, `tracking`, `param_stats` |
| `host.scenario` | `runner`, `replay` |
| `host.analyze` | `bag`, `replay`, `out`, `cli` |

A node imports `estimation` and `guidance`. Everything under `host` stays on the host.

```bash
python -m evader_py.host.analyze PATH
python -m evader_py.host.scenario
python -m evader_py.host.scenario.replay PATH
python -m evader_py.host.stats.param_stats
```

Models: [`documentation/algorithms.md`](../../documentation/algorithms.md).
