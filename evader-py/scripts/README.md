# Scripts

Host-only. They call `evader_py.scenario` and write under `sim/results/analysis/`, which git ignores. No pass line.

| Script | Does |
| :--- | :--- |
| `estimator_sweep.py` | Many runner setups, 20 seeds each. Writes `cases.json`. |
| `estimator_report_figures.py` | Figures from that `cases.json`. |

```bash
cd evader-py
python scripts/estimator_sweep.py --groups all --out ../sim/results/analysis/sweep
```

One profile, without the sweep, is `python -m evader_py.scenario`. See [`../evader_py/README.md`](../evader_py/README.md).
