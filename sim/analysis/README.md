# Analysis host jobs

The analysis service starts [`run.sh`](run.sh) on closed bags (`metadata.yaml`). Companion stays truth-blind.

Default stages are **P1 only**. Set `EVADER_ANALYSIS_STAGES=p1-p4` or `p2-p4` for cohort scoring, or call `python -m evader_py.host.postrun` directly.

| File | Role |
| :--- | :--- |
| `run.sh` | Resolves bag/truth, then `evader_py.host.postrun` (`EVADER_ANALYSIS_STAGES`, default `p1`) |
| `watch.sh` | Sidecar poller that invokes `run.sh` when a new closed bag appears |
| `cleanup_results.py` / `.sh` | Dry-run cleanup of analysis folders, bags, pool (`--yes` to delete) |
| `prune_bags.py` / `.sh` | Drop bags that fail the analyze topic gate (`evadersim prune [--yes] [--open]`; not run by `stop`/`down`) |
