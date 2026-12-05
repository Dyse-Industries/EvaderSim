# Analysis host jobs

The analysis service starts [`run.sh`](run.sh) on closed bags (`metadata.yaml`). Companion stays truth-blind.

| File | Role |
| :--- | :--- |
| `run.sh` | Orchestration: P1 (`evader_py.host.analyze`), P2 (`evader_py.host.pool`), P3 (`evader_py.host.simulate`), P4 (`evader_py.host.grade`) |
| `watch.sh` | Sidecar poller that invokes `run.sh` when a new closed bag appears |
| `cleanup_results.py` / `.sh` | Dry-run cleanup of analysis folders, bags, pool (`--yes` to delete) |
