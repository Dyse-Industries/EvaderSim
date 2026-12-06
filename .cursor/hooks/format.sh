#!/bin/bash
# Format the file an agent or Tab edit just wrote. Fail open.
input=$(cat)
root=$(cd "$(dirname "$0")/../.." && pwd)
file=$(printf '%s' "$input" | python3 -c '
import json, sys
raw = sys.stdin.read()
if not raw.strip():
    raise SystemExit(0)
try:
    data = json.loads(raw)
except json.JSONDecodeError:
    raise SystemExit(0)
path = data.get("file_path") or data.get("path") or ""
sys.stdout.write(path)
') || true
if [[ -n "${file}" && "${file}" == *.py ]]; then
    # Prefer a runnable ruff. Workspace .venv may be a host (macOS) tree bind-mounted
    # into the Linux container, so that binary can be the wrong architecture.
    ruff=""
    for candidate in "$root/.venv/bin/ruff" /opt/.venv/bin/ruff "$(command -v ruff 2>/dev/null || true)"; do
        if [[ -n "$candidate" && -x "$candidate" ]] && "$candidate" version >/dev/null 2>&1; then
            ruff=$candidate
            break
        fi
    done
    if [[ -n "$ruff" ]]; then
        # Format only. `check --fix` on a single mid-edit write races with
        # multi-step patches (e.g. drops imports before their uses land).
        "$ruff" format --config "$root/ruff.toml" "$file" >&2 || true
    fi
fi
printf '%s\n' '{}'
exit 0
