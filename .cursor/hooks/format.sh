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
    ruff="$root/.venv/bin/ruff"
    "$ruff" version >/dev/null 2>&1 || ruff=$(command -v ruff || true)
    if [[ -n "$ruff" ]]; then
        "$ruff" check --fix --config "$root/ruff.toml" "$file" >&2 || true
        "$ruff" format --config "$root/ruff.toml" "$file" >&2 || true
    fi
fi
printf '%s\n' '{}'
exit 0
