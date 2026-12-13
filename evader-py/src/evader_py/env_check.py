"""Confirm this interpreter has evader-py installed."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path


def main() -> int:
    """Return 0 when this venv has the evader-py install. Stdlib and file checks only."""
    if sys.prefix == sys.base_prefix:
        sys.stderr.write("evader-py: interpreter is not a venv\n")
        return 1
    script = Path(sys.executable).parent / "evader"
    if not script.is_file():
        sys.stderr.write(f"evader-py: missing {script}\n")
        return 1
    spec = importlib.util.find_spec("evader_py")
    if spec is None or not spec.origin:
        sys.stderr.write("evader-py: package is not installed\n")
        return 1
    cli = Path(spec.origin).resolve().parent / "cli.py"
    if not cli.is_file():
        sys.stderr.write(f"evader-py: missing {cli}\n")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
