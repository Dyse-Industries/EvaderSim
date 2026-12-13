"""Confirm this interpreter has evadersim-py installed."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

_ASSET_FILES = (
    "assets/worlds/air_ground.sdf",
    "assets/params/ugv.parm",
)


def main() -> int:
    """Return 0 when this venv has the evadersim-py install. Stdlib and file checks only."""
    if sys.prefix == sys.base_prefix:
        sys.stderr.write("evadersim-py: interpreter is not a venv\n")
        return 1
    script = Path(sys.executable).parent / "evadersim"
    if not script.is_file():
        sys.stderr.write(f"evadersim-py: missing {script}\n")
        return 1
    spec = importlib.util.find_spec("evadersim_py")
    if spec is None or not spec.origin:
        sys.stderr.write("evadersim-py: package is not installed\n")
        return 1
    root = Path(spec.origin).resolve().parent
    for rel in _ASSET_FILES:
        path = root / rel
        if not path.is_file():
            sys.stderr.write(f"evadersim-py: missing {path}\n")
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
