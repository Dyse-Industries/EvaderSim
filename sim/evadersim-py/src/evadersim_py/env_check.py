"""Confirm this interpreter has evadersim-py installed."""

from __future__ import annotations

import importlib.metadata
import json
import sys
import urllib.parse
from pathlib import Path

_ASSET_FILES = (
    "evadersim_py/assets/worlds/air_ground.sdf",
    "evadersim_py/assets/worlds/offroad_drive.sdf",
    "evadersim_py/assets/params/ugv.parm",
    "evadersim_py/assets/params/ugv_sim.parm",
    "evadersim_py/assets/params/sitl_nolog.parm",
)


def _installed_file(dist: importlib.metadata.Distribution, rel: str) -> Path:
    """Path of ``rel`` in this distribution, including an editable checkout."""
    path = Path(dist.locate_file(rel))
    if path.is_file():
        return path
    raw = dist.read_text("direct_url.json")
    if not raw:
        return path
    info = json.loads(raw)
    if not info.get("dir_info", {}).get("editable"):
        return path
    checkout = Path(urllib.parse.urlparse(info["url"]).path)
    for candidate in (checkout / "src" / rel, checkout / rel):
        if candidate.is_file():
            return candidate
    return path


def main() -> int:
    """Return 0 when this venv has the evadersim-py install. Stdlib and file checks only."""
    if sys.prefix == sys.base_prefix:
        sys.stderr.write("evadersim-py: interpreter is not a venv\n")
        return 1
    try:
        dist = importlib.metadata.distribution("evadersim-py")
    except importlib.metadata.PackageNotFoundError:
        sys.stderr.write("evadersim-py: package is not installed\n")
        return 1
    for rel in _ASSET_FILES:
        path = _installed_file(dist, rel)
        if not path.is_file():
            sys.stderr.write(f"evadersim-py: missing {path}\n")
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
