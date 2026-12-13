"""Confirm this interpreter has evader-py installed."""

from __future__ import annotations

import importlib.metadata
import json
import sys
import urllib.parse
from pathlib import Path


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
    """Return 0 when this venv has the evader-py install. Stdlib and file checks only."""
    if sys.prefix == sys.base_prefix:
        sys.stderr.write("evader-py: interpreter is not a venv\n")
        return 1
    try:
        dist = importlib.metadata.distribution("evader-py")
    except importlib.metadata.PackageNotFoundError:
        sys.stderr.write("evader-py: package is not installed\n")
        return 1
    cli = _installed_file(dist, "evader_py/cli.py")
    if not cli.is_file():
        sys.stderr.write(f"evader-py: missing {cli}\n")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
