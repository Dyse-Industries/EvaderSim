"""Active track word for the FPV image, from the operator bridge status snapshot."""

from __future__ import annotations

import json
import urllib.error
import urllib.request
from typing import Any


def fetch_status(url: str) -> dict[str, Any] | None:
    """Read one bridge status snapshot, or None when the bridge is not up."""
    try:
        with urllib.request.urlopen(url, timeout=0.2) as resp:
            return json.loads(resp.read().decode())
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError):
        return None


def hud_from_status(status: dict[str, Any] | None) -> str:
    """Active track word. Empty when the bridge has not published one."""
    if not status:
        return ""
    track = status.get("track")
    if not isinstance(track, str):
        return ""
    return track.strip()
