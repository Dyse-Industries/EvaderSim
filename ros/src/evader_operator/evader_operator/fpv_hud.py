"""FPV HUD text from the operator bridge status snapshot."""

from __future__ import annotations

import json
import socket
import urllib.error
import urllib.request
from datetime import UTC, datetime
from typing import Any

MACHINE_ID = socket.gethostname()


def fetch_status(url: str) -> dict[str, Any] | None:
    """Read one bridge status snapshot, or None when the bridge is not up."""
    try:
        with urllib.request.urlopen(url, timeout=0.2) as resp:
            return json.loads(resp.read().decode())
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError):
        return None


def hud_stamp(now: datetime | None = None, machine_id: str | None = None) -> str:
    """UTC datetime and machine id for the FPV HUD."""
    stamp = (now or datetime.now(UTC)).strftime("%Y-%m-%d %H:%M:%S") + "Z"
    return f"{stamp}  {machine_id or MACHINE_ID}"


def hud_from_status(
    status: dict[str, Any] | None,
    *,
    now: datetime | None = None,
    machine_id: str | None = None,
) -> tuple[list[str], list[tuple[str, float | None]]]:
    """Build HUD text lines and battery bars from one status snapshot."""
    lines: list[str] = [hud_stamp(now=now, machine_id=machine_id)]
    if not status:
        lines.append("status: waiting for bridge")
        return lines, []
    batteries: list[tuple[str, float | None]] = []
    if status.get("paused"):
        lines.append("PAUSED")
    vehicles = status.get("vehicles") or {}
    for name in ("quad", "car"):
        info = vehicles.get(name)
        if not info:
            lines.append(f"{name}: no link")
            batteries.append((name, None))
            continue
        armed = info.get("armed")
        arm = "no link" if armed is None else ("Armed" if armed else "Disarmed")
        mode = info.get("mode") or "no mode"
        volts = info.get("voltage_v")
        volt_s = f" {volts:.1f}V" if isinstance(volts, (int, float)) else ""
        err = info.get("error")
        extra = f" ERR {err}" if err else ""
        lines.append(f"{name}: {arm} {mode}{volt_s}{extra}")
        pct = info.get("battery_pct")
        batteries.append((name, float(pct) if isinstance(pct, (int, float)) else None))
    return lines, batteries
