"""FPV HUD text from the operator bridge status snapshot."""

from __future__ import annotations

import json
import socket
import urllib.error
import urllib.request
from datetime import UTC, datetime
from typing import Any

MACHINE_ID = socket.gethostname()

# Goal-server action step → one operator word (mission idle/active collapses into this).
_ACTIVITY = {
    "CONNECT": "Connecting",
    "ARM": "Arming",
    "TAKEOFF": "Taking off",
    "FOLLOW": "Following",
    "HOLD": "Holding",
    "LAND": "Landing",
}
# Flight-phase law; ASCII so OpenCV Hershey can draw the FPV overlay.
_PHASE_MARK = {
    "idle": "-",
    "goto": ">",
    "hold": "=",
    "follow": "*",
}


def activity_label(goal: str | None, mission: str | None) -> str:
    """One word for the active goal step, else Idle / Following from mission state."""
    key = str(goal or "").strip().upper()
    if key in _ACTIVITY:
        return _ACTIVITY[key]
    if str(mission or "").strip().lower() == "active":
        return "Following"
    return "Idle"


def phase_mark(phase: str | None) -> str:
    """Compact flight-phase mark for the FPV overlay (ASCII)."""
    key = str(phase or "").strip().lower()
    return _PHASE_MARK.get(key, "?")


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


def health_badge(health: dict[str, Any] | None) -> tuple[str, str]:
    """Top-right badge ``(level, short label)`` from ``/companion/health`` JSON."""
    if not health or not isinstance(health, dict):
        return "warn", "health ?"
    level = str(health.get("level") or "ok")
    if level == "ok":
        return "ok", "health ok"
    checks = health.get("checks") if isinstance(health.get("checks"), list) else []
    bad = [c for c in checks if isinstance(c, dict) and c.get("level") in ("error", "warn")]
    if not bad:
        return level, f"health {level}"
    first = bad[0]
    name = str(first.get("name") or "node")
    # Prefer the leaf name so the badge stays readable on the crop.
    short = name.rsplit("/", 1)[-1] if name else "node"
    msg = str(first.get("message") or level)
    return level, f"{short} {msg}"


def hud_from_status(
    status: dict[str, Any] | None,
    *,
    now: datetime | None = None,
    machine_id: str | None = None,
) -> tuple[list[str], tuple[str, str]]:
    """Build left HUD lines and the top-right companion health badge."""
    lines: list[str] = [hud_stamp(now=now, machine_id=machine_id)]
    if not status:
        lines.append("status: waiting for bridge")
        return lines, ("warn", "health ?")
    if status.get("paused"):
        lines.append("PAUSED")
    track = status.get("track") or "—"
    activity = activity_label(
        status.get("goal") if isinstance(status.get("goal"), str) else None,
        status.get("mission") if isinstance(status.get("mission"), str) else None,
    )
    mark = phase_mark(status.get("phase") if isinstance(status.get("phase"), str) else None)
    lines.append(f"{track}  {activity}  {mark}")
    vehicles = status.get("vehicles") or {}
    for name in ("quad", "car"):
        info = vehicles.get(name)
        if not info:
            lines.append(f"{name}: no link")
            continue
        armed = info.get("armed")
        arm = "no link" if armed is None else ("Armed" if armed else "Disarmed")
        mode = info.get("mode") or "no mode"
        volts = info.get("voltage_v")
        volt_s = f" {volts:.1f}V" if isinstance(volts, (int, float)) else ""
        err = info.get("error")
        extra = f" ERR {err}" if err else ""
        lines.append(f"{name}: {arm} {mode}{volt_s}{extra}")
    health = status.get("health") if isinstance(status.get("health"), dict) else None
    return lines, health_badge(health)
