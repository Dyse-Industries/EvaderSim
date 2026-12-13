"""Pure companion health evaluation (no ROS imports)."""

from __future__ import annotations

import json
from dataclasses import dataclass, field

# Launch ``name`` / ``namespace`` (``__node`` remaps), not the class ``__init__`` string.
REQUIRED_NODES: tuple[tuple[str, str], ...] = (
    ("beacon_detector", "/uav"),
    ("ugv_estimator", "/ugv"),
    ("setpoint_controller", "/uav"),
    ("goal_server", "/uav"),
    ("goal_server", "/ugv"),
    ("run_stats", "/companion"),
    ("operator_bridge", "/"),
    ("fpv", "/"),
    ("mavros", "/uav"),
    ("mavros", "/ugv"),
)

# Topics that publish for the life of the stack, and the minimum rate in Hz.
# Goal-driven topics stay on the goal servers' /diagnostics status.
REQUIRED_RATES: tuple[tuple[str, float], ...] = (("/ugv/track_status", 1.0),)


@dataclass
class CheckResult:
    """One health line."""

    name: str
    level: str  # ok | warn | error
    message: str


@dataclass
class HealthSnapshot:
    """Aggregated companion health."""

    level: str
    checks: list[CheckResult] = field(default_factory=list)

    def to_json(self) -> str:
        """Serialize for ``/companion/health``."""
        return json.dumps(
            {
                "level": self.level,
                "checks": [
                    {"name": c.name, "level": c.level, "message": c.message} for c in self.checks
                ],
            },
            separators=(",", ":"),
        )


def fq_name(name: str, namespace: str) -> str:
    """Fully qualified graph name for a launch node."""
    ns = namespace.rstrip("/") or ""
    if not ns or ns == "/":
        return f"/{name}"
    if not ns.startswith("/"):
        ns = f"/{ns}"
    return f"{ns}/{name}"


def evaluate(
    present: set[str],
    rates_hz: dict[str, float | None],
    *,
    grace_remaining_s: float,
) -> HealthSnapshot:
    """Required nodes are running, and each required topic meets its rate.

    ``rates_hz[topic]`` is arrivals per second, or ``None`` if nothing has arrived.
    During startup grace, a miss is a warning. After grace it is an error.
    """
    miss = "warn" if grace_remaining_s > 0.0 else "error"
    checks: list[CheckResult] = []

    for name, namespace in REQUIRED_NODES:
        key = fq_name(name, namespace)
        if key in present:
            checks.append(CheckResult(key, "ok", "running"))
        else:
            checks.append(CheckResult(key, miss, "not running"))

    for topic, min_hz in REQUIRED_RATES:
        rate = rates_hz.get(topic)
        if rate is None:
            checks.append(CheckResult(topic, miss, "has not published yet"))
        elif rate < min_hz:
            checks.append(CheckResult(topic, miss, f"rate {rate:.1f} Hz (min {min_hz:g})"))
        else:
            checks.append(CheckResult(topic, "ok", f"rate {rate:.1f} Hz"))

    level = "ok"
    for c in checks:
        if c.level == "error":
            level = "error"
            break
        if c.level == "warn" and level == "ok":
            level = "warn"
    return HealthSnapshot(level=level, checks=checks)


def format_problems(snap: HealthSnapshot) -> str:
    """One readable sentence list of failing checks for logs and the operator banner."""
    bad = [c for c in snap.checks if c.level in ("error", "warn")]
    if not bad:
        return ""
    return "; ".join(f"{c.name} {c.message}" for c in bad)
