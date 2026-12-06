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
    ("mission", "/uav"),
    ("run_stats", "/companion"),
    ("operator_bridge", "/"),
    ("fpv", "/"),
    ("mavros", "/uav"),
    ("mavros", "/ugv"),
)


@dataclass(frozen=True)
class HeartbeatSpec:
    """A topic that must keep publishing once the owning node is up."""

    topic: str
    max_age_s: float
    owner: tuple[str, str]  # (name, namespace)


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
    ages_s: dict[str, float | None],
    *,
    grace_remaining_s: float,
    heartbeats: tuple[HeartbeatSpec, ...] | list[HeartbeatSpec],
    required: tuple[tuple[str, str], ...] = REQUIRED_NODES,
) -> HealthSnapshot:
    """Build a snapshot from graph membership and topic ages.

    ``ages_s[topic]`` is seconds since the last message, or ``None`` if never received.
    During startup grace, missing nodes and silent topics are warnings, not errors.
    """
    soft = grace_remaining_s > 0.0
    miss_level = "warn" if soft else "error"
    checks: list[CheckResult] = []

    for name, namespace in required:
        key = fq_name(name, namespace)
        if key in present:
            checks.append(CheckResult(key, "ok", "running"))
        else:
            checks.append(CheckResult(key, miss_level, "not running"))

    for hb in heartbeats:
        owner = fq_name(*hb.owner)
        age = ages_s.get(hb.topic)
        if owner not in present:
            # Owner absence is already reported as a node check.
            checks.append(CheckResult(hb.topic, "ok", f"waiting for {owner}"))
            continue
        if age is None:
            checks.append(CheckResult(hb.topic, miss_level, "has not published yet"))
            continue
        if age > hb.max_age_s:
            checks.append(
                CheckResult(
                    hb.topic,
                    miss_level,
                    f"no message for {age:.1f} s (limit {hb.max_age_s:g} s)",
                )
            )
        else:
            checks.append(CheckResult(hb.topic, "ok", "publishing"))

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
