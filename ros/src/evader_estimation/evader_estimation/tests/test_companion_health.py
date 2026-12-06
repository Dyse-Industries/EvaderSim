"""Pure evaluation tests for companion health checks."""

from evader_estimation.health_checks import HeartbeatSpec, evaluate, fq_name


def test_fq_name() -> None:
    """Fully qualify a node name under its namespace."""
    assert fq_name("ugv_estimator", "/ugv") == "/ugv/ugv_estimator"
    assert fq_name("operator_bridge", "/") == "/operator_bridge"
    assert fq_name("fpv", "") == "/fpv"


def test_missing_estimator_is_error_after_grace() -> None:
    """Missing required nodes are errors once startup grace ends."""
    snap = evaluate(
        present={"/uav/beacon_detector", "/uav/goal_server"},
        ages_s={},
        grace_remaining_s=0.0,
        heartbeats=(),
        required=(("ugv_estimator", "/ugv"), ("beacon_detector", "/uav")),
    )
    assert snap.level == "error"
    by_name = {c.name: c for c in snap.checks}
    assert by_name["/ugv/ugv_estimator"].level == "error"
    assert by_name["/uav/beacon_detector"].level == "ok"


def test_missing_during_grace_is_warn() -> None:
    """Missing required nodes stay warnings during startup grace."""
    snap = evaluate(
        present=set(),
        ages_s={},
        grace_remaining_s=10.0,
        heartbeats=(),
        required=(("ugv_estimator", "/ugv"),),
    )
    assert snap.level == "warn"


def test_silent_track_status_when_estimator_up() -> None:
    """A silent heartbeat is an error when its owning node is present."""
    hb = HeartbeatSpec("/ugv/track_status", 1.0, ("ugv_estimator", "/ugv"))
    snap = evaluate(
        present={"/ugv/ugv_estimator"},
        ages_s={"/ugv/track_status": 5.0},
        grace_remaining_s=0.0,
        heartbeats=(hb,),
        required=(("ugv_estimator", "/ugv"),),
    )
    assert snap.level == "error"
    assert any(c.name == "/ugv/track_status" and c.level == "error" for c in snap.checks)


def test_heartbeat_skipped_when_owner_missing() -> None:
    """Heartbeats are skipped while the owning node is still missing."""
    hb = HeartbeatSpec("/ugv/track_status", 1.0, ("ugv_estimator", "/ugv"))
    snap = evaluate(
        present=set(),
        ages_s={"/ugv/track_status": None},
        grace_remaining_s=0.0,
        heartbeats=(hb,),
        required=(),
    )
    assert snap.level == "ok"
    assert "waiting for" in snap.checks[0].message
