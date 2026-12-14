"""Pure evaluation tests for companion health checks."""

from evader_estimation.health_checks import REQUIRED_NODES, REQUIRED_RATES, evaluate, fq_name


def _all_present() -> set[str]:
    return {fq_name(name, namespace) for name, namespace in REQUIRED_NODES}


def _rates_ok() -> dict[str, float]:
    return dict(REQUIRED_RATES)


def test_required_nodes_are_both_goal_servers() -> None:
    """Health requires the quad and rover goal servers, and not a mission node."""
    names = set(REQUIRED_NODES)
    assert ("goal_server", "/uav") in names
    assert ("goal_server", "/ugv") in names
    assert ("mission", "/uav") not in names
    assert ("/ugv/track_status", 1.0) in REQUIRED_RATES


def test_fq_name() -> None:
    """Fully qualify a node name under its namespace."""
    assert fq_name("ugv_estimator", "/ugv") == "/ugv/ugv_estimator"
    assert fq_name("operator_bridge", "/") == "/operator_bridge"
    assert fq_name("fpv", "") == "/fpv"


def test_missing_estimator_is_error_after_grace() -> None:
    """A missing required node is an error once startup grace ends."""
    present = _all_present()
    present.remove("/ugv/ugv_estimator")
    snap = evaluate(present, _rates_ok(), grace_remaining_s=0.0)
    assert snap.level == "error"
    by_name = {c.name: c for c in snap.checks}
    assert by_name["/ugv/ugv_estimator"].level == "error"
    assert by_name["/uav/beacon_detector"].level == "ok"


def test_missing_during_grace_is_warn() -> None:
    """Missing required nodes stay warnings during startup grace."""
    snap = evaluate(set(), {}, grace_remaining_s=10.0)
    assert snap.level == "warn"


def test_slow_track_status_is_error() -> None:
    """A topic under its minimum rate is an error when grace has ended."""
    snap = evaluate(_all_present(), {"/ugv/track_status": 0.2}, grace_remaining_s=0.0)
    assert snap.level == "error"
    assert any(c.name == "/ugv/track_status" and c.level == "error" for c in snap.checks)


def test_silent_topic_is_error_on_its_own() -> None:
    """A topic that has never published fails even when every node is up."""
    snap = evaluate(_all_present(), {"/ugv/track_status": None}, grace_remaining_s=0.0)
    assert snap.level == "error"
    assert any("has not published" in c.message for c in snap.checks)


def test_nodes_and_rate_ok() -> None:
    """Health is ok only when every required node is up and every rate is met."""
    snap = evaluate(_all_present(), _rates_ok(), grace_remaining_s=0.0)
    assert snap.level == "ok"
