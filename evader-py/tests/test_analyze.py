"""Control flow of ``python -m evader_py.analyze``. Extracts stand in for bags."""

import inspect
import json
import math
from pathlib import Path

from evader_py.analyze import execute
from evader_py.analyze_bag import read_extract
from evader_py.analyze_replay import replay_consistency, replay_tracking

_PARAMS = (
    ("process_dt_s", 0.05),
    ("beacon_height_m", 0.13),
    ("gate_px", 5.0),
    ("initial_std", [0.05, 0.05, 0.02, 0.5]),
    ("lost_after_s", 0.5),
    ("steer_channel", 1),
    ("throttle_channel", 3),
    ("steer_rc", [1100, 1500, 1900, 30]),
    ("throttle_rc", [1100, 1500, 1900, 30]),
    ("steering_reversed_when_reversing", True),
)
_FOLLOW = (
    ("follow.kp", 0.5),
    ("follow.kff", 0.0),
    ("follow.kz", 0.5),
    ("follow.height_m", 20.0),
    ("follow.v_max", 10.0),
    ("follow.vz_max", 1.0),
    ("follow.k_yaw", 0.5),
    ("follow.yaw_rate_max", 1.0),
    ("follow.trail_m", [0.0, 0.0]),
)


def _dump(path: Path, rows: list[dict]) -> None:
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))


def _param(name: str, value: object, node: str = "/ugv/ugv_estimator") -> dict:
    return {"kind": "param", "node": node, "name": name, "value": value}


def _truth(t: float, east: float = 0.0, north: float = 0.0) -> dict:
    car = {
        "n": north,
        "e": east,
        "d": 0.0,
        "yaw_ned": math.pi / 2.0,
        "roll_enu": 0.0,
        "pitch_enu": 0.0,
    }
    iris = dict(car)
    iris["d"] = -15.0
    return {"sim_time": t, "car": car, "iris": iris}


def _obs(t_ns: int) -> dict:
    return {
        "kind": "obs",
        "t_ns": t_ns,
        "frame_id": "cam",
        "centroids": [],
        "led_ids": [],
        "pose_valid": True,
        "pose_xyz": [0.0, 0.0, 0.0],
        "pose_quat": [0.0, 0.0, 0.0, 1.0],
    }


def _consistency_rows(with_params: bool = True, with_obs: bool = True) -> list[dict]:
    rows = [
        {"kind": "meta", "truth": "not/a/truth/source.jsonl"},
        {
            "kind": "camera",
            "width": 640,
            "height": 480,
            "fx": 400.0,
            "fy": 400.0,
            "cx": 320.0,
            "cy": 240.0,
            "frame_id": "cam",
        },
        {
            "kind": "static",
            "child": "cam",
            "parent": "uav/base_link",
            "xyz": [0.0, 0.0, 0.0],
            "quat": [0.0, 0.0, 0.0, 1.0],
        },
        {
            "kind": "tf",
            "t_ns": 1_000_000_000,
            "xyz": [0.0, 0.0, 15.0],
            "quat": [0.0, 0.0, 0.0, 1.0],
        },
        {
            "kind": "tf",
            "t_ns": 2_000_000_000,
            "xyz": [0.0, 0.0, 15.0],
            "quat": [0.0, 0.0, 0.0, 1.0],
        },
        {"kind": "rc", "t_ns": 1_000_000_000, "channels": [1500, 1500, 1500]},
        {"kind": "odom", "t_ns": 1_000_000_000, "xyz": [0.0, 0.0, 0.0], "yaw": 0.0, "speed": 0.0},
        {"kind": "odom", "t_ns": 1_100_000_000, "xyz": [0.0, 0.0, 0.0], "yaw": 0.0, "speed": 0.0},
        {"kind": "cmd", "t_ns": 1_000_000_000, "uvw": [0.0, 0.0, 0.0, 0.0]},
    ]
    if with_obs:
        rows.extend((_obs(1_000_000_000), _obs(1_100_000_000)))
    if with_params:
        rows.extend(_param(name, value) for name, value in _PARAMS)
        rows.extend(_param(name, value, "/uav/goal_server") for name, value in _FOLLOW)
    return rows


def _report(out: Path) -> str:
    return (out / "report.md").read_text()


def test_missing_bag_stops(tmp_path: Path) -> None:
    """A bag that does not open writes the two failure files and no replay."""
    bag = tmp_path / "missing.jsonl"
    out = tmp_path / "out"
    assert execute(bag, out=out) == 1
    text = _report(out)
    assert "bag opened: FAIL" in text
    assert (out / "source.json").is_file()
    assert not (out / "replay.html").exists()


def test_missing_topic_stops(tmp_path: Path) -> None:
    """A required topic that is absent stops before parameters and the replay."""
    bag = tmp_path / "bag.jsonl"
    _dump(bag, _consistency_rows(with_obs=False))
    out = tmp_path / "out"
    assert execute(bag, out=out) == 1
    text = _report(out)
    assert "topics present: FAIL" in text
    assert "/uav/beacon/observation" in text
    assert "parameters resolved" not in text
    assert not (out / "replay.html").exists()


def test_missing_parameter_stops(tmp_path: Path) -> None:
    """A required parameter that neither the bag nor the yaml has is a failure."""
    bag = tmp_path / "bag.jsonl"
    rows = [row for row in _consistency_rows() if row.get("name") != "gate_px"]
    _dump(bag, rows)
    out = tmp_path / "out"
    assert execute(bag, out=out) == 1
    assert "missing gate_px" in _report(out)
    assert not (out / "replay.html").exists()


def test_yaml_overlay_and_unreadable_yaml(tmp_path: Path) -> None:
    """The yaml replaces one key. A yaml that does not read does not fall back to the bag."""
    bag = tmp_path / "bag.jsonl"
    _dump(bag, _consistency_rows())
    overlay = tmp_path / "overlay.yaml"
    overlay.write_text("process_dt_s: 0.1\nnot_a_key: 3\n")
    out = tmp_path / "out"
    assert execute(bag, params_path=overlay, out=out) == 0
    text = _report(out)
    assert "| `process_dt_s` | 0.1 | yaml |" in text
    assert "| `gate_px` | 5 | bag |" in text
    assert "`not_a_key`" in text
    bad = tmp_path / "bad.yaml"
    bad.write_text("[\n")
    failed = tmp_path / "failed"
    assert execute(bag, params_path=bad, out=failed) == 1
    failed_text = _report(failed)
    assert "parameter file does not read" in failed_text
    assert "parameters resolved: PASS" not in failed_text
    assert not (failed / "replay.html").exists()


def test_truth_file_does_not_fall_through(tmp_path: Path) -> None:
    """``--truth`` is the only source. A missing file does not use the sibling."""
    bag = tmp_path / "2026-01-02_03-04-05_sim_session_0.jsonl"
    _dump(bag, _consistency_rows())
    sibling = tmp_path / "truth_2026-01-02_03-04-05.jsonl"
    _dump(sibling, [_truth(0.0), _truth(2.0)])
    out = tmp_path / "out"
    missing = tmp_path / "absent.jsonl"
    assert execute(bag, truth_path=missing, out=out) == 1
    text = _report(out)
    assert "truth file: FAIL" in text
    assert "absent.jsonl" in text
    assert "sibling" not in text
    assert not (out / "replay.html").exists()


def test_bag_truth_and_sibling_and_corrupt_sibling(tmp_path: Path) -> None:
    """Bag truth wins. A sibling that exists and does not parse does not skip to truth.jsonl."""
    bag = tmp_path / "bag.jsonl"
    rows = _consistency_rows()
    rows.extend({**_truth(t), "kind": "truth"} for t in (0.0, 2.0))
    _dump(bag, rows)
    out = tmp_path / "from-bag"
    assert execute(bag, out=out) == 0
    assert "bag extract" in _report(out)
    stamped = tmp_path / "2026-01-02_03-04-05_sim_session_0.jsonl"
    _dump(stamped, _consistency_rows())
    (tmp_path / "truth_2026-01-02_03-04-05.jsonl").write_text("{")
    _dump(tmp_path / "truth.jsonl", [_truth(0.0), _truth(2.0)])
    failed = tmp_path / "failed"
    assert execute(stamped, out=failed) == 1
    text = _report(failed)
    assert "truth_2026-01-02_03-04-05.jsonl" in text
    assert "does not read" in text
    assert not (failed / "replay.html").exists()
    (tmp_path / "truth_2026-01-02_03-04-05.jsonl").write_text(
        "".join(json.dumps(_truth(t)) + "\n" for t in (0.0, 2.0))
    )
    sibling_out = tmp_path / "sibling"
    assert execute(stamped, out=sibling_out) == 0
    assert "sibling `" in _report(sibling_out)


def test_truth_skips_a_sample_with_no_car(tmp_path: Path) -> None:
    """One iris-only sample does not reject a file whose other rows are complete."""
    bag = tmp_path / "bag.jsonl"
    _dump(bag, _consistency_rows())
    iris = _truth(0.0)["iris"]
    truth = tmp_path / "truth.jsonl"
    _dump(truth, [{"sim_time": 0.0, "iris": iris}, _truth(0.0), _truth(2.0)])
    out = tmp_path / "out"
    assert execute(bag, truth_path=truth, out=out) == 0
    held = [json.loads(line) for line in (out / "truth.jsonl").read_text().splitlines()]
    assert len(held) == 2
    assert all("car" in row for row in held)


def test_no_truth_still_replays(tmp_path: Path) -> None:
    """No truth is not a failure. The replay runs and the report does not quote NEES."""
    bag = tmp_path / "bag.jsonl"
    _dump(bag, _consistency_rows())
    out = tmp_path / "out"
    assert execute(bag, out=out) == 0
    text = _report(out)
    assert "\nnone\n" in text
    assert "NEES" not in text
    assert (out / "replay.html").is_file()
    assert not (out / "truth.jsonl").exists()
    assert "FAIL" not in text


def test_replay_is_not_given_truth(tmp_path: Path) -> None:
    """The replay functions take the messages and the parameters."""
    assert "truth" not in inspect.signature(replay_consistency).parameters
    assert "truth" not in inspect.signature(replay_tracking).parameters
    bag = tmp_path / "bag.jsonl"
    rows = _consistency_rows()
    rows.append({"kind": "truth", **_truth(0.0)})
    _dump(bag, rows)
    data = read_extract(bag)
    assert data.pop("truth")
    record = replay_consistency(data, dict(_PARAMS))
    assert len(record["rows"]) == 2


def test_consistency_artifacts(tmp_path: Path) -> None:
    """A two-frame extract with truth writes the shared artifact set."""
    bag = tmp_path / "session.jsonl"
    rows = _consistency_rows()
    rows.extend({**_truth(t), "kind": "truth"} for t in (0.0, 2.0))
    _dump(bag, rows)
    out = tmp_path / "out"
    out.mkdir()
    (out / "stale.txt").write_text("old")
    assert execute(bag, out=out) == 0
    assert not (out / "stale.txt").exists()
    for name in (
        "source.json",
        "truth.jsonl",
        "plan.png",
        "traces.png",
        "tracking.png",
        "replay.html",
        "report.md",
    ):
        assert (out / name).is_file(), name
    text = _report(out)
    assert "bag opened: PASS" in text
    assert "topics present: PASS" in text
    assert "parameters resolved: PASS" in text
    assert "## Consistency" in text
    assert "## Tracking" in text
    assert "NEES" in text
    assert "horizontal error rms" in text
    assert "FAIL" not in text
    source = json.loads((out / "source.json").read_text())
    assert source["name"] == "session.jsonl"
    assert "pipeline" not in source
    page = (out / "replay.html").read_text()
    assert "Tracking path" in page
    assert "Horizontal gap" in page
    assert "Lock lost" in page
    assert "plan.png" not in page
    assert "Car filter replay" in page
    assert "viewing setpoint" in page


def test_tracking_shares_the_consistency_page(tmp_path: Path) -> None:
    """Tracking numbers sit in the same folder and on the filter replay page."""
    bag = tmp_path / "track.jsonl"
    rows = _consistency_rows()
    rows.append(
        {"kind": "odom", "t_ns": 2_000_000_000, "xyz": [1.0, 0.0, 0.0], "yaw": 0.0, "speed": 1.0}
    )
    rows.append(_obs(2_000_000_000))
    rows.extend({**_truth(t, east=0.0), "kind": "truth"} for t in (0.0, 3.0))
    _dump(bag, rows)
    out = tmp_path / "out"
    assert execute(bag, out=out) == 0
    text = _report(out)
    assert "horizontal error rms" in text
    assert "command toward the setpoint, horizontal" in text
    assert "NEES" in text
    assert "PASS" in text
    assert "m: PASS" not in text
    assert "FAIL" not in text
    assert "Residual is not a bag quantity." in text
    page = (out / "replay.html").read_text()
    assert "Tracking path" in page
    start = page.index("const D=") + len("const D=")
    data = json.loads(page[start : page.index(";\nconst L", start)])
    steps = data["seeds"][0]["steps"]
    assert steps[0]["started"] is True
    assert any(step["started"] for step in steps[1:])
