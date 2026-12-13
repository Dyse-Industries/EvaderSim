"""Row builders for the bag extractor. No bag is required."""

from types import SimpleNamespace

from evadersim_py.extract import signal_row


def _vec(x: float, y: float = 0.0, z: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(x=x, y=y, z=z)


def _quat() -> SimpleNamespace:
    return SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)


def test_odom_and_drive_rows() -> None:
    """Odom and drive commands become (t, *values) rows."""
    odom = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nanosec=500_000_000)),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=_vec(1.0, 2.0, 0.0), orientation=_quat())
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=_vec(0.4))),
    )
    name, row = signal_row("/ugv/odom", odom, 0)
    assert name == "ugv_odom"
    assert row[0] == 3.5
    assert row[1:4] == [1.0, 2.0, 0.0]
    assert row[4] == 0.0
    assert row[5] == 0.4

    drive = SimpleNamespace(active=True, steer=-0.2, throttle=0.5)
    name, row = signal_row("/ugv/drive_ff", drive, 2_000_000_000)
    assert name == "ugv_drive"
    assert row == [2.0, 1.0, -0.2, 0.5]

    stamped = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=4, nanosec=0)),
        active=True,
        steer=0.1,
        throttle=0.2,
    )
    name, row = signal_row("/ugv/drive_ff", stamped, 9_000_000_000)
    assert row[0] == 4.0


def test_unknown_topic_is_skipped() -> None:
    """Topics outside the stored set produce no row."""
    assert signal_row("/uav/bore_ir/image", SimpleNamespace(), 0) is None
