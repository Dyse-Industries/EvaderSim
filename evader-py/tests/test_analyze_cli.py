"""``evader analyze`` takes a run folder."""

import json
import subprocess
import sys
from pathlib import Path


def test_p1_bad_bag_exits_nonzero(tmp_path: Path) -> None:
    """A closed bag that cannot be read exits nonzero and writes quarantine.json."""
    run = tmp_path / "run"
    bag_dir = run / "bad"
    bag_dir.mkdir(parents=True)
    (bag_dir / "metadata.yaml").write_text("rosbag2_bagfile_information:\n", encoding="utf-8")
    (bag_dir / "bad.mcap").write_bytes(b"")
    (run / "truth_bad.jsonl").write_text("", encoding="utf-8")
    out = tmp_path / "out"
    result = subprocess.run(
        [sys.executable, "-m", "evader_py", "analyze", "--run", str(run), "--out", str(out)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 1
    quarantine = json.loads((out / "quarantine.json").read_text(encoding="utf-8"))
    assert quarantine["status"] == 1
    assert quarantine["reason"]
