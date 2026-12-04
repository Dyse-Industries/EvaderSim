#!/usr/bin/env python
"""Sweep the host scenario runner over noise, initial covariance, gate and setup.

    python scripts/estimator_sweep.py --groups all --out ../sim/results/analysis/sweep

Each case is one ``evader_py.scenario.run_set`` with 20 seeds on the ideal
model. Writes ``cases.json`` (one row per case) next to the run folders.
Statistics only; no verdicts.
"""

import argparse
import json
import logging
import sys
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from evader_py.scenario import Config, run_set

log = logging.getLogger(__name__)

BASE = Config(profile="slalom", runs=20)


def pos_std(i: float) -> tuple[float, float, float, float]:
    """Initial std triple scaled from one position std."""
    return (i, i, 0.5 * i, i)


GROUPS = {
    "profiles": [
        (f"profile {p}", replace(BASE, profile=p))
        for p in ("straight", "constant_turn", "slalom", "throttle_steps", "stop_and_go")
    ],
    "centroid_noise": [
        (f"centroid noise {n} px, filter assumes 0.3", replace(BASE, centroid_std_px=n))
        for n in (0.3, 1.0, 2.0, 4.0)
    ]
    + [
        (
            f"centroid noise {n} px, filter assumes {n}",
            replace(BASE, centroid_std_px=n, filter_centroid_std_px=n),
        )
        for n in (1.0, 2.0, 4.0)
    ],
    "initial_error": [
        (f"initial std {int(i * 100)} cm, gate 5 px", replace(BASE, initial_std=pos_std(i)))
        for i in (0.01, 0.02, 0.05, 0.10, 0.30)
    ],
    "gate": [
        (
            f"initial std {int(i * 100)} cm, gate {g} px",
            replace(BASE, initial_std=pos_std(i), gate_px=g),
        )
        for i in (0.05, 0.30)
        for g in (10.0, 20.0, 40.0)
    ],
    "disturbance": [
        (f"command disturbance std {d}", replace(BASE, command_noise=(d, d)))
        for d in (0.01, 0.03, 0.1)
    ],
    "detector": [
        ("LED drop 10%", replace(BASE, led_drop_probability=0.1)),
        ("LED drop 30%", replace(BASE, led_drop_probability=0.3)),
        ("false centroids 0.5 per frame", replace(BASE, false_centroids_per_frame=0.5)),
        ("false centroids 2 per frame", replace(BASE, false_centroids_per_frame=2.0)),
    ],
    "camera_pose": [
        (f"camera tilt bias std {d} deg", replace(BASE, nav_attitude_bias_std_rad=np.radians(d)))
        for d in (0.1, 0.5, 1.0)
    ]
    + [
        (
            f"camera attitude noise {d} deg per frame",
            replace(BASE, nav_attitude_noise_rad=np.radians(d)),
        )
        for d in (0.1, 0.5)
    ]
    + [
        (
            f"camera position noise {int(d * 100)} cm per frame",
            replace(BASE, nav_position_noise_m=d),
        )
        for d in (0.02, 0.1)
    ],
    "mitigation": [
        ("camera position noise 2 mm per frame", replace(BASE, nav_position_noise_m=0.002)),
        (
            "camera attitude noise 0.01 deg per frame",
            replace(BASE, nav_attitude_noise_rad=np.radians(0.01)),
        ),
        (
            "2 cm camera noise, filter assumes 2 px, gate 20 px",
            replace(BASE, nav_position_noise_m=0.02, filter_centroid_std_px=2.0, gate_px=20.0),
        ),
        (
            "0.1 deg attitude noise, filter assumes 2 px, gate 20 px",
            replace(
                BASE,
                nav_attitude_noise_rad=np.radians(0.1),
                filter_centroid_std_px=2.0,
                gate_px=20.0,
            ),
        ),
        (
            "disturbance 0.03, filter assumes 2 px, gate 20 px",
            replace(BASE, command_noise=(0.03, 0.03), filter_centroid_std_px=2.0, gate_px=20.0),
        ),
    ],
    "geometry": [(f"quad height {h} m", replace(BASE, quad_height_m=h)) for h in (8.0, 25.0, 40.0)]
    + [
        ("follow user", replace(BASE, user="follow")),
        ("follow user, quad lag 0.2 s", replace(BASE, user="follow", quad_tau_s=0.2)),
        ("follow user, quad lag 2 s", replace(BASE, user="follow", quad_tau_s=2.0)),
        (
            "follow user, tilt bias std 0.1 deg",
            replace(BASE, user="follow", nav_attitude_bias_std_rad=np.radians(0.1)),
        ),
    ],
}


def case_row(label: str, group: str, config: Config, folder: str) -> dict[str, Any]:
    """One cases.json row from a finished run folder."""
    folder_path = Path(folder)
    with (folder_path / "consistency.json").open() as f:
        s = json.load(f)
    reported, actual = [], []
    for seed in sorted(folder_path.glob("seed_*")):
        with (seed / "filter" / "estimates.jsonl").open() as estimates:
            est = [json.loads(line) for line in estimates]
        with (seed / "joined.jsonl").open() as joined_file:
            joined = [json.loads(line) for line in joined_file]
        cov = np.array(est[-1]["covariance"])
        reported.append(np.sqrt(cov[0, 0] + cov[1, 1]))
        actual.append(np.hypot(*joined[-1]["error"][:2]))
    nees = np.array(s["nees"]["per_dof"], dtype=float)
    nis = np.array(s["nis"]["per_dof"], dtype=float)
    return {
        "group": group,
        "case": label,
        "folder": folder_path.name,
        "nees_inside": s["nees"]["fraction_inside"],
        "nees_per_dof_median": float(np.nanmedian(nees)),
        "nis_inside": s["nis"]["fraction_inside"],
        "nis_per_dof_median": float(np.nanmedian(nis)),
        "seeds_wrong_pair": s["seeds_with_wrong_pair"],
        "runs": s["runs"],
        "paired_frames": s["frames_with_pairs"],
        "steps_total": s["steps_total"],
        "position_rms_m": s["position_error_rms_m"],
        "heading_rms_rad": s["heading_error_rms_rad"],
        "final_reported_std_m": float(np.median(reported)),
        "final_actual_rms_m": float(np.sqrt(np.mean(np.square(actual)))),
        "nees_trace": [None if not np.isfinite(v) else round(float(v), 4) for v in nees],
        "nis_trace": [None if not np.isfinite(v) else round(float(v), 4) for v in nis],
        "band_low": s["nees"]["band_low_per_dof"][-1],
        "band_high": s["nees"]["band_high_per_dof"][-1],
    }


def main() -> None:
    """Run the selected groups and write cases.json next to the run folders."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser()
    ap.add_argument("--groups", nargs="+", default=["all"])
    ap.add_argument(
        "--out",
        default=str(
            Path(__file__).resolve().parent.parent.parent / "sim" / "results" / "analysis" / "sweep"
        ),
    )
    a = ap.parse_args()
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    path = out / "cases.json"
    if path.exists():
        with path.open() as f:
            rows = json.load(f)
    else:
        rows = []
    groups = list(GROUPS) if a.groups == ["all"] else a.groups
    for g in groups:
        rows = [r for r in rows if r["group"] != g]
        for label, config in GROUPS[g]:
            folder = run_set(config, str(out))
            rows.append(case_row(label, g, config, folder))
            r = rows[-1]
            log.info(
                f"{label:45s} NEES in {r['nees_inside']:.0%}  med {r['nees_per_dof_median']:.2f}  "
                f"NIS in {r['nis_inside']:.0%}  wrong {r['seeds_wrong_pair']}/{r['runs']}  "
                f"pos rms {r['position_rms_m'] * 100:.2f} cm  final std {r['final_reported_std_m'] * 100:.2f} vs {r['final_actual_rms_m'] * 100:.2f} cm",
            )
        with path.open("w") as f:
            json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
