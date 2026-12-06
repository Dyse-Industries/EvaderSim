"""P2 — Pool per-replay parameters and noise into cohort distributions.

python -m evader_py.host.pool REPLAY_DIR [REPLAY_DIR ...] --out DIR
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.ekf import BRINGUP_SIGMA_C_PX, PROCESS_NOISE_STD

POOL_PARAM_KEYS = (
    "process_dt_s",
    "beacon_height_m",
    "gate_px",
    "lost_after_s",
    "cam_sigma_px",
)
INITIAL_STD_KEYS = (
    "initial_std_X",
    "initial_std_Y",
    "initial_std_phi",
    "initial_std_v",
)
PROCESS_NOISE_KEYS = (
    "process_noise_std_X",
    "process_noise_std_Y",
    "process_noise_std_phi",
    "process_noise_std_v",
)
POOL_NOISE_KEYS = ("centroid_std_px",)

# Search prior for process-noise scales around the bring-up / bag value. Bags
# do not yet identify Q, so P2 expands each replay's recorded std by these
# multipliers to give P3 something to rank.
PROCESS_NOISE_SEARCH_SCALES = (0.25, 0.5, 1.0, 2.0, 4.0)

# Empirical centroid noise also seeds the cam_sigma search so R can track the
# measured residual when bag cam_sigma is still bring-up.
CAM_SIGMA_FROM_CENTROID = True


def pool_replays(replay_dirs: list[Path], out_dir: Path) -> dict[str, Any]:
    """Accumulate scalar parameter and noise samples across ``replay_dirs``."""
    if not replay_dirs:
        raise ValueError("at least one REPLAY_DIR is required")

    samples: dict[str, list[float]] = {
        key: []
        for key in (*POOL_NOISE_KEYS, *POOL_PARAM_KEYS, *INITIAL_STD_KEYS, *PROCESS_NOISE_KEYS)
    }

    for rdir in replay_dirs:
        if (rdir / "quarantine.json").is_file():
            continue
        params = json.loads((rdir / "params.json").read_text())
        noise = json.loads((rdir / "noise.json").read_text())
        for key in POOL_NOISE_KEYS:
            samples[key].append(float(noise[key]))
        for key in POOL_PARAM_KEYS:
            if key == "cam_sigma_px":
                samples[key].append(float(params.get(key, BRINGUP_SIGMA_C_PX)))
            else:
                samples[key].append(float(params[key]))
        init_std = params["initial_std"]
        if len(init_std) != 4:
            raise ValueError(f"{rdir / 'params.json'}: initial_std must have 4 elements")
        for key, val in zip(INITIAL_STD_KEYS, init_std, strict=True):
            samples[key].append(float(val))

        q = params.get("process_noise_std") or {}
        for key, name in zip(PROCESS_NOISE_KEYS, ("X", "Y", "phi", "v"), strict=True):
            base = float(q[name]) if name in q else float(PROCESS_NOISE_STD[name])
            for scale in PROCESS_NOISE_SEARCH_SCALES:
                samples[key].append(base * float(scale))

        if CAM_SIGMA_FROM_CENTROID:
            samples["cam_sigma_px"].append(float(noise["centroid_std_px"]))

    for key, vals in samples.items():
        if not vals:
            raise ValueError(f"no samples for {key} after quarantine filter")

    distributions: dict[str, Any] = {}
    for key, vals in samples.items():
        arr = np.asarray(vals, dtype=float)
        distributions[key] = {
            "n": int(arr.size),
            "mean": float(np.mean(arr)),
            "std": float(np.std(arr)),
            "p50": float(np.percentile(arr, 50)),
            "p95": float(np.percentile(arr, 95)),
            "max": float(np.max(arr)),
            "samples": [float(v) for v in vals],
        }

    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "distributions.json").write_text(json.dumps(distributions, indent=2) + "\n")
    return distributions


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P2 pool."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.pool",
        description="Pool replay folders into parameter distributions",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument("--out", required=True, type=Path, help="Output pool directory")
    args = parser.parse_args(argv)
    pool_replays(args.replay_dirs, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
