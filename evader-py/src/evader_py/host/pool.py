"""P2 — Pool per-run models and stats by version_key into cohort distributions and placement.

python -m evader_py.host.pool REPLAY_DIR [REPLAY_DIR ...] --out DIR [--versions-out DIR]
"""

from __future__ import annotations

import argparse
import json
import math
import os
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.ekf import BRINGUP_SIGMA_C_PX, PROCESS_NOISE_STD
from evader_py.host.descriptors import COMPONENT_NAMES, CONTROLLER_NAMES
from evader_py.host.manifest import UNVERSIONED_KEY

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

# Search prior for process-noise scales around the bring-up / bag value.
PROCESS_NOISE_SEARCH_SCALES = (0.25, 0.5, 1.0, 2.0, 4.0)
CAM_SIGMA_FROM_CENTROID = True


def _is_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def _flatten_numeric(
    obj: Any, prefix: str = "", *, skip_keys: set[str] | None = None
) -> dict[str, float]:
    """Flatten nested dicts of finite numbers into dotted keys, skipping opaque blobs."""
    skip = skip_keys or set()
    out: dict[str, float] = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k in skip:
                continue
            key = f"{prefix}.{k}" if prefix else str(k)
            if _is_number(v):
                out[key] = float(v)
            elif isinstance(v, dict):
                out.update(_flatten_numeric(v, key, skip_keys=skip))
    return out


def _summarize_series(run_vals: dict[str, float]) -> dict[str, Any]:
    arr = np.asarray(list(run_vals.values()), dtype=float)
    return {
        "n": int(arr.size),
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr)),
        "p50": float(np.percentile(arr, 50)),
        "p95": float(np.percentile(arr, 95)),
        "max": float(np.max(arr)),
        "runs": {rid: float(v) for rid, v in sorted(run_vals.items())},
    }


def _pool_nested_dicts(
    run_docs: list[tuple[str, dict[str, Any]]],
    *,
    skip_keys: set[str] | None = None,
) -> dict[str, Any]:
    """Pool scalar numeric leaves across ``(run_id, doc)`` pairs preserving dotted keys."""
    by_key: dict[str, dict[str, float]] = defaultdict(dict)
    for rid, doc in run_docs:
        for key, val in _flatten_numeric(doc, skip_keys=skip_keys).items():
            by_key[key][rid] = val
    return {key: _summarize_series(rvals) for key, rvals in sorted(by_key.items())}


def _compute_placement(
    run_ids: list[str],
    pooled_stats: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    """Compute descriptive per-run placement (delta, percentile, robust z) vs version cohort.

    Purely descriptive: emits no boolean verdict or pass/fail cutoff.
    """
    per_run: dict[str, dict[str, Any]] = {rid: {} for rid in run_ids}
    for stat_key, summary in sorted(pooled_stats.items()):
        runs_map: dict[str, float] = summary.get("runs") or {}
        if not runs_map:
            continue
        vals = np.asarray(list(runs_map.values()), dtype=float)
        n = int(vals.size)
        median = float(np.median(vals))
        mad = float(np.median(np.abs(vals - median)))
        std = float(np.std(vals))
        for rid, val in runs_map.items():
            delta = float(val - median)
            pct = float(np.mean(vals <= val))
            if mad > 1e-12:
                rz: float | None = float(0.67448975 * delta / mad)
            elif std > 1e-12:
                rz = float(delta / std)
            else:
                rz = 0.0
            per_run.setdefault(rid, {})[stat_key] = {
                "value": float(val),
                "cohort_n": n,
                "cohort_median": median,
                "delta_from_median": delta,
                "percentile_rank": pct,
                "robust_z": rz,
            }
    return {"runs": per_run}


def _read_json_if(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    return json.loads(path.read_text())


def _run_id_of(rdir: Path) -> str:
    manifest = _read_json_if(rdir / "manifest.json")
    if manifest and manifest.get("run_id"):
        return str(manifest["run_id"])
    source = _read_json_if(rdir / "source.json")
    if source and source.get("stamp"):
        return str(source["stamp"])
    return rdir.name


def _version_key_of(rdir: Path) -> str:
    manifest = _read_json_if(rdir / "manifest.json")
    if manifest and manifest.get("version_key"):
        return str(manifest["version_key"])
    return UNVERSIONED_KEY


def _extract_mc_params_and_noise(rdir: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    """Read MC-relevant params/noise from ``models/`` (preferred) or legacy flat JSONs."""
    est_desc = _read_json_if(rdir / "models" / "estimator.json")
    det_desc = _read_json_if(rdir / "models" / "detector.json")
    bcn_desc = _read_json_if(rdir / "models" / "beacon.json")
    if est_desc and det_desc and bcn_desc:
        ep = est_desc["params"]
        q = ep["process_noise_std"]
        init = ep["initial_std"]
        params = {
            "process_dt_s": float(ep["process_dt_s"]),
            "beacon_height_m": float(bcn_desc["params"]["beacon_height_m"]),
            "gate_px": float(ep["association"]["gate_px"]),
            "lost_after_s": float(ep["track"]["lost_after_s"]),
            "cam_sigma_px": float(ep["measurement_noise"]["cam_sigma_px"]),
            "initial_std": [
                float(init["X_m"]),
                float(init["Y_m"]),
                float(init["phi_rad"]),
                float(init["v_mps"]),
            ],
            "process_noise_std": {
                "X": float(q["X_m_per_sqrt_s"]),
                "Y": float(q["Y_m_per_sqrt_s"]),
                "phi": float(q["phi_rad_per_sqrt_s"]),
                "v": float(q["v_mps_per_sqrt_s"]),
            },
        }
        det_stat = _read_json_if(rdir / "stats" / "models" / "detector.json") or {}
        measured_std = (det_stat.get("metrics") or {}).get("centroid_residual_std_px")
        if measured_std is None:
            noise_flat = _read_json_if(rdir / "noise.json") or {}
            measured_std = noise_flat.get("centroid_std_px", det_desc["noise"]["centroid_std_px"])
        noise = {"centroid_std_px": float(measured_std)}
        return params, noise

    params = json.loads((rdir / "params.json").read_text())
    noise = json.loads((rdir / "noise.json").read_text())
    return params, noise


def _compute_mc_distributions(rdirs: list[Path]) -> dict[str, Any]:
    """Compute MC scalar parameter/noise distributions for one version cohort."""
    samples: dict[str, list[float]] = {
        key: []
        for key in (*POOL_NOISE_KEYS, *POOL_PARAM_KEYS, *INITIAL_STD_KEYS, *PROCESS_NOISE_KEYS)
    }

    for rdir in rdirs:
        params, noise = _extract_mc_params_and_noise(rdir)
        for key in POOL_NOISE_KEYS:
            samples[key].append(float(noise[key]))
        for key in POOL_PARAM_KEYS:
            if key == "cam_sigma_px":
                samples[key].append(float(params.get(key, BRINGUP_SIGMA_C_PX)))
            else:
                samples[key].append(float(params[key]))
        init_std = params["initial_std"]
        if len(init_std) != 4:
            raise ValueError(f"{rdir}: initial_std must have 4 elements")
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
    return distributions


def pool_by_version(replay_dirs: list[Path], versions_dir: Path) -> dict[str, dict[str, Any]]:  # noqa: C901
    """Group runs by ``version_key`` and write per-cohort distributions, models, stats, and placement."""
    grouped: dict[str, list[Path]] = defaultdict(list)
    for rdir in replay_dirs:
        if (rdir / "quarantine.json").is_file():
            continue
        grouped[_version_key_of(rdir)].append(rdir)

    written: dict[str, dict[str, Any]] = {}
    for vkey, rdirs in sorted(grouped.items()):
        vdir = versions_dir / vkey
        vdir.mkdir(parents=True, exist_ok=True)

        run_ids = [_run_id_of(d) for d in rdirs]
        first_manifest = _read_json_if(rdirs[0] / "manifest.json") or {}
        version_manifest = {
            "version_key": vkey,
            "n_runs": len(rdirs),
            "runs": run_ids,
            "model_key": first_manifest.get("model_key"),
            "model": first_manifest.get("model"),
            "env": first_manifest.get("env"),
            "sw": first_manifest.get("sw"),
        }
        (vdir / "manifest.json").write_text(json.dumps(version_manifest, indent=2) + "\n")

        distributions = _compute_mc_distributions(rdirs)
        (vdir / "distributions.json").write_text(json.dumps(distributions, indent=2) + "\n")

        all_placement_inputs: dict[str, dict[str, Any]] = {}

        # Pool per-component model descriptors and model stats.
        for name in COMPONENT_NAMES:
            model_docs: list[tuple[str, dict[str, Any]]] = []
            stat_docs: list[tuple[str, dict[str, Any]]] = []
            base_name: str | None = None
            for d, rid in zip(rdirs, run_ids, strict=True):
                md = _read_json_if(d / "models" / f"{name}.json")
                if md is not None:
                    base_name = base_name or md.get("base")
                    model_docs.append((rid, md))
                sd = _read_json_if(d / "stats" / "models" / f"{name}.json")
                if sd is not None:
                    base_name = base_name or sd.get("base")
                    stat_docs.append((rid, sd))

            if model_docs:
                pooled_model: dict[str, Any] = {
                    "name": name,
                    "base": base_name,
                    "is_controller": name in CONTROLLER_NAMES,
                    "n_runs": len(model_docs),
                    "params": _pool_nested_dicts(
                        [(rid, doc.get("params", {})) for rid, doc in model_docs],
                        skip_keys={"weights"},
                    ),
                }
                if name not in CONTROLLER_NAMES and any(doc.get("noise") for _, doc in model_docs):
                    pooled_model["noise"] = _pool_nested_dicts(
                        [(rid, doc.get("noise", {})) for rid, doc in model_docs],
                        skip_keys={"weights"},
                    )
                (vdir / "models").mkdir(parents=True, exist_ok=True)
                (vdir / "models" / f"{name}.json").write_text(
                    json.dumps(pooled_model, indent=2) + "\n"
                )

            if stat_docs:
                pooled_metrics = _pool_nested_dicts(
                    [(rid, doc.get("metrics", {})) for rid, doc in stat_docs]
                )
                pooled_params = _pool_nested_dicts(
                    [(rid, doc.get("params", {})) for rid, doc in stat_docs],
                    skip_keys={"weights"},
                )
                pooled_stat: dict[str, Any] = {
                    "name": name,
                    "base": base_name,
                    "n_runs": len(stat_docs),
                    "params": pooled_params,
                    "metrics": pooled_metrics,
                }
                if name not in CONTROLLER_NAMES and any(doc.get("noise") for _, doc in stat_docs):
                    pooled_stat["noise"] = _pool_nested_dicts(
                        [(rid, doc.get("noise", {})) for rid, doc in stat_docs],
                        skip_keys={"weights"},
                    )
                (vdir / "stats" / "models").mkdir(parents=True, exist_ok=True)
                (vdir / "stats" / "models" / f"{name}.json").write_text(
                    json.dumps(pooled_stat, indent=2) + "\n"
                )
                for mkey, summary in pooled_metrics.items():
                    all_placement_inputs[f"models.{name}.{mkey}"] = summary

        # Pool mission stats.
        mission_docs: list[tuple[str, dict[str, Any]]] = []
        for d, rid in zip(rdirs, run_ids, strict=True):
            ms = _read_json_if(d / "stats" / "mission.json")
            if ms is not None:
                mission_docs.append((rid, ms))
        if mission_docs:
            pooled_mission_metrics = _pool_nested_dicts(
                [(rid, doc.get("metrics", {})) for rid, doc in mission_docs]
            )
            pooled_mission = {
                "version_key": vkey,
                "n_runs": len(mission_docs),
                "metrics": pooled_mission_metrics,
            }
            (vdir / "stats").mkdir(parents=True, exist_ok=True)
            (vdir / "stats" / "mission.json").write_text(
                json.dumps(pooled_mission, indent=2) + "\n"
            )
            for mkey, summary in pooled_mission_metrics.items():
                all_placement_inputs[f"mission.{mkey}"] = summary

        placement = _compute_placement(run_ids, all_placement_inputs)
        placement["version_key"] = vkey
        (vdir / "run_placement.json").write_text(json.dumps(placement, indent=2) + "\n")
        written[vkey] = {
            "manifest": version_manifest,
            "distributions": distributions,
            "distributions_path": str((vdir / "distributions.json").resolve()),
            "version_dir": str(vdir.resolve()),
            "placement": placement,
        }

    return written


def pool_replays(
    replay_dirs: list[Path],
    out_dir: Path,
    *,
    versions_dir: Path | None = None,
) -> dict[str, Any]:
    """Pool ``replay_dirs`` grouped strictly by ``version_key``.

    Writes per-version ``versions/<version_key>/distributions.json`` (plus pooled models,
    stats, and ``run_placement.json``) and ``out_dir/cohorts.json``. When all valid runs
    share a single ``version_key``, also writes ``out_dir/distributions.json``; when
    multiple versions are present, refuses to mix them into a flat ``distributions.json``.
    """
    if not replay_dirs:
        raise ValueError("at least one REPLAY_DIR is required")

    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    out_dir.mkdir(parents=True, exist_ok=True)
    target_versions_dir = versions_dir if versions_dir is not None else out_dir.parent / "versions"
    by_version = pool_by_version(valid_dirs, target_versions_dir)

    cohorts_index = {
        vkey: {
            "n_runs": info["manifest"]["n_runs"],
            "runs": info["manifest"]["runs"],
            "version_dir": os.path.relpath(info["version_dir"], out_dir.resolve()),
            "distributions_path": os.path.relpath(info["distributions_path"], out_dir.resolve()),
        }
        for vkey, info in sorted(by_version.items())
    }
    (out_dir / "cohorts.json").write_text(json.dumps({"cohorts": cohorts_index}, indent=2) + "\n")

    flat_dist_path = out_dir / "distributions.json"
    if len(by_version) == 1:
        sole_dist = next(iter(by_version.values()))["distributions"]
        flat_dist_path.write_text(json.dumps(sole_dist, indent=2) + "\n")
        return sole_dist

    # Multiple version_keys: never leave a stale mixed flat distributions.json behind.
    flat_dist_path.unlink(missing_ok=True)
    return {vkey: info["distributions"] for vkey, info in by_version.items()}


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P2 pool."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.pool",
        description="Pool replay folders into per-version models, stats, placement, and MC distributions",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument("--out", required=True, type=Path, help="Output pool directory")
    parser.add_argument(
        "--versions-out",
        type=Path,
        default=None,
        help="Output root for versions/<version_key>/ (default: <out>/../versions when structured runs exist)",
    )
    args = parser.parse_args(argv)
    pool_replays(args.replay_dirs, args.out, versions_dir=args.versions_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
