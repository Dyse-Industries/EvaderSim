"""P2 — Pool per-run models and stats by cohort_id into cohort distributions and placement.

python -m evader_py.host.pool REPLAY_DIR [REPLAY_DIR ...] --cohorts-out DIR
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.ekf import BRINGUP_SIGMA_C_PX, PROCESS_NOISE_STD
from evader_py.host.descriptors import COMPONENT_NAMES, CONTROLLER_NAMES
from evader_py.host.replay_io import group_by_cohort
from evader_py.host.stats.fits import fit_placement_inputs, pool_fits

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

# Search candidates for process noise: these multiples of the cohort's configured value.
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
    """Compute descriptive per-run placement (delta, percentile, robust z) vs cohort.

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


def _summary(vals: list[float]) -> dict[str, Any]:
    arr = np.asarray(vals, dtype=float)
    return {
        "n": int(arr.size),
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr)),
        "p50": float(np.percentile(arr, 50)),
        "p95": float(np.percentile(arr, 95)),
        "max": float(np.max(arr)),
        "samples": [float(v) for v in vals],
    }


def _one_value(key: str, vals: list[float], rdirs: list[Path]) -> float:
    """The cohort's configured value; runs in one cohort must agree on it."""
    first = vals[0]
    for v, rdir in zip(vals, rdirs, strict=True):
        if not math.isclose(v, first, rel_tol=1e-9, abs_tol=1e-12):
            raise ValueError(f"configured {key} differs inside the cohort: {first} vs {v} ({rdir})")
    return float(first)


def _compute_mc_distributions(rdirs: list[Path]) -> dict[str, Any]:
    """Split one cohort's inputs to the MC step into measured, configured and search blocks.

    - ``measured``: values the runs measured, one sample per run (``centroid_std_px``).
    - ``configured``: the cohort's constant filter settings, one value each.
    - ``search``: candidate values the MC step searches over: process noise at
      ``PROCESS_NOISE_SEARCH_SCALES`` times the configured value, and ``cam_sigma_px`` at the
      configured value and the measured median.
    """
    measured: dict[str, list[float]] = {key: [] for key in POOL_NOISE_KEYS}
    configured_runs: dict[str, list[float]] = {
        key: [] for key in (*POOL_PARAM_KEYS, *INITIAL_STD_KEYS, *PROCESS_NOISE_KEYS)
    }

    for rdir in rdirs:
        params, noise = _extract_mc_params_and_noise(rdir)
        for key in POOL_NOISE_KEYS:
            measured[key].append(float(noise[key]))
        for key in POOL_PARAM_KEYS:
            default = BRINGUP_SIGMA_C_PX if key == "cam_sigma_px" else None
            value = params.get(key, default)
            if value is None:
                raise ValueError(f"{rdir}: missing configured {key}")
            configured_runs[key].append(float(value))
        init_std = params["initial_std"]
        if len(init_std) != 4:
            raise ValueError(f"{rdir}: initial_std must have 4 elements")
        for key, val in zip(INITIAL_STD_KEYS, init_std, strict=True):
            configured_runs[key].append(float(val))
        q = params.get("process_noise_std") or {}
        for key, name in zip(PROCESS_NOISE_KEYS, ("X", "Y", "phi", "v"), strict=True):
            configured_runs[key].append(
                float(q[name]) if name in q else float(PROCESS_NOISE_STD[name])
            )

    if not rdirs:
        raise ValueError("no runs after quarantine filter")

    configured = {key: _one_value(key, vals, rdirs) for key, vals in configured_runs.items()}
    measured_out = {key: _summary(vals) for key, vals in measured.items()}

    search: dict[str, list[float]] = {
        key: [configured[key] * float(scale) for scale in PROCESS_NOISE_SEARCH_SCALES]
        for key in PROCESS_NOISE_KEYS
    }
    cam_candidates = {configured["cam_sigma_px"]}
    if CAM_SIGMA_FROM_CENTROID:
        cam_candidates.add(measured_out["centroid_std_px"]["p50"])
    search["cam_sigma_px"] = sorted(cam_candidates)

    return {"measured": measured_out, "configured": configured, "search": search}


def pool_cohorts(replay_dirs: list[Path], cohorts_dir: Path) -> dict[str, dict[str, Any]]:
    """Group runs by ``cohort_id`` and write per-cohort distributions, models, stats, and placement."""
    valid = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    grouped = group_by_cohort(valid)

    written: dict[str, dict[str, Any]] = {}
    for cid, rdirs in grouped.items():
        cdir = cohorts_dir / cid
        cdir.mkdir(parents=True, exist_ok=True)

        run_ids = [_run_id_of(d) for d in rdirs]
        first_manifest = _read_json_if(rdirs[0] / "manifest.json") or {}
        cohort_manifest = {
            "cohort_id": cid,
            "n_runs": len(rdirs),
            "runs": run_ids,
            "model": first_manifest.get("model"),
            "env": first_manifest.get("env"),
            "sw": first_manifest.get("sw"),
        }
        (cdir / "manifest.json").write_text(json.dumps(cohort_manifest, indent=2) + "\n")

        distributions = _compute_mc_distributions(rdirs)
        (cdir / "distributions.json").write_text(json.dumps(distributions, indent=2) + "\n")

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
                (cdir / "models").mkdir(parents=True, exist_ok=True)
                (cdir / "models" / f"{name}.json").write_text(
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
                pooled_stat.update(pool_fits(stat_docs))
                (cdir / "stats" / "models").mkdir(parents=True, exist_ok=True)
                (cdir / "stats" / "models" / f"{name}.json").write_text(
                    json.dumps(pooled_stat, indent=2) + "\n"
                )
                for mkey, summary in pooled_metrics.items():
                    all_placement_inputs[f"models.{name}.{mkey}"] = summary
                all_placement_inputs.update(fit_placement_inputs(name, pooled_stat["fit"]))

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
                "cohort_id": cid,
                "n_runs": len(mission_docs),
                "metrics": pooled_mission_metrics,
            }
            (cdir / "stats").mkdir(parents=True, exist_ok=True)
            (cdir / "stats" / "mission.json").write_text(
                json.dumps(pooled_mission, indent=2) + "\n"
            )
            for mkey, summary in pooled_mission_metrics.items():
                all_placement_inputs[f"mission.{mkey}"] = summary

        placement = _compute_placement(run_ids, all_placement_inputs)
        placement["cohort_id"] = cid
        (cdir / "run_placement.json").write_text(json.dumps(placement, indent=2) + "\n")
        written[cid] = {
            "manifest": cohort_manifest,
            "distributions": distributions,
            "cohort_dir": str(cdir.resolve()),
            "placement": placement,
        }

    return written


def write_cohort_index(cohorts_dir: Path, by_cohort: dict[str, dict[str, Any]]) -> Path:
    """Write ``index.json`` beside ``cohorts_dir`` listing cohort ids and run counts."""
    index_path = cohorts_dir.parent / "index.json"
    index = {
        "cohorts": {
            cid: {
                "n_runs": info["manifest"]["n_runs"],
                "runs": info["manifest"]["runs"],
                "cohort_dir": cid,
            }
            for cid, info in sorted(by_cohort.items())
        }
    }
    index_path.write_text(json.dumps(index, indent=2) + "\n")
    return index_path


def pool_replays(replay_dirs: list[Path], cohorts_dir: Path) -> dict[str, Any]:
    """Pool ``replay_dirs`` into ``cohorts_dir/<cohort_id>/`` and refresh root ``index.json``.

    Each cohort directory receives ``distributions.json``, pooled models/stats, and
    ``run_placement.json``. Returns a map of ``cohort_id`` → distributions.
    """
    if not replay_dirs:
        raise ValueError("at least one REPLAY_DIR is required")

    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    cohorts_dir.mkdir(parents=True, exist_ok=True)
    by_cohort = pool_cohorts(valid_dirs, cohorts_dir)
    write_cohort_index(cohorts_dir, by_cohort)
    return {cid: info["distributions"] for cid, info in by_cohort.items()}


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P2 pool."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.pool",
        description="Pool replay folders into per-cohort models, stats, placement, and MC distributions",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument(
        "--cohorts-out",
        required=True,
        type=Path,
        help="Output root for cohorts/<cohort_id>/",
    )
    args = parser.parse_args(argv)
    pool_replays(args.replay_dirs, args.cohorts_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
