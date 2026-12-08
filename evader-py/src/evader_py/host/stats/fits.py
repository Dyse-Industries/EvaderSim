"""Model parameter fits for post-run analysis (P1) and cohort pooling (P2).

Each fit is a value with its standard error, the sample count and the method, so a
reader can tell a measured parameter from a declared one by reading the result
files. The fits here need no truth, so the same functions can run on a field bag.

Warnings flag a parameter whose fit is too uncertain (one run) or that varies
between runs much more than each run's own uncertainty (cohort). A warning is not
a verdict: the fit is still written and still pooled.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from typing import Any

import numpy as np

# Deliberately loose starting values (person, 2026-12-07: "a generous threshold").
# One run: warn when the standard error is more than this fraction of the value.
RELATIVE_STD_WARN = 0.5
# Cohort: warn when the between-run spread is more than this many times the
# median within-run standard error.
BETWEEN_RUN_SPREAD_WARN = 3.0
# Contiguous batches for the batch-means standard error. Samples in a run are
# correlated in time, so the plain std / sqrt(n) would understate the error.
N_BATCHES = 10
MIN_SAMPLES = 2 * N_BATCHES


def batch_mean_fit(samples: Sequence[float], method: str) -> dict[str, Any] | None:
    """Mean of ``samples`` with a batch-means standard error, or None if too few."""
    arr = np.asarray([s for s in samples if math.isfinite(s)], dtype=float)
    if arr.size < MIN_SAMPLES:
        return None
    batches = np.array_split(arr, N_BATCHES)
    means = np.array([b.mean() for b in batches])
    std = float(np.std(means, ddof=1) / math.sqrt(N_BATCHES))
    return {"value": float(arr.mean()), "std": std, "n": int(arr.size), "method": method}


def relative_std(fit: dict[str, Any]) -> float:
    """Standard error over |value|; 0 for an exact zero, inf for a noisy zero."""
    std = float(fit["std"])
    value = abs(float(fit["value"]))
    if std == 0.0:
        return 0.0
    return std / value if value > 0.0 else math.inf


def run_warnings(fits: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    """High-variance warnings for one run's fits."""
    out = []
    for name, fit in sorted(fits.items()):
        rel = relative_std(fit)
        if rel > RELATIVE_STD_WARN:
            out.append(
                {
                    "param": name,
                    "kind": "high_variance",
                    "value": fit["value"],
                    "std": fit["std"],
                    "relative_std": rel if math.isfinite(rel) else None,
                    "threshold_relative_std": RELATIVE_STD_WARN,
                }
            )
    return out


def fit_beacon(observations: Iterable[dict[str, Any]], n_leds: int) -> dict[str, dict[str, Any]]:
    """Per-LED identification rate and the unidentified-blob fraction.

    The rate for LED ``i`` is the fraction of frames with at least one identified
    blob in which LED ``i`` was identified. A dim or dead LED shows as a low rate.
    """
    per_led: list[list[float]] = [[] for _ in range(n_leds)]
    unidentified: list[float] = []
    for obs in observations:
        ids = [int(i) for i in obs.get("led_ids") or []]
        if ids:
            unidentified.append(sum(1 for i in ids if i < 0) / len(ids))
        seen = {i for i in ids if 0 <= i < n_leds}
        if not seen:
            continue
        for led in range(n_leds):
            per_led[led].append(1.0 if led in seen else 0.0)
    fits: dict[str, dict[str, Any]] = {}
    for led, samples in enumerate(per_led):
        fit = batch_mean_fit(samples, "identified frames / frames with any identified LED")
        if fit is not None:
            fits[f"led_{led}_identified_rate"] = fit
    fit = batch_mean_fit(unidentified, "unidentified blobs / blobs, per frame")
    if fit is not None:
        fits["unidentified_blob_fraction"] = fit
    return fits


def fit_estimator(estimates: Iterable[dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Measured over predicted innovation variance, from NIS per update.

    NIS divided by its degrees of freedom averages 1 when the filter's predicted
    innovation covariance matches the innovations it sees. Above 1 means the
    filter is overconfident (too little process or measurement noise).
    """
    ratios = [
        float(row["nis"]) / int(row["nis_dof"])
        for row in estimates
        if row.get("nis") is not None and int(row.get("nis_dof") or 0) > 0
    ]
    fit = batch_mean_fit(ratios, "mean NIS / dof over updates")
    if fit is None:
        return {}
    fit["expected"] = 1.0
    return {"innovation_variance_ratio": fit}


def fit_block(fits: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """The ``fit`` and ``fit_warnings`` keys for a ``stats/models/<name>.json`` file."""
    return {"fit": fits, "fit_warnings": run_warnings(fits)}


def pool_fits(run_docs: Sequence[tuple[str, dict[str, Any]]]) -> dict[str, Any]:
    """Pool each fitted parameter across runs with inverse-variance weights.

    ``run_docs`` are ``(run_id, stats doc)`` pairs. Returns ``fit`` (pooled value,
    its standard error, between-run spread, median within-run error, per-run
    values) and ``fit_warnings`` for parameters whose between-run spread is much
    larger than each run's own error.
    """
    by_param: dict[str, dict[str, dict[str, Any]]] = {}
    for rid, doc in run_docs:
        for name, fit in (doc.get("fit") or {}).items():
            by_param.setdefault(name, {})[rid] = fit

    pooled: dict[str, Any] = {}
    warnings: list[dict[str, Any]] = []
    for name, runs in sorted(by_param.items()):
        values = np.array([float(f["value"]) for f in runs.values()])
        stds = np.array([float(f["std"]) for f in runs.values()])
        entry: dict[str, Any] = {
            "n_runs": len(runs),
            "between_run_std": float(np.std(values, ddof=1)) if len(runs) > 1 else None,
            "median_within_run_std": float(np.median(stds)),
            "runs": {
                rid: {"value": f["value"], "std": f["std"]} for rid, f in sorted(runs.items())
            },
        }
        if np.all(stds > 0.0):
            weights = 1.0 / stds**2
            entry["value"] = float(np.sum(weights * values) / np.sum(weights))
            entry["std"] = float(1.0 / math.sqrt(float(np.sum(weights))))
            entry["method"] = "inverse-variance weighted mean"
        else:
            entry["value"] = float(np.mean(values))
            entry["std"] = None
            entry["method"] = "plain mean (a run has zero standard error)"
        spread = entry["between_run_std"]
        within = entry["median_within_run_std"]
        if spread is not None and spread > BETWEEN_RUN_SPREAD_WARN * within:
            warnings.append(
                {
                    "param": name,
                    "kind": "high_between_run_variance",
                    "between_run_std": spread,
                    "median_within_run_std": within,
                    "threshold_ratio": BETWEEN_RUN_SPREAD_WARN,
                }
            )
        pooled[name] = entry
    return {"fit": pooled, "fit_warnings": warnings}


def fit_placement_inputs(name: str, pooled: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Per-run fitted values keyed for ``run_placement.json``, one entry per parameter."""
    return {
        f"models.{name}.fit.{param}": {
            "runs": {rid: run["value"] for rid, run in entry["runs"].items()}
        }
        for param, entry in pooled.items()
    }
