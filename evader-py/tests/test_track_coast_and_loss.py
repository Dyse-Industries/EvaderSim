"""Layer 1 of the track coast and loss tests (documentation/estimation/track-coast-and-loss-test-proposal.md).

The rover filter (``evader_py.estimation.ekf``) on synthetic sequences built by
``track_sequences``: noisy and partial-LED frames, high-residual recovery, coasting on
RC only, and multi-seed NIS and error invariants. Every case writes a log
(``$EVADER_TEST_LOG_DIR`` or ``sim/results/tests/track_coast/<case>.json``) that
``analysis/notebooks/estimator.ipynb`` plots.

These are ideal-model checks: the truth rover is the filter's own model with process
noise matched to ``ekf.PROCESS_NOISE_STD``. A pass says the filter meets its own
assumptions on these sequences, nothing about the Gazebo or field rover.

``POSITION_RMS_PLACEHOLDER_M`` is the sim test plan's 0.1 m placeholder. The real bound
comes from the sizing analysis.
"""

from __future__ import annotations

from functools import cache

import numpy as np
import pytest
import track_sequences as ts

from evader_py.host.stats import consistency

pytestmark = pytest.mark.multi_seed

POSITION_RMS_PLACEHOLDER_M = 0.1  # placeholder, not a requirement
Z_MAX = 4.0  # error beyond 4 filter standard deviations counts as inconsistent
NOISE_SIGMAS_PX = (2.0, 3.5, 5.0)
COAST_PROFILES = ("straight", "constant_turn", "throttle_steps")
LOCK_BEFORE_COAST_S = 2.0
COAST_S = 5.0
# Consistent coast horizon. With the heading process noise at 0.1 rad/sqrt(s) (2026-12-08
# tuning), the run-average NEES of the Q-matched truth leaves the 99% band after about 2.8 s
# of a straight or throttle-step coast and about 3.4 s of a held turn. With 0.02 the straight
# coasts stayed inside for 5 s and the turn left after about 1.8 s.
CONSISTENT_COAST_S = 2.5
SEEDS_FEW = list(range(5))
SEEDS_MANY = list(range(10))


def _z(rows: list[ts.Row]) -> np.ndarray:
    """|error| / filter std per step and name."""
    return np.abs(ts.errors(rows)) / np.array([r.std for r in rows])


def _position(rows: list[ts.Row]) -> np.ndarray:
    e = ts.errors(rows)
    return np.hypot(e[:, 0], e[:, 1])


def _nis_band(rows: list[ts.Row], confidence: float = 0.99) -> tuple[float, float, float]:
    """Sum of NIS over sum of dof, and the chi-square band on that ratio."""
    nis = sum(r.nis for r in rows if r.nis is not None)
    dof = sum(r.nis_dof for r in rows if r.nis is not None)
    band = consistency.average_band(dof, 1, confidence)
    return nis / dof, band.low / dof, band.high / dof


# ---------------------------------------------------------------- noisy and partial-LED frames


@cache
def _noisy(sigma_px: float) -> list[list[ts.Row]]:
    setup = ts.Setup(
        duration_s=6.0,
        centroid_std_px=sigma_px,
        partial_probability=0.3,
        outlier_probability=0.2,
    )
    runs = ts.many(ts.run, setup, SEEDS_FEW)
    rows = [r for run in runs for r in run]
    ratio, low, high = _nis_band(rows)
    unlabeled = [r for r in rows if r.blobs and not r.labeled]
    checks = {
        "nis_per_dof": ratio,
        "nis_band_99": [low, high],
        "position_rms_m": float(
            np.sqrt(np.mean(np.concatenate([_position(x) for x in runs]) ** 2))
        ),
        "frames_z_over_4": int(sum((_z(x) > Z_MAX).any(axis=1).sum() for x in runs)),
        "frames": len(rows),
        "outliers_paired": sum(r.outlier_paired for r in rows),
        "unlabeled_frames": len(unlabeled),
        "unlabeled_frames_with_wrong_pair": sum(r.wrong_pairs > 0 for r in unlabeled),
        "labeled_wrong_pairs": sum(r.wrong_pairs for r in rows if r.labeled),
    }
    ts.write_log(f"noisy_partial_sigma_{sigma_px:g}px", setup, SEEDS_FEW, runs, checks)
    return runs


@pytest.mark.parametrize("sigma_px", NOISE_SIGMAS_PX)
def test_noisy_partial_frames_keep_the_estimate_bounded(sigma_px: float) -> None:
    """2-5 px centroid noise, 30% partial frames (2-3 LEDs, no ids), 20% near-gate outliers."""
    runs = _noisy(sigma_px)
    for rows in runs:
        std = np.array([r.std for r in rows])
        assert np.isfinite(std).all()
        assert (std[:, 3] > 0.0).all()
        assert std[:, 3].max() <= ts.Setup().initial_std[3] + 1e-9  # v variance never blows up
        if sigma_px <= ts.Setup().filter_sigma_px:  # above it the filter's R is too small
            assert np.mean((_z(rows) > Z_MAX).any(axis=1)) <= 0.01
    pos = np.concatenate([_position(rows) for rows in runs])
    assert np.sqrt(np.mean(pos**2)) <= POSITION_RMS_PLACEHOLDER_M


@pytest.mark.parametrize("sigma_px", NOISE_SIGMAS_PX)
def test_outliers_outside_the_gate_are_never_paired(sigma_px: float) -> None:
    """A false centroid 1.05-1.5 gate widths from every predicted LED never enters an update."""
    runs = _noisy(sigma_px)
    outliers = sum(r.outlier for rows in runs for r in rows)
    assert outliers > 0
    assert not any(r.outlier_paired for rows in runs for r in rows)


def test_nis_tracks_the_true_centroid_noise() -> None:
    """Below the filter's cam_sigma_px the NIS is under its band; above it, over the band."""
    for sigma_px in NOISE_SIGMAS_PX:
        ratio, _low, high = _nis_band([r for rows in _noisy(sigma_px) for r in rows])
        if sigma_px < ts.Setup().filter_sigma_px:
            assert ratio < high
        else:
            assert ratio > high


# ---------------------------------------------------------------- high-residual recovery

SPIKE = (3.0, 3.2)  # six frames
RECOVERY_S = 2.0
RECOVERY_CASES = {
    "spike_labeled": {"spike": (SPIKE,), "spike_labeled": True},
    "spike_unlabeled": {"spike": (SPIKE,), "spike_labeled": False},
    "brief_coast": {"coast": ((3.0, 4.0),)},
}


@cache
def _recovery(case: str) -> list[list[ts.Row]]:
    setup = ts.Setup(duration_s=7.0, **RECOVERY_CASES[case])
    runs = ts.many(ts.run, setup, SEEDS_FEW)
    end = max(w[1] for w in (*setup.spike, *setup.coast))
    checks = {
        "window_end_s": end,
        "peak_position_error_m": [float(_position(rows).max()) for rows in runs],
        "position_error_after_recovery_m": [
            float(_position(rows)[_index(rows, end + RECOVERY_S)]) for rows in runs
        ],
        "first_spike_nis_per_dof": [
            next((r.nis / r.nis_dof for r in rows if r.kind == ts.SPIKE and r.nis), None)
            for rows in runs
        ],
    }
    ts.write_log(f"recovery_{case}", setup, SEEDS_FEW, runs, checks)
    return runs


def _index(rows: list[ts.Row], t: float) -> int:
    return int(np.searchsorted([r.t for r in rows], t))


@pytest.mark.parametrize("case", sorted(RECOVERY_CASES))
def test_filter_reconverges_after_high_residuals(case: str) -> None:
    """After a 15-30 px spike or a 1 s gap, clean frames pull the estimate back to truth."""
    runs = _recovery(case)
    window = (*RECOVERY_CASES[case].get("spike", ()), *RECOVERY_CASES[case].get("coast", ()))
    end = max(w[1] for w in window)
    for rows in runs:
        after = [r for r in rows if r.t >= end]
        assert after[0].pairs > 0  # the first clean frame associates again (not frozen)
        assert all(r.pairs > 0 for r in after if r.labeled)
        settled = rows[_index(rows, end + RECOVERY_S) :]
        assert (_z(settled) <= Z_MAX).all()
        assert _position(settled).max() <= POSITION_RMS_PLACEHOLDER_M


def test_a_labeled_spike_shows_in_nis() -> None:
    """A whole-frame 15-30 px shift with LED ids is applied (no gate), and its NIS is far out."""
    for rows in _recovery("spike_labeled"):
        first = next(r for r in rows if r.kind == ts.SPIKE)
        assert first.pairs > 0
        assert first.nis > consistency.chi2_quantile(0.99, first.nis_dof)


# ---------------------------------------------------------------- coasting on RC only


@cache
def _coast(profile: str) -> list[list[ts.Row]]:
    setup = ts.Setup(
        profile=profile,
        duration_s=LOCK_BEFORE_COAST_S + COAST_S,
        coast=((LOCK_BEFORE_COAST_S, LOCK_BEFORE_COAST_S + COAST_S + 1.0),),
    )
    runs = ts.many(ts.run, setup, SEEDS_MANY)
    coast = [[r for r in rows if r.kind == ts.COAST] for rows in runs]
    nees = np.array([[r.nees for r in rows] for rows in coast]).mean(axis=0)
    band = consistency.average_band(4, len(SEEDS_MANY), 0.99)
    over = np.flatnonzero(nees > band.high)
    checks = {
        "coast_s": COAST_S,
        "max_drift_m": float(max(_position(rows).max() for rows in coast)),
        "final_drift_m": [float(_position(rows)[-1]) for rows in coast],
        "final_position_std_m": [float(np.hypot(*rows[-1].std[:2])) for rows in coast],
        "nees_band_99": [band.low, band.high],
        "first_coast_s_over_nees_band": None
        if over.size == 0
        else float(coast[0][over[0]].t - LOCK_BEFORE_COAST_S),
    }
    ts.write_log(f"coast_{profile}", setup, SEEDS_MANY, runs, checks)
    return coast


@pytest.mark.parametrize("profile", COAST_PROFILES)
def test_coast_covariance_grows_and_the_estimate_moves(profile: str) -> None:
    """5 s without frames: the covariance only grows and the estimate keeps moving on RC."""
    for rows in _coast(profile):
        assert len(rows) >= round(COAST_S / ts.Setup().dt)
        assert (np.diff([r.logdet for r in rows]) > 0.0).all()
        assert (np.diff([r.std[3] for r in rows]) > 0.0).all()
        mean = np.array([r.mean for r in rows])
        step = np.hypot(*np.diff(mean[:, :2], axis=0).T)
        moving = np.array([r.mean[3] for r in rows[1:]]) > 0.2
        assert (step[moving] > 0.0).all()


def _consistent_steps() -> int:
    return round(CONSISTENT_COAST_S / ts.Setup().dt)


@pytest.mark.parametrize("profile", COAST_PROFILES)
def test_coast_drift_stays_inside_the_filter_std(profile: str) -> None:
    """Coasted position and heading error inside 4 filter std for the first 2.5 s."""
    steps = _consistent_steps()
    for rows in _coast(profile):
        assert (_z(rows[:steps])[:, :3] <= Z_MAX).all()


@pytest.mark.parametrize("profile", COAST_PROFILES)
def test_coast_nees_not_overconfident(profile: str) -> None:
    """Run-average NEES under the 99% band's top for the first 2.5 s of the coast."""
    steps = _consistent_steps()
    nees = np.array([[r.nees for r in rows[:steps]] for rows in _coast(profile)]).mean(axis=0)
    band = consistency.average_band(4, len(_coast(profile)), 0.99)
    assert (nees <= band.high).all()


# ---------------------------------------------------------------- multi-seed invariants

INVARIANT_PROFILES = ("straight", "constant_turn", "slalom")
INVARIANT_COAST = (3.0, 4.0)


@cache
def _invariants(profile: str) -> list[list[ts.Row]]:
    setup = ts.Setup(profile=profile, duration_s=6.0, coast=(INVARIANT_COAST,))
    runs = ts.many(ts.run, setup, SEEDS_MANY)
    rows = [r for run in runs for r in run]
    ratio, low, high = _nis_band(rows)
    pos = np.concatenate([_position(run) for run in runs])
    coast_drift = [float(_position([r for r in run if r.kind == ts.COAST]).max()) for run in runs]
    nees = np.array([[r.nees for r in run] for run in runs]).mean(axis=0)
    band = consistency.average_band(4, len(SEEDS_MANY), 0.99)
    checks = {
        "nis_per_dof": ratio,
        "nis_band_99": [low, high],
        "position_rms_m": float(np.sqrt(np.mean(pos**2))),
        "max_coast_drift_m": max(coast_drift),
        "nees_band_99": [band.low, band.high],
        "nees_fraction_inside": float(np.mean((nees >= band.low) & (nees <= band.high))),
    }
    ts.write_log(f"invariants_{profile}", setup, SEEDS_MANY, runs, checks)
    return runs


@pytest.mark.parametrize("profile", INVARIANT_PROFILES)
def test_multi_seed_nis_inside_the_chi_square_band(profile: str) -> None:
    """With matched centroid and process noise, the pooled NIS/dof is in the 99% band."""
    ratio, low, high = _nis_band([r for run in _invariants(profile) for r in run])
    assert low <= ratio <= high


@pytest.mark.parametrize("profile", INVARIANT_PROFILES)
def test_multi_seed_nees_inside_the_band(profile: str) -> None:
    """Run-average NEES (10 seeds, 4 dof) is in the 99% band on at least 95% of steps."""
    runs = _invariants(profile)
    nees = np.array([[r.nees for r in run] for run in runs]).mean(axis=0)
    band = consistency.average_band(4, len(runs), 0.99)
    assert np.mean((nees >= band.low) & (nees <= band.high)) >= 0.95


@pytest.mark.parametrize("profile", INVARIANT_PROFILES)
def test_multi_seed_error_and_coast_drift(profile: str) -> None:
    """Position RMS under the placeholder; the 1 s coast drift inside 4 filter std."""
    runs = _invariants(profile)
    pos = np.concatenate([_position(run) for run in runs])
    assert np.sqrt(np.mean(pos**2)) <= POSITION_RMS_PLACEHOLDER_M
    for run in runs:
        coast = [r for r in run if r.kind == ts.COAST]
        assert (_z(coast)[:, :2] <= Z_MAX).all()
