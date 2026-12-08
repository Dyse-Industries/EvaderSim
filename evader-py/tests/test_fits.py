"""Model parameter fits: per-run values, high-variance warnings, and cohort pooling."""

from __future__ import annotations

import math

import numpy as np

from evader_py.host.stats.fits import (
    BETWEEN_RUN_SPREAD_WARN,
    MIN_SAMPLES,
    fit_beacon,
    fit_block,
    fit_estimator,
    fit_placement_inputs,
    pool_fits,
)


def _obs(ids: list[int]) -> dict:
    return {"centroids": [[0.0, 0.0]] * len(ids), "led_ids": ids}


def test_beacon_rate_shows_a_missing_led() -> None:
    """LED 3 is identified in half the frames; the others in every frame."""
    frames = [_obs([0, 1, 2, 3] if i % 2 else [0, 1, 2]) for i in range(200)]
    fits = fit_beacon(frames, n_leds=4)
    assert fits["led_0_identified_rate"]["value"] == 1.0
    assert fits["led_0_identified_rate"]["std"] == 0.0
    assert math.isclose(fits["led_3_identified_rate"]["value"], 0.5)
    assert fits["unidentified_blob_fraction"]["value"] == 0.0


def test_beacon_skips_frames_with_no_identified_led() -> None:
    """Frames without an identified LED do not count against any LED."""
    frames = [_obs([0, 1, 2, 3]) for _ in range(100)] + [_obs([-1, -1]) for _ in range(100)]
    fits = fit_beacon(frames, n_leds=4)
    assert fits["led_2_identified_rate"]["value"] == 1.0
    assert fits["led_2_identified_rate"]["n"] == 100
    assert math.isclose(fits["unidentified_blob_fraction"]["value"], 0.5)


def test_too_few_samples_gives_no_fit() -> None:
    """Below the batch-means minimum a parameter is left out, not guessed."""
    assert fit_beacon([_obs([0])] * (MIN_SAMPLES - 1), n_leds=1) == {}
    assert fit_estimator([]) == {}


def test_estimator_ratio_matches_planted_scale() -> None:
    """NIS drawn with variance scaled by 4 gives a ratio near 4."""
    rng = np.random.default_rng(0)
    dof = 8
    rows = [{"nis": float(4.0 * rng.chisquare(dof)), "nis_dof": dof} for _ in range(2000)] + [
        {"nis": None, "nis_dof": 0}
    ]
    fit = fit_estimator(rows)["innovation_variance_ratio"]
    assert abs(fit["value"] - 4.0) < 4 * fit["std"]
    assert fit["expected"] == 1.0
    assert fit["n"] == 2000


def test_run_warning_on_high_relative_error() -> None:
    """A fit whose standard error is over half its value raises a warning."""
    block = fit_block(
        {
            "noisy": {"value": 1.0, "std": 0.6, "n": 50, "method": "m"},
            "tight": {"value": 1.0, "std": 0.1, "n": 50, "method": "m"},
            "dead_led": {"value": 0.0, "std": 0.0, "n": 50, "method": "m"},
        }
    )
    assert [w["param"] for w in block["fit_warnings"]] == ["noisy"]


def test_pool_weights_and_between_run_warning() -> None:
    """Inverse-variance pooling, and a warning when runs disagree beyond their errors."""
    docs = [
        ("a", {"fit": {"p": {"value": 1.0, "std": 0.1}, "q": {"value": 1.0, "std": 0.1}}}),
        ("b", {"fit": {"p": {"value": 1.05, "std": 0.2}, "q": {"value": 3.0, "std": 0.1}}}),
    ]
    out = pool_fits(docs)
    p = out["fit"]["p"]
    assert math.isclose(p["value"], (1.0 / 0.01 + 1.05 / 0.04) / (1 / 0.01 + 1 / 0.04))
    assert out["fit"]["q"]["between_run_std"] > BETWEEN_RUN_SPREAD_WARN * 0.1
    assert [w["param"] for w in out["fit_warnings"]] == ["q"]
    placement = fit_placement_inputs("beacon", out["fit"])
    assert placement["models.beacon.fit.q"] == {"runs": {"a": 1.0, "b": 3.0}}
