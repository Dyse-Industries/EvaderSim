#!/usr/bin/env python
"""Figures for the estimator report from a sweep's cases.json."""

import json
import logging
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

log = logging.getLogger(__name__)

with Path(sys.argv[1]).open() as f:
    cases = {r["case"]: r for r in json.load(f)}
out = Path(sys.argv[2])
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]
plt.rcParams.update(
    {
        "font.size": 10,
        "axes.edgecolor": INK2,
        "axes.labelcolor": INK,
        "xtick.color": INK2,
        "ytick.color": INK2,
        "axes.spines.top": False,
        "axes.spines.right": False,
    }
)

# 1. NEES per dof over time
pick = [
    ("profile slalom", "Baseline (1 cm start)"),
    ("initial std 5 cm, gate 5 px", "5 cm start"),
    ("command disturbance std 0.01", "Command disturbance 0.01"),
    ("camera tilt bias std 0.1 deg", "Camera tilt bias 0.1°"),
]
fig, ax = plt.subplots(figsize=(8, 4.2), dpi=160)
base = cases["profile slalom"]
t = np.arange(len(base["nees_trace"])) * 0.05 + 0.05
ax.axhspan(base["band_low"], base["band_high"], color="#d9d9d9", alpha=0.7, lw=0)
ax.text(
    t[-1],
    base["band_high"] * 1.15,
    "95% band, 20 seeds",
    ha="right",
    va="bottom",
    color=INK2,
    fontsize=9,
)
ends = []
for (key, label), color in zip(pick, SERIES, strict=False):
    y = np.array([np.nan if v is None else v for v in cases[key]["nees_trace"]], dtype=float)
    ax.plot(t, y, color=color, lw=2, label=label)
    ends.append([y[-1], label])
ends.sort()
for i in range(1, len(ends)):  # keep end labels apart on the log axis
    ends[i][0] = max(ends[i][0], ends[i - 1][0] * 2.2)
for value, label in ends:
    ax.text(t[-1] + 0.15, value, label, color=INK, va="center", fontsize=9)
ax.set_yscale("log")
ax.set_ylim(top=ends[-1][0] * 4)
ax.set_xlim(0, t[-1] + 3.2)
ax.set_xlabel("time (s)")
ax.set_ylabel("average NEES per degree of freedom")
ax.grid(axis="y", color=GRID, lw=0.8)
ax.legend(frameon=False, loc="upper left", fontsize=9)
ax.set_title(
    "Slalom on the ideal model, 20 seeds: consistent only when nothing is mismodeled",
    loc="left",
    fontsize=11,
    color=INK,
)
fig.tight_layout()
fig.savefig(out / "nees-traces.png")

# 2. reported std vs actual error at the end of the run
rows = [
    "profile slalom",
    "centroid noise 1.0 px, filter assumes 0.3",
    "centroid noise 1.0 px, filter assumes 1.0",
    "initial std 5 cm, gate 5 px",
    "initial std 5 cm, gate 40.0 px",
    "command disturbance std 0.01",
    "command disturbance std 0.1",
    "camera tilt bias std 0.1 deg",
    "camera attitude noise 0.1 deg per frame",
    "camera position noise 2 cm per frame",
    "LED drop 30%",
    "false centroids 2 per frame",
    "camera height 40.0 m",
]
fig, ax = plt.subplots(figsize=(8, 5.2), dpi=160)
y = np.arange(len(rows))[::-1]
rep = np.array([cases[r]["final_reported_std_m"] * 100 for r in rows])
act = np.array([cases[r]["final_actual_rms_m"] * 100 for r in rows])
for yi, a, b in zip(y, rep, act, strict=False):
    ax.plot([a, b], [yi, yi], color="#cccccc", lw=2, zorder=1)
ax.scatter(
    rep,
    y,
    s=64,
    color=SERIES[0],
    edgecolor="white",
    linewidth=2,
    zorder=3,
    label="filter's reported std",
)
ax.scatter(
    act,
    y,
    s=64,
    color=SERIES[1],
    edgecolor="white",
    linewidth=2,
    zorder=3,
    label="actual RMS error",
)
ax.set_yticks(y)
ax.set_yticklabels(rows, fontsize=9, color=INK)
ax.set_xscale("log")
ax.set_xlabel("position at the end of the run (cm, log scale)")
ax.grid(axis="x", color=GRID, lw=0.8)
ax.legend(frameon=False, loc="lower right", fontsize=9)
ax.set_title(
    "What the filter believes vs what it gets, final step", loc="left", fontsize=11, color=INK
)
fig.tight_layout()
fig.savefig(out / "reported-vs-actual.png")
logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
log.info("ok")
