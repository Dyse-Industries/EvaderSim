# LED Layout Optimization (led-layout-optimization)

> **Retired (2026-12-04).** Not a description of what runs. This plan assumed a 6-LED layout. The car carries the 4-LED shared-edge layout and the detector requires all 4 matches; see [`../companion.md`](../companion.md). The optimization notebook (`led-layout-optimization.ipynb`) is the live plan.

![Date Badge](https://img.shields.io/badge/Date-December_3,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

---

### 1. Purpose

The car's beacon layout is being sized by hand today: a scratch script simulates the
bore camera at 20 m, scores a few hand-picked layouts, and a person reads the table.
This plan turns that into one optimization problem. The camera, LED, noise and
mission models that already exist feed a scenario sampler; a candidate layout is
scored on those scenarios by the real detector solver; an optimizer searches the
layouts; and the score is a cost function that Mr Scott designs.

**Baseline (Mr Scott, December 3, 2026):** a 3-LED triangle with the simplest
reprojection solver. Single fixes will often be poor; the tracker is expected to
carry the estimate, and a tracker prior can be fed back to the detector later if
that becomes a problem. So the optimizer judges a layout by how well the car is
tracked over a run, not by single-frame correctness, and the triangle is the
starting point every other candidate is compared with.

This is a plan only. Nothing here has been built or run. Values that have not been
measured are labeled unmeasured, criteria that have not been set are labeled open,
and the cost weights are left to Mr Scott on purpose.

---

### 2. What exists today

**Scratch scripts** (`/mnt/project-files/quad-follow/led-layout/`, owned by the
quad-follow work; this plan does not change them):

| Script | What it does |
|:--|:--|
| `layout_check.py` | Current layout; counts frames where the lowest-residual assignment is a wrong pose, and the residual ratio of best wrong to true assignment |
| `compare.py` | Six hand-drawn 4-LED variants |
| `search2.py` | Random search: 400 layouts in a 0.44 × 0.20 m box, LEDs at least 0.08 m apart, best five re-scored with 5 mm build error |
| `verify.py` | Re-scores the current layout and two search winners with 1000 frames |
| `k_check.py` | "k" shapes, flat and with a raised centre LED, IPPE versus SQPnP |
| `tri_check.py` | 3-LED right triangles, P3P with a "car is level" prior, car tilt up to 3° |

They share one model: pinhole camera, 1280 × 800 px, 60° HFOV, no distortion,
looking straight down from 20 m minus the 0.25 m LED height; car offset uniform
0–4.5 m from the image centre at uniform yaw; Gaussian centroid noise; uniform
±5 mm build error in x and y. A frame is "wrong" when horizontal error exceeds
0.5 m or heading error exceeds 30°, and a "flip" when heading error exceeds 90°.
Seeds are fixed, so every layout sees the same random draws.

**Detector solver** (`ros/src/evadersim_perception/evadersim_perception/beacon.py`,
`solve_beacon`), since 2026-12-03 the dual triangle: P3P on three blobs for either
triangle, every LED projected and matched to a blob within a gate, a pose accepted
when at least 5 of 6 LEDs match within an RMS bound, then most matches and the most
level beacon win. The layout lives in `evader_py.scenes.SIM_LED_LAYOUT_BODY` (the
detector default) and in `sim/models/evadersim_car/model.sdf`. The earlier IPPE
solver needed the blob count to equal the LED count.

**Findings so far** (reported in the quad-follow work, not re-run for this plan):

1. The current near-symmetric 4-LED layout picked a wrong pose on about 13% of
   frames (13–26% across runs at 0.2 px).
2. An irregular 4-LED layout from the random search had no wrong poses up to 0.3 px.
3. A 3-LED right triangle (legs 0.40 × 0.20 m) scored 0 / 0 / 0.6% wrong at
   0.2 / 0.3 / 0.5 px, but with three points every assignment fits exactly, so it
   cannot reject a glint, and any missed LED leaves no fix.
4. Three collinear LEDs break the 4-point solver; a flat "k" is degenerate for IPPE.
5. In the sim, 35–40% of 20 m frames had only 3 of 4 blobs.
6. Latest candidate, a triangle with a 4th LED inside: front (0.20, −0.10),
   rear right (−0.20, −0.10), rear left (−0.20, 0.10), inside (−0.02, −0.04).
   Solver (`tri4_sq3.py`): SQPnP over every assignment, keep fits within a
   reprojection gate (1 px at 0.3 px noise, 1.5 px at 0.5 px), pick the most level
   pose; with an extra blob, try every 4-blob subset. At 20 m, up to 15° tilt and
   5 mm build error: 0% wrong at 0.3 px and 0.3% at 0.5 px on clean frames; 0.3%
   and 1.0% with one blob injected within ±40 px of the beacon. A 3-point solve
   after a missed LED gave 4–14% wrong, so those frames are dropped. The glint is
   injected offline; the sim has no sun glint.

**What the scripts leave out:** the forward camera, quad tilt and LED angular
falloff; missed LEDs and false blobs appear only in the latest script, with one
fixed injection rule; and the solver is never searched as a choice. Each script also carries its
own copy of the solver instead of calling `solve_beacon`.

---

### 3. Decision variables

1. **LED count N**, 3 to 6. Discrete; searched in an outer loop.
2. **LED positions** $(x_i, y_i)$ on the car top, car frame (x forward, y left).
   2N continuous values.
3. **LED heights** $z_i$ (optional). Raised posts make the layout non-planar, which
   needs a general solver (SQPnP was used for the raised "k").
4. **Solver and identification rule** (categorical, outer loop). The layout's
   quality depends on it, so they are chosen together:
   - all assignments with IPPE (today's detector, planar only)
   - all assignments with SQPnP (non-planar allowed)
   - P3P with the level-car prior (3 LEDs)
   - SQPnP over every assignment, reprojection gate, most-level pick, every
     N-blob subset when there are extra blobs (the latest candidate's rule,
     scratch code only; the gate value is a further variable)
   - subset matching for N > 4 that also tolerates a missed LED (not written yet)

For the 3-LED baseline, note from `tri_check.py`: with three points every
assignment fits the image exactly, so reprojection error alone cannot choose
between candidates; that script picks the most level one. Which tie-break the
"simplest solver" uses is open, and it changes the score.

Fixed for this problem, not searched: camera, lens, follow height, exposure. They
can become variables later.

---

### 4. Constraints

1. **Car top.** Every LED inside the 0.50 × 0.22 m top (from `model.sdf`), less an
   edge margin and mount keep-outs. Margin and keep-outs: open.
2. **Blob separation in the image.** The closest LED pair must stay separable at
   the worst view: projected gap $\ge D + \Delta$ px, with $D = 3$ px spot and
   $\Delta = 2$ px gap from the sizing doc §2 (both assumed). Straight down at
   20 m with the 60° lens this is 0.090 m on the car. At the forward camera's
   ~27 m slant it is 0.122 m before foreshortening, and a tilted view shortens
   gaps along the line of sight by the cosine of the view angle, so the
   constraint is checked per scenario in image space, not as one plate spacing.
3. **Non-degeneracy.** No three LEDs within a margin of one line (open), and any
   other degeneracy of the chosen solver.
4. **Post height** below a maximum (open), if heights are searched.
5. **Solver time** on the Raspberry Pi 5 below a frame budget (open). Trying every
   assignment costs N! solves per frame: 6, 24, 120, 720 for N = 3 to 6. Pi 5
   runtime is unmeasured.

---

### 5. Mission scenarios

Each scenario family is a distribution the sampler draws frames from. Ranges come
from the existing docs; the weights between families are open.

| Family | Draws | Source | Status |
|:--|:--|:--|:--|
| Bore camera, quad above car | height 20 m; car offset within the usable bore view (about 4.3 m short side, 6.9 m long side at 20 m); car yaw uniform | quad-follow plan | Offset distribution open (scripts use uniform 0–4.5 m) |
| Bore camera, quad leaning in pursuit | body tilt shifts the car in the image by $f\tan\theta$ | sizing doc §7 | Tilt distribution open; lean limit unmeasured |
| Forward camera, quad trailing | car ahead by the follow lag $v/k_p$, car up to 8.9 m/s (20 mph); slant ~27 m | quad-follow plan | Forward tilt (~45° suggested), $k_p$ and lens open |
| Range band | 10–25 m | sizing doc §1 | Assumed working band |
| Centroid noise | 0.1–0.3 px (scripts also use 0.5) | sizing doc §1 | Assumed; unmeasured |
| Build error | ±5 mm in x, y | scripts | Assumed; unmeasured |
| Beacon tilt relative to the camera | up to 3° (`tri_check.py`), up to 15° (`tri4_sq3.py`); the scripts rotate the beacon about a random horizontal axis, which stands in for car tilt and quad lean together | scripts | Assumed; field values unmeasured |
| Missed LED | per-LED miss chance; sim saw 35–40% of 20 m frames with 3 of 4 blobs | quad-follow findings | Field rate unmeasured |
| LED falloff | relative intensity at the view angle, half angle 40° (SFH 4715AS); line of sight from the car at 18 m lag and 20 m height is 42° off vertical | sizing doc §1, §7 | Curve shape from datasheet not yet digitized |
| False blobs (glint) | count per frame and position; possible only when sun zenith ≤ half FOV + body tilt | sizing doc §5 | Rate open. A flat-surface glint is ~10 px across and the detector has a blob-area filter, so only blobs passing that filter count |

Motion blur is left out of the first version: the sizing doc §6 shows the streak
limits sit far above 20 mph at millisecond exposures.

**Runs, not only frames.** To judge tracking, the sampler draws whole car runs
(paths at up to 20 mph with the quad following) and renders a frame sequence from
each. Every frame still uses the draws above. Path shapes and run length are open.

All candidates are scored on the same draws (common random numbers, as the scripts
already do), so differences between layouts are not sampling noise.

---

### 6. Cost terms (menu)

The simulator returns, per frame: no fix, correct fix, or wrong fix, plus horizontal
error, heading error, range error, the residual ratio of best wrong to true
assignment, and solver time. The cost is built from these. Every term below is
computed per scenario family, so it can be weighted, averaged, or taken as a
worst case.

| Term | What it measures | Notes |
|:--|:--|:--|
| Wrong-fix rate | Confident wrong pose | The scripts' 0.5 m / 30° thresholds are open |
| Flip rate | Heading off by more than 90° | Subset of wrong fixes |
| Glint-induced wrong-fix rate | An extra blob turns into a valid wrong pose | Different from a glint that only costs a fix |
| No-fix rate | Missed LEDs, extra blobs, solver failure | Whether a missing fix costs less than a wrong one is Mr Scott's call |
| Horizontal error, median and 95th percentile | Accuracy of correct fixes | |
| Heading error, 95th percentile | | |
| Range error | PnP height noise, $\sigma_Z = Z^2\sigma_c/(f\rho_{rms})$ | Sizing doc §4; favours spread layouts |
| Assignment margin | Residual ratio of best wrong to true assignment, low percentile | Robustness proxy from `layout_check.py` |
| Image-space spacing margin | Closest projected gap over the needed gap | Soft version of constraint 2 |
| LED count | Parts, power, wiring | |
| Post height | Build effort, breakage | Only if heights are searched |
| Solver time | Pi 5 frame budget | Unmeasured until timed on the Pi |

**Tracking terms** (computed on runs, after the tracker; these fit the baseline):

| Term | What it measures | Notes |
|:--|:--|:--|
| Track position error, median and 95th percentile | What the follow controller actually gets | |
| Track loss | Share of run time without a valid track, and number of losses | |
| Recovery time | Time to a valid track after a loss | |
| Accepted wrong fixes | Wrong single fixes the tracker took in, and how far they pulled it | Depends on the tracker's gating |
| Track jumps | Large steps in the track that the car did not make | |

The single-frame terms above stay useful as diagnostics, and as costs if the
tracker prior is added later.

Two shapes the cost could take, both open:

1. Weighted sum: $J = \sum_k w_k\,\text{term}_k$, weights per term and per family.
2. Hard limits on some terms (for example a wrong-fix rate ceiling) and a weighted
   sum of the rest. The optimizer handles limits as penalties.

The cost lives in one file Mr Scott edits; the rest of the tool does not change
when the cost does.

---

### 7. Optimizer

The cost is a Monte Carlo estimate: noisy, flat in places (rates), and without
gradients. The search space is small (2N ≤ 12 continuous values, or 3N with
heights).

1. **Outer loop:** enumerate LED count and solver. That is at most a dozen cases.
2. **Inner loop:** `scipy.optimize.differential_evolution` over the positions. It
   takes bounds, constraints, a seed and parallel workers (checked in SciPy 1.18.1).
   CMA-ES (`cma` package, 4.6.0) is the alternative if differential evolution is
   slow to settle. The 400-point random search from `search2.py` and the hand-sized
   triangle with an inside LED are the baselines the optimizer has to beat.
3. **Re-scoring:** the top candidates are re-scored with fresh seeds and many more
   frames, so a layout that won on lucky draws drops out.
4. **Rounding:** winners are rounded to a build grid (open, e.g. 5 mm) and scored
   again.

Relabeling the LEDs or mirroring a layout gives the same cost; this does not hurt
either optimizer and needs no handling.

Run time per candidate is unmeasured; it grows with N! and with frames per
scenario.

---

### 8. Code shape

One small tool outside the system under test, for example `tools/led_layout/`:

1. `scenarios.py`: the families in §5 and the run paths, read from a YAML file
   with their ranges.
2. A tracker in the loop for the tracking terms. The car estimator has no filter
   today (`ugv_estimator` publishes each fix as is), so which tracker the score
   runs is open; it should be the one that will fly.
3. `render.py`: projects a built layout into the camera for a draw, adds noise,
   drops missed LEDs and adds false blobs.
4. Solver adapters that call the detector's own `solve_beacon` (and any new solver
   added to `beacon.py`), so the score is for the code that flies. The scratch
   scripts' private solver copies are retired.
5. `cost.py`: Mr Scott's cost function.
6. `optimize.py`: the loops in §7; writes the winners, their per-family terms and
   the seeds to a results folder.

A single layout file read by both `model.sdf` generation and the detector would
remove today's duplicate. That is a separate change, listed here only because the
optimizer's output has to land in both places.

---

### 9. Validation in sim

1. **Held-out draws.** The winner is scored on seeds and ranges the optimizer never
   saw, including the edges of each range.
2. **Gazebo agreement.** Put the winner in the car model and the detector, run the
   find-car placements and the moving-car tracking test, and compare the measured
   wrong-fix, no-fix and error numbers against what the optimizer predicted for the
   same conditions. This checks the optimizer's model, not the design; agreement
   thresholds are open.
3. **Limits of the sim.** Gazebo draws the LEDs as emissive white spheres with no
   sun, glint or IR model (IR beacon and sun sensor research, open items). So the
   sim cannot confirm glint or sunlight robustness, and a find-car pass is not
   acceptance of the outdoor IR design.
4. **Field data back in.** Build error, centroid noise, miss rate and glint rate
   measured on the bench and in the field replace the assumed distributions, and
   the optimization is run again.

---

### 10. Open items

1. Cost weights, hard limits, and whether a wrong fix is worse than no fix.
2. Wrong-fix thresholds (the scripts use 0.5 m and 30°).
3. Weights between scenario families; offset and tilt distributions.
4. Forward camera tilt, lens and follow gain, which set the forward-camera family.
5. Edge margin, keep-outs, post height limit, build grid.
6. Glint rate and miss rate in the field (unmeasured).
7. Pi 5 solver time per frame (unmeasured).
8. Whether a missed-LED-tolerant solver for N > 4 is in scope.
9. The tie-break the simplest 3-LED solver uses, and the tracker the score runs.
10. Run path shapes and run length for the tracking terms.

---

### 11. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 0.1 | December 3, 2026 | Claude Opus 5.5 | Initial plan for the LED layout optimization. |
| 0.2 | December 3, 2026 | Claude Opus 5.5 | 3-LED triangle with the simplest solver as the baseline; tracking-level cost terms and run sampling. |
