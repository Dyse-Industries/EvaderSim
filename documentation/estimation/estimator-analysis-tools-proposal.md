# Estimator analysis tools

**Status:** Host tools built 2026-12-03 (§5) · **Date:** 2026-12-03

Related: `car-ekf-design.md` (the filter and its analytical check), `../datasets/run-datasets-design.md` (run folders, manifest, truth as label only, replay). This proposal does not touch the SITL wiring (`sitl-estimator-wiring-proposal.md`, `ugv_estimator.py`) or the follow-car plan.

## 1. Where NEES and NIS apply today

| Estimator | NEES | NIS | Why |
|:--|:--|:--|:--|
| `evader_py.ekf`, host, pixel update | Yes | Yes, after the small change in §3 | Has a mean and covariance. Truth is the rolled `Model.step` trajectory (car-ekf §6.2). |
| `evader_py.ekf`, host, pose update | Yes | Yes, same change | Same filter, 6×6 pose covariance. |
| `ugv_estimator` node, as it runs today | No | No | No motion filter. Publishes each PnP fix with odometry covariance set to -1. No prediction, so no innovation. |
| `ugv_estimator` after the wiring lands | Offline, open | Open | NEES needs `/ugv/odom` covariance joined to `truth.jsonl` after the run. NIS needs the node to record its innovations, which is not in the current plan. |
| ArduPilot EKF3 on either vehicle | Out of scope | Out of scope | Not our filter. Its innovation test ratios are in dataflash, which the sim does not write today. |

## 2. Findings from a host probe (verified, not a set verdict)

A throwaway script ran the host filter on the car-ekf §6.2 setup: `example_parameters()`, kinematic, `rk2`, 0.05 s, fixed bore camera at 15.17 m, `SIM_LED_LAYOUT_BODY`, 0.3 px centroid noise, scripted command, 120 steps. Nothing was added to the repo.

1. **Consistent on the ideal model when it starts close.** Initial std 1 cm / 0.5° and 20 runs: average NEES on (X, Y, phi, v) stayed 3.6 to 4.7 for 4 degrees of freedom. Average NIS per degree of freedom was 0.99 over 1800 updates.
2. **Mis-association with the 5 px gate.** Initial std 0.3 m / 0.1 rad and 20 runs: out of 1788 frames, 608 paired nothing and 1090 paired at least one LED with the wrong centroid (counted by LED index). Average NEES went to the thousands at step 1 and about 180,000 by step 119. A 0.3 m error is about 22 px at 15 m, and the closest LED pair is about 15 px apart. `gate_px` is already listed as open in car-ekf §8.
3. **No process noise, so the covariance collapses.** After 6 s the position-heading-speed covariance trace was about 1e-6 (about 1 mm std). On the ideal model that is correct. Against Gazebo or the field, any model error will show up as NEES growth, so a NEES run there would mostly measure the missing process noise. Whether to add process noise is your call.
4. **`update` does not return the innovation or its covariance.** NIS needs both. See §3.
5. **Calibration and delay states.** The calibration names are never corrected (no Jacobian column), and the delay registers hold commands exactly. NEES should be taken on chosen motion names, default (X, Y, phi, v), not the full state.

## 3. Proposed tools

All host-side, in `evader-py`, numpy only (chi-square bounds by a closed-form approximation, so no new dependency). No ROS import.

1. **Consistency checks** (`evader_py/consistency.py`): `nees(error, covariance)`, `nis(innovation, covariance)`, heading wrap, average over runs, and the two-sided chi-square band for N runs. Reports where the average sits relative to the band. Bands are statistics, not pass thresholds; thresholds stay open.
   - Small change in `ekf.py`: split the pixel and pose updates so the innovation, its covariance and the pairs are returned alongside the estimate. Same algebra, no new behavior. I will only touch `ekf.py` with your go, since Cursor may own it.
2. **Scenario runner, host** (`evader_py/scenario.py`): pre-programmed car commands as data (constant turn, slalom, throttle steps, stop and go), pixel noise, optional dropped LEDs and false centroids, N seeds. The camera pose comes from one step of the quad plant (`../simulation/quad-plant-design.md`). The setpoint into that step comes from a user:
   - The scripted user ignores the estimate and holds a hover (a recorded setpoint is not built). This is the `car-ekf-design.md` §6.2 check.
   - The follow user reads the estimate and the quad's reported pose and returns the quad setpoint through `evader_py.follow`. It should also return the car command from a mission path; no car law exists yet, so the car still runs the command profile.
   - Truth stays in the label file. The manifest's control interval names which user ran.
   - Writes a run folder in the dataset layout: `run.json` (source `analysis`, verdict policy `unscored`), `harness/truth.jsonl` (labels), `estimates.jsonl`, `consistency.json`.
3. **3D replay** (`evader_py/replay.py`): writes one self-contained HTML page from a run folder. 3D car truth and estimate with covariance ellipse, camera frustum, time slider, and NEES/NIS traces. Works for host runs now. SITL and field runs need the exporter in the dataset design first.
4. **Notebook** (`notebooks/consistency.ipynb`): runs the probe above as a documented example. Matplotlib is already in the notebook extras.

## 4. Open

- Process noise for the car filter (finding 3).
- `gate_px` and acquisition from far away (finding 2).
- Whether `ugv_estimator` should record its innovations so NIS works on SITL and field bags.
- Number of runs and any numeric bound. None set.
- Decided 2026-12-03 (follow-plan work): the filter's command is the car's RC input on `/ugv/mavros/rc/in` (`rc_io` on the car's mavros allowlist), converted by `evader_py.rc.manual_command`. The host runner feeds the command directly and does not go through that conversion.

## 5. What was built

- `evader_py/ekf.py`: `Innovation`, `innovation`, `apply`, `pixel_innovation`, `pose_innovation`. `update`, `correct_pixels` and `correct_pose` keep their signatures and now call these. `self_check` output is unchanged.
- `evader_py/consistency.py`: NEES, NIS, exact chi-square quantiles, the run-average band, per-step summary. `self_check` samples consistent errors (95% of steps inside the 95% band) and errors four times too large (none inside).
- `evader_py/scenario.py`: the runner, with the scripted and follow users above. `evader_py/quad.py` is the quad plant: 0.5 s velocity lag, 30° tilt cap, navigation error on the reported pose, all `example`. (Until the evening of 2026-12-03 the runner moved the camera by chasing the truth car; that path is gone.) The filter class takes only the command, the camera pose and the centroids. Centroids are shuffled so the filter cannot use LED order. Output goes to `sim/results/analysis/` (gitignored).
- `evader_py/replay.py`: one HTML page per run folder, no external scripts. 3D view, camera image with pairs, NEES and NIS traces against the band.
- Not built: the notebook. The command line covers it.
- LED layout: the runner defaults to `SIM_LED_LAYOUT_BODY`, which is now the 4-LED shared-edge dual triangle (it was a 6-LED layout when the report sweep ran). `--layout file.json` takes any N×3 layout.

```
cd evader-py
python -m evader_py.scenario --profile slalom --runs 20 --replay
python -m evader_py.replay ../sim/results/analysis/<run folder>
```

Runs with the dual triangle, slalom, 20 seeds, ideal model (statistics, unscored):

| Initial std (X, Y, heading, speed) | NEES average inside 95% band | NIS average inside 95% band | Seeds with a wrong LED pair |
|:--|--:|--:|--:|
| 1 cm, 1 cm, 0.005 rad, 1 cm/s (the default) | 92% of 200 steps | 94% | 0 of 20 |
| 5 cm, 5 cm, 0.02 rad, 5 cm/s | 0% | 2% | 2 of 20 |

The two failing seeds at 5 cm paired LEDs wrongly and never recovered, which drives the average. That is the open gate and acquisition item above.
