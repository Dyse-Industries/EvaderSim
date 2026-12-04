# Car filter report: host scenario sweep

**Date:** 2026-12-03 · **Status:** Results memo, not a description of what runs. Results on the ideal model. Unscored. No pass thresholds are set.

> **Read with care (2026-12-04).** This sweep used the runner's old camera path and the 6-LED layout `SIM_LED_LAYOUT_BODY` held on 2026-12-03. The car now carries the 4-LED shared-edge layout. The current system is described in `../system.md`.

These runs used the runner's earlier camera path, which chased the truth car with a lag and tilt. The runner now uses the quad plant (`../simulation/quad-plant-design.md`); a spot check of the follow user with a 0.1° tilt bias gave the same pattern (median NEES 12,567 per degree of freedom, 4.8 cm actual against 0.04 cm reported). The camera-pose cases here call that error "camera" error; the plant calls it navigation error on the reported pose.

## What was run

- The car filter `evader_py.ekf`, through the host scenario runner (`evader_py/scenario.py`). No Gazebo, no SITL, no ROS node.
- Truth car: `example_parameters()`, kinematic, `rk2`, 0.05 s. The filter is given the same model, so the base case is the best case.
- LEDs: the 6-LED dual triangle (`SIM_LED_LAYOUT_BODY`). Camera: the sim bore IR camera, 1280×800, 60°, on a quad held 15.17 m above the car with a 0.5 s lag and tilt.
- Each case is 20 seeds of a 10 s pre-programmed drive (slalom unless named). 48 cases. Every case changes one thing from the base unless its name says otherwise.
- Reproduce: `python scripts/estimator_sweep.py --groups all`, then `python scripts/estimator_report_figures.py <out>/cases.json ../documentation/estimation/figures`. Results land in `sim/results/analysis/sweep/`.

"NEES average inside band" is the share of time steps where the 20-seed average NEES falls inside the 95% chi-square band. A consistent filter sits near 95%. "Median NEES per dof" should be near 1.

## Findings

1. **The filter algebra is consistent when nothing is mismodeled.** All five drives (straight, constant turn, slalom, throttle steps, stop and go) give median NEES 1.00 to 1.01 per degree of freedom and NIS inside the band on 94% of steps. Constant turn sits at 86% for NEES; not investigated.

2. **No process noise is the largest problem.** Disturbing the truth car's command by 0.01 (1% of stick), which the filter does not know about, takes median NEES to 158 per degree of freedom. At the end of the run the filter reports a 0.03 cm position std and is actually 1.4 cm off. At 0.1 disturbance it reports 0.05 cm and is 38 cm off, and 15 of 20 seeds pair LEDs wrongly. Any real car, or the Gazebo car, differs from the model by more than this.

3. **Camera pose error is not in the measurement model.** The filter treats the camera pose it is handed as exact; the pixel noise `R` is only the centroid std. A constant 0.1° tilt error gives 9.7 cm actual error against a reported 0.03 cm. Per-frame camera position noise of 2 cm makes 14 of 20 seeds pair LEDs wrongly and drift to 62 cm. The quad's real pose error is unmeasured; these values were picked as small steps, not as estimates of it.

4. **The assumed centroid noise has to match the detector.** The filter assumes 0.3 px. With 1 px actual noise, median NEES is 11 per degree of freedom; telling the filter 1 px brings it back to 0.97. At 2 px and above, even a matched filter starts pairing LEDs wrongly (14 of 20 seeds at 2 px, all 20 at 4 px), because the 5 px gate is close to the noise.

5. **Acquisition depends on starting within the gate.** With a 5 px gate, a 2 cm start works, 5 cm breaks 2 of 20 seeds, 10 cm breaks 12 of 20. A 40 px gate lets the 5 cm start recover by the end (0.04 cm final). From a 30 cm start the 40 px gate ends at 0.8 cm, but 19 of 20 seeds paired LEDs wrongly on the way and the filter stays inconsistent (median NEES 4,176 per degree of freedom); narrower gates end 0.8 to 1.7 m off. The closest LED pair is 0.125 m apart, about 9 px at this height, so any gate wider than that can pair the wrong LED.

6. **Things that did not hurt, when the start is good:** 30% of LEDs dropped per frame, 2 false centroids per frame, camera height from 8 to 40 m, the camera 5 m behind the car, and quad lag from 0.2 to 2 s. Lag and tilt have no effect here only because the filter is handed the exact tilted camera pose (finding 3).

7. **The sub-millimeter accuracy in the base case is not a field number.** It comes from a perfect model, a perfect camera pose, and a filter with no process noise.

![Average NEES over time for four cases](figures/nees-traces.png)

![Reported position std against actual error at the end of the run](figures/reported-vs-actual.png)

Inflating the assumed centroid noise to 2 px with a 20 px gate partly hides finding 2 and finding 3 (median NEES 2.5 to 44 instead of thousands) but does not make the filter consistent, and the wider gate brings back wrong pairs. It is not a fix.

## Options (your call; none implemented)

1. Add process noise to `predict`, sized with this runner by raising command disturbance until NEES sits in the band.
2. Carry the camera pose uncertainty into the pixel noise, from the quad's reported covariance.
3. Acquire with `correct_pose` (the detector's PnP pose) before pixel updates, and gate on the innovation covariance (NIS) instead of a fixed pixel radius.
4. Set `cam_sigma_px` from measured detector noise once sim or field frames exist.

## Limits

- Ideal model only. Nothing here says how the filter does against Gazebo or the field.
- Camera pose noise is white per frame or a constant bias; real navigation error is correlated in time. No timestamp error, motion blur or rolling shutter is modeled.
- 20 seeds per case. The band percentages move by several points between seed sets.
- The car command reaches the filter directly; the RC path (`/ugv/mavros/rc/in`, `evader_py.rc.manual_command`) is not exercised.

## All cases

**Command profile**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| profile straight | 93% | 1.00 | 94% | 0 of 20 | 0.06 | 0.04 | 0.04 |
| profile constant_turn | 86% | 1.01 | 94% | 0 of 20 | 0.06 | 0.03 | 0.03 |
| profile slalom | 92% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |
| profile throttle_steps | 93% | 1.00 | 94% | 0 of 20 | 0.06 | 0.04 | 0.04 |
| profile stop_and_go | 93% | 1.01 | 94% | 0 of 20 | 0.06 | 0.04 | 0.04 |

**Centroid noise**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| centroid noise 0.3 px, filter assumes 0.3 | 92% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |
| centroid noise 1.0 px, filter assumes 0.3 | 0% | 11.13 | 0% | 0 of 20 | 0.20 | 0.03 | 0.12 |
| centroid noise 2.0 px, filter assumes 0.3 | 0% | 52.53 | 0% | 15 of 20 | 0.46 | 0.04 | 0.30 |
| centroid noise 4.0 px, filter assumes 0.3 | 0% | 15,418 | 0% | 20 of 20 | 14.37 | 0.05 | 23.06 |
| centroid noise 1.0 px, filter assumes 1.0 | 90% | 0.97 | 94% | 0 of 20 | 0.19 | 0.12 | 0.12 |
| centroid noise 2.0 px, filter assumes 2.0 | 80% | 1.18 | 72% | 14 of 20 | 0.39 | 0.24 | 0.29 |
| centroid noise 4.0 px, filter assumes 4.0 | 8% | 5.72 | 0% | 20 of 20 | 2.02 | 0.61 | 2.56 |

**Initial error**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| initial std 1 cm, gate 5 px | 92% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |
| initial std 2 cm, gate 5 px | 96% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |
| initial std 5 cm, gate 5 px | 0% | 5,763 | 2% | 2 of 20 | 6.59 | 0.03 | 12.02 |
| initial std 10 cm, gate 5 px | 0% | 53,381 | 0% | 12 of 20 | 31.79 | 0.07 | 63.14 |
| initial std 30 cm, gate 5 px | 0% | 47,985 | 0% | 13 of 20 | 92.74 | 0.22 | 166.28 |

**Gate width**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| initial std 5 cm, gate 10.0 px | 0% | 15,138 | 0% | 3 of 20 | 4.97 | 0.03 | 4.86 |
| initial std 5 cm, gate 20.0 px | 0% | 8,000 | 0% | 3 of 20 | 3.06 | 0.03 | 1.09 |
| initial std 5 cm, gate 40.0 px | 0% | 4.23 | 83% | 3 of 20 | 0.28 | 0.03 | 0.04 |
| initial std 30 cm, gate 10.0 px | 0% | 166,455 | 0% | 17 of 20 | 90.50 | 0.08 | 161.07 |
| initial std 30 cm, gate 20.0 px | 0% | 101,290 | 0% | 18 of 20 | 48.37 | 0.04 | 82.93 |
| initial std 30 cm, gate 40.0 px | 0% | 4,176 | 0% | 19 of 20 | 3.34 | 0.03 | 0.79 |

**Unmodeled command disturbance**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| command disturbance std 0.01 | 17% | 158 | 56% | 0 of 20 | 0.56 | 0.03 | 1.36 |
| command disturbance std 0.03 | 10% | 1,430 | 30% | 1 of 20 | 1.90 | 0.03 | 5.60 |
| command disturbance std 0.1 | 6% | 16,056 | 19% | 15 of 20 | 12.15 | 0.05 | 37.79 |

**Camera pose error**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| camera tilt bias std 0.1 deg | 0% | 10,815 | 2% | 4 of 20 | 6.07 | 0.03 | 9.71 |
| camera tilt bias std 0.5 deg | 0% | 29,539 | 0% | 16 of 20 | 24.96 | 0.13 | 51.36 |
| camera tilt bias std 1.0 deg | 0% | 11,046 | 0% | 14 of 20 | 19.27 | 0.18 | 41.01 |
| camera attitude noise 0.1 deg per frame | 0% | 252 | 0% | 20 of 20 | 0.99 | 0.04 | 0.60 |
| camera attitude noise 0.5 deg per frame | 0% | 45,370 | 0% | 20 of 20 | 40.43 | 0.18 | 70.27 |
| camera position noise 2 cm per frame | 0% | 4,968 | 0% | 14 of 20 | 35.67 | 0.04 | 61.62 |
| camera position noise 10 cm per frame | 0% | 55,475 | 0% | 20 of 20 | 59.15 | 0.32 | 101.65 |

**Small errors and partial fixes**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| camera position noise 2 mm per frame | 0% | 1.88 | 28% | 0 of 20 | 0.09 | 0.03 | 0.05 |
| camera attitude noise 0.01 deg per frame | 0% | 3.01 | 6% | 0 of 20 | 0.11 | 0.03 | 0.06 |
| 2 cm camera noise, filter assumes 2 px, gate 20 px | 1% | 2.54 | 6% | 8 of 20 | 0.57 | 0.23 | 0.38 |
| 0.1 deg attitude noise, filter assumes 2 px, gate 20 px | 0% | 4.36 | 48% | 20 of 20 | 0.73 | 0.23 | 0.51 |
| disturbance 0.03, filter assumes 2 px, gate 20 px | 4% | 44.33 | 6% | 0 of 20 | 1.58 | 0.23 | 3.99 |

**Detector faults**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| LED drop 10% | 94% | 0.86 | 96% | 0 of 20 | 0.06 | 0.04 | 0.04 |
| LED drop 30% | 98% | 1.04 | 96% | 0 of 20 | 0.07 | 0.04 | 0.04 |
| false centroids 0.5 per frame | 99% | 0.93 | 93% | 0 of 20 | 0.06 | 0.03 | 0.03 |
| false centroids 2 per frame | 96% | 0.87 | 94% | 0 of 20 | 0.06 | 0.03 | 0.03 |

**Camera geometry and quad motion**

| Case | NEES avg inside band | Median NEES per dof | NIS avg inside band | Seeds with a wrong LED pair | Position RMS (cm) | Final reported std (cm) | Final actual RMS (cm) |
|:--|--:|--:|--:|--:|--:|--:|--:|
| camera height 8.0 m | 96% | 1.00 | 94% | 0 of 20 | 0.03 | 0.02 | 0.02 |
| camera height 25.0 m | 92% | 0.99 | 94% | 0 of 20 | 0.10 | 0.06 | 0.06 |
| camera height 40.0 m | 90% | 0.98 | 94% | 0 of 20 | 0.15 | 0.09 | 0.10 |
| camera 5 m behind, 15.17 m up | 94% | 0.86 | 98% | 0 of 20 | 0.12 | 0.12 | 0.14 |
| quad lag 0.2 s | 92% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |
| quad lag 2 s | 92% | 1.00 | 94% | 0 of 20 | 0.06 | 0.03 | 0.04 |