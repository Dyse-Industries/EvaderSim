# Proposal: Estimator Noise, Coasting, and Track-Loss Test Suite

## Motivation

Recent estimator failures exposed two gaps in test coverage:
1. **Timing & coast-vs-frame coupling**: Advancing the filter's committed timestamp `t_ns` on the 30 Hz coast timer caused delayed camera frames (one camera period behind wall clock) to be dropped, freezing odometry and forcing premature `LOST` transitions.
2. **Coasting & true `LOST` semantics**: When the rover leaves the camera FOV, the estimator must coast on RC input long enough for the quad to re-center over it, and only transition to `LOST` if the quad re-centers over the coasting estimate and still sees no beacon.

This proposal defines a three-layer test suite spanning `evader-py`, `evader_estimation`, and `evadersim-py` (Docker Compose SITL).

---

## Layer 1: `evader-py` (Filter & Measurement Model Tests)

Target: `evader-py/tests/` (e.g., `test_ekf_noisy_sequence.py`, extending `test_pose_nis_gate.py` and `test_reprojection.py`).

### Test Cases
1. **Noisy & partial-LED sequences**
   - Inject Gaussian pixel noise ($\sigma \in [2, 5]\text{ px}$), dropped LEDs (2–3 visible centroids), and near-gate outliers.
   - Assert `ekf.pixel_innovation` rejects outliers without corrupting velocity covariance.
2. **High-residual recovery**
   - Inject a brief coast or 15–30 px residual spike followed by clean frames.
   - Assert the filter re-converges to truth rather than diverging or freezing.
3. **RC coasting without measurements**
   - Seed `ekf` with the true pose, withhold all pixel updates for a 3–5 s window while stepping `ekf.predict` with straight, turning, and step-throttle RC commands.
   - Assert position/yaw drift stays within bounded multiples of truth and covariance grows monotonically (no collapsed/frozen state).
4. **Quantitative invariants**
   - Multi-seed Monte Carlo runs (10–20 seeds) asserting RMS position error, max coast drift, and Normalized Innovation Squared (NIS) within $\chi^2$ bounds.

---

## Layer 2: `evader_estimation` (Node Timing & State-Machine Tests)

Target: `ros/src/evader_estimation/evader_estimation/tests/test_ugv_estimator_timing.py`.

### Test Cases
1. **Interleaved coast timer + delayed frames** *(implemented)*
   - Drive `on_predict_timer()` at 30 Hz while feeding `on_frame()` with capture stamps 1 camera period behind wall clock.
   - Assert `t_ns` only advances on `on_frame()`, `last_fix` advances on every valid frame, and coasted poses advance rather than freezing.
2. **Status transitions (`LOCKED` $\to$ `COASTING` $\to$ `LOST`)**
   - Withhold frames past `locked_hold_ns` (assert `COASTING`) and past `lost_after_ns` (assert `LOST` and `estimate is None`), followed by a new pose fix reseed.

---

## Layer 3: `evadersim-py` + Docker Compose (Closed-Loop SITL)

Target: `sim/evadersim-py/tests/` running against the Docker Compose SITL stack.

### Compose & Harness Setup
- Use the existing Compose SITL environment (`sim/`) to launch Gazebo, PX4/quad guidance, rover driver, and `ugv_estimator`.
- Drive scenarios via `evadersim-py` scenario runners, recording `TrackStatus`, estimator odom, and truth poses for post-run grading.

### Test Cases
1. **Case A — Start out of view (seeded)**
   - Spawn the rover outside the quad's camera FOV and seed `ugv_estimator` with the true rover pose.
   - Assert status stays `COASTING` during transit, the quad flies to hover above the rover, and status transitions to `LOCKED` once the beacon enters the FOV.
2. **Case B — Drive rover out of view on RC**
   - Start `LOCKED` with the quad hovering over the rover, then command the rover out of the camera FOV on RC.
   - Assert `ugv_estimator` coasts on RC input, quad guidance follows the coasted odom back over the rover, and status re-acquires `LOCKED`.
3. **Case C — True `LOST` (negative control)**
   - Start `LOCKED` or seeded `COASTING`, then remove/occlude the rover (or teleport it away without RC) so it is absent when the quad re-centers over the coasted estimate.
   - Assert that once the quad is above the coasted estimate and no beacon is detected, the lost timeout expires and status transitions to `LOST`.
