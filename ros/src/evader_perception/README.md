# evader_perception

| File | Does |
| :--- | :--- |
| `evader_perception/beacon_detector.py` | IR frames → beacon observation while a goal activates it |

Beacon algebra (`detect_leds`, `solve_beacon`) lives in `evader_py.estimation.beacon`
([`beacon-detector-design.md`](../../../documentation/perception/beacon-detector-design.md)).

Attitude derotation for estimation is observation-level in `ugv_estimator`
([`stabilizer-design.md`](../../../documentation/estimation/stabilizer-design.md)).
Display attitude derotation is the FPV prestep in `evader_operator.fpv_bore_mux`.

Host / harness path (no ROS): `Estimator.run(..., stabilize=True)` derotates P1 replay centroids into a nadir frame and rewrites camera poses to match. Pursuit-tilt before/after on sim replay folders: `tests/harness/test_stabilizer_pursuit_tilt.py`.
