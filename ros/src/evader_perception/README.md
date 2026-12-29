# evader_perception

| File | Does |
| :--- | :--- |
| `evader_perception/beacon_detector.py` | IR frames → beacon observation while a goal activates it |

Beacon algebra (`detect_led_centroids`, `BeaconPnpSolver`) lives in `evader_py.perception.solvers`. Projection and the FPV attitude homography are in [`perception.ipynb`](../../../analysis/notebooks/perception.ipynb). The homography is the prestep in `evader_operator.fpv` and does not enter the detector or the filter.
