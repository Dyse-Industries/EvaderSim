# evader_perception

| File | Does |
| :--- | :--- |
| `evader_perception/beacon_detector.py` | IR frames → beacon observation while a goal activates it |

Beacon algebra (`detect_leds`, `solve_beacon`) lives in `evader_py.estimation.beacon_detector`
([`beacon-detector-design.md`](../../../documentation/perception/beacon-detector-design.md)).

Display attitude derotation is the FPV prestep in `evader_operator.fpv_bore_mux` ([`camera-attitude-dynamics.md`](../../../documentation/sensors/camera-attitude-dynamics.md)).
