# Tests

Algebra and layout checks. None of these fly a vehicle or score a sim run.

From the repository root, after `pip install -e "./evader-py[test]"`:

```bash
.venv/bin/python -m pytest evader-py/tests
```

| File | Checks |
| :--- | :--- |
| `test_process.py` | Car model step, delays, provenance |
| `test_measurement.py` | Beacon pixels, pose, association, Jacobians |
| `test_ekf.py` | Predict and the pixel and pose updates |
| `test_geometry.py` | Pinhole, distortion, frame conventions |
| `test_follow.py` | Viewing setpoint, velocity command, follow / hold / release |
| `test_rc.py` | RC pulse widths to the manual command |
| `test_quad.py` | Host quad plant on example coefficients |
| `test_consistency.py` | NEES, NIS, and the chi-square band |
| `test_sizing.py` | Sizing formulas against the rounded figures in the sizing note |
| `test_beacon.py` | The ROS beacon solver on one captured sim frame (`tests/data/beacon_centroids.json`) |
| `test_boundaries.py` | No ROS import in `evader_py`, and the LED layout and camera mount match the sim |

`conftest.py` puts the repository on the path so `test_beacon.py` can import the perception package.
