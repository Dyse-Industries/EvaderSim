"""Build check: the companion's OpenCV solves the beacon pose on one captured sim frame.

Blob centroids from bore_ir_000 (evader-py/notebooks/data/beacon), camera at about 19.85 m
over the car. OpenCV up to 4.12 returns P3P poses that miss these points by over 3 px, so
the detector never accepts a pose; this fails the build instead.
"""
import cv2
import numpy as np

from evader_py.scenes import SIM_LED_LAYOUT_BODY, SIM_LED_TRIANGLES
from evadersim_perception import beacon

CENTROIDS_PX = [(560.3333333333334, 58.888888888888886), (569.0, 67.0),
                (557.6363636363636, 70.45454545454545), (572.1111111111111, 78.33333333333333)]
K = np.array([[1108.5124969482422, 0.0, 640.0], [0.0, 1108.5124015808105, 400.0], [0.0, 0.0, 1.0]])

sol = beacon.solve_beacon(np.array(CENTROIDS_PX), SIM_LED_LAYOUT_BODY, K, np.zeros(5),
                          SIM_LED_TRIANGLES, 3.0, 1.0, len(SIM_LED_LAYOUT_BODY), 12)
if sol is None:
    raise SystemExit(f"beacon check failed: no pose with OpenCV {cv2.__version__}")
r = float(np.linalg.norm(sol[1]))
if not 18.0 < r < 21.0:
    raise SystemExit(f"beacon check failed: range {r:.2f} m with OpenCV {cv2.__version__}")
print(f"beacon check OK: OpenCV {cv2.__version__}, range {r:.2f} m, rms {sol[3]:.3f} px")
