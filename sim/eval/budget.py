"""Horizontal position bound for one beacon fix, from the camera localization sizing.

Source: documentation/perception/camera-localization-sizing.md, section 4 (its seven
error terms). The function returns the 1-sigma horizontal error of one fix on one axis.
Every input below is taken from that document; none is measured or calibrated.
"""
import math

# Declared bore IR camera (sizing section 1; sim camera model since 2026-11-30).
IMAGE_W_PX = 1280
HFOV_DEG = 60.0
# Beacon (sizing section 1, sim car model).
N_LEDS = 4
RHO_RMS_M = 0.304
BEACON_HEIGHT_M = 0.25
# Budget inputs: the worked example of sizing section 4.
SIGMA_C_PX = 0.3            # per-LED centroid noise, 1 sigma (assumed upper value)
DELTA_C_PX = 1.0            # principal-point / distortion residual (assumed)
SIGMA_P_M = 0.04            # quad's own horizontal position error (assumed)
SIGMA_THETA_DEG = 0.31      # combined attitude + mount + timing error; the sizing inversion at E = 0.1 m


def focal_px(width=IMAGE_W_PX, hfov_deg=HFOV_DEG):
    return (width / 2) / math.tan(math.radians(hfov_deg) / 2)


def sigma_x(z_m, r_m, sigma_theta_deg=SIGMA_THETA_DEG, sigma_c=SIGMA_C_PX, delta_c=DELTA_C_PX,
            sigma_p=SIGMA_P_M, f=None):
    """1-sigma horizontal error (m) of one fix at range z_m, horizontal offset r_m. T5 (yaw) and
    T6 (car motion) are zero here: no yaw error has a value yet and the car is parked."""
    f = focal_px() if f is None else f
    t1 = (z_m / f) ** 2 * sigma_c ** 2 / N_LEDS
    t2 = (z_m / f) ** 2 * delta_c ** 2
    sigma_z = z_m ** 2 * sigma_c / (f * RHO_RMS_M)
    t3 = (r_m / z_m) ** 2 * sigma_z ** 2
    sec4 = (1 + (r_m / z_m) ** 2) ** 2
    t4 = z_m ** 2 * sec4 * math.radians(sigma_theta_deg) ** 2
    t7 = sigma_p ** 2
    return math.sqrt(t1 + t2 + t3 + t4 + t7)


def bound_for(hover_alt_m, n_m, e_m):
    """Bound for a car at (n, e) seen from a quad hovering over the origin."""
    return sigma_x(hover_alt_m - BEACON_HEIGHT_M, math.hypot(n_m, e_m))
