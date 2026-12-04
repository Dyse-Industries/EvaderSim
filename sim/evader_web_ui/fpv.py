"""FPV streams for the drive page: bore-only and forward+down mux.

Publishes two independent FPV implementations on Gazebo topics:

- /fpv/bore_rgb: downward RGB, LED-CoM centered and lightly smoothed
- /fpv/mux_rgb: forward RGB stacked above the stabilized downward RGB

Centering uses the LED pixel centre-of-mass in the image (no ground-truth pose).
Both streams are annotated with vehicle state from the rc-bridge status page.

    python3 -m evader_web_ui.fpv
"""

from __future__ import annotations

import argparse
import json
import logging
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from datetime import UTC, datetime
from typing import Any

import numpy as np

from .annotate import annotate
from .stabilize import center_crop, led_com

log = logging.getLogger(__name__)
MACHINE_ID = socket.gethostname()


def smooth(img: np.ndarray, sigma: float) -> np.ndarray:
    """Blur an image by sigma pixels, or return it when sigma is not positive."""
    import cv2

    if sigma <= 0.0:
        return img
    return cv2.GaussianBlur(img, (0, 0), sigma)


def stack_views(
    down_img: np.ndarray, fwd_img: np.ndarray, trim_bottom_frac: float
) -> tuple[np.ndarray, int]:
    """Stack trimmed forward RGB above downward RGB. Returns (frame, seam_y)."""
    import cv2

    h, w = down_img.shape[:2]
    fwd = cv2.resize(fwd_img, (w, h), interpolation=cv2.INTER_LINEAR)
    trim = max(0.0, min(trim_bottom_frac, 0.9))
    keep_h = max(1, round((1.0 - trim) * h))
    return np.vstack([fwd[:keep_h, :, :], down_img]), keep_h


def decode_rgb(msg: Any) -> np.ndarray:
    """Decode one RGB Gazebo image message."""
    return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)


def _image_of(src: Any, frame: np.ndarray) -> Any:
    from gz.msgs10.image_pb2 import Image

    out = Image()
    out.width = frame.shape[1]
    out.height = frame.shape[0]
    out.pixel_format_type = src.pixel_format_type
    out.step = frame.shape[1] * frame.shape[2]
    out.data = np.ascontiguousarray(frame).tobytes()
    out.header.stamp.sec = src.header.stamp.sec
    out.header.stamp.nsec = src.header.stamp.nsec
    return out


def fetch_status(url: str) -> dict[str, Any] | None:
    """Read one bridge status snapshot, or None when the bridge is not up."""
    try:
        with urllib.request.urlopen(url, timeout=0.2) as resp:
            return json.loads(resp.read().decode())
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError):
        return None


def hud_stamp(now: datetime | None = None, machine_id: str | None = None) -> str:
    """UTC datetime and machine id for the FPV HUD."""
    stamp = (now or datetime.now(UTC)).strftime("%Y-%m-%d %H:%M:%S") + "Z"
    return f"{stamp}  {machine_id or MACHINE_ID}"


def hud_from_status(
    status: dict[str, Any] | None,
    *,
    now: datetime | None = None,
    machine_id: str | None = None,
) -> tuple[list[str], list[tuple[str, float | None]]]:
    """Build HUD text lines and battery bars from one status snapshot."""
    lines: list[str] = [hud_stamp(now=now, machine_id=machine_id)]
    if not status:
        lines.append("status: waiting for bridge")
        return lines, []
    batteries: list[tuple[str, float | None]] = []
    if status.get("paused"):
        lines.append("PAUSED")
    vehicles = status.get("vehicles") or {}
    for name in ("quad", "car"):
        info = vehicles.get(name)
        if not info:
            lines.append(f"{name}: no link")
            batteries.append((name, None))
            continue
        armed = info.get("armed")
        arm = "no link" if armed is None else ("Armed" if armed else "Disarmed")
        mode = info.get("mode") or "no mode"
        volts = info.get("voltage_v")
        volt_s = f" {volts:.1f}V" if isinstance(volts, (int, float)) else ""
        err = info.get("error")
        extra = f" ERR {err}" if err else ""
        lines.append(f"{name}: {arm} {mode}{volt_s}{extra}")
        pct = info.get("battery_pct")
        batteries.append((name, float(pct) if isinstance(pct, (int, float)) else None))
    return lines, batteries


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """CLI for the FPV publisher."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--down-topic", default="/borecam_rgb/image")
    ap.add_argument("--forward-topic", default="/fwdcam_rgb/image")
    ap.add_argument("--out-bore-topic", default="/fpv/bore_rgb")
    ap.add_argument("--out-mux-topic", default="/fpv/mux_rgb")
    ap.add_argument(
        "--crop-frac",
        type=float,
        default=0.75,
        help="fraction of the source frame kept in the LED-centered crop",
    )
    ap.add_argument(
        "--led-threshold",
        type=int,
        default=220,
        help="gray threshold for LED pixels in the FPV source image",
    )
    ap.add_argument(
        "--led-min-area",
        type=int,
        default=4,
        help="minimum connected LED blob area in pixels",
    )
    ap.add_argument(
        "--status-url",
        default="http://127.0.0.1:8090/status.json",
        help="rc-bridge status URL for HUD state",
    )
    ap.add_argument(
        "--status-period",
        type=float,
        default=0.5,
        help="seconds between status polls",
    )
    ap.add_argument(
        "--forward-trim-bottom-frac",
        type=float,
        default=0.25,
        help="fraction trimmed from the bottom of the forward image before stacking",
    )
    ap.add_argument(
        "--sigma", type=float, default=0.8, help="Gaussian blur in pixels, 0 turns it off"
    )
    return ap.parse_args(argv)


def _publish_frame(
    args: argparse.Namespace,
    down: Any,
    fwd: Any,
    lines: list[str],
    batteries: list[tuple[str, float | None]],
    pub_bore: Any,
    pub_mux: Any,
) -> None:
    """Build and publish one bore frame and one mux frame from the latest images."""
    d = decode_rgb(down)
    center = led_com(d, threshold=args.led_threshold, min_area=args.led_min_area)
    stabilized = center_crop(d, center, args.crop_frac)
    # After centering, CoM is at the image middle when a fix exists.
    mark = None
    if center is not None:
        mark = [(0.5 * (stabilized.shape[1] - 1), 0.5 * (stabilized.shape[0] - 1))]
    bore = annotate(
        smooth(stabilized, args.sigma),
        label="fpv bore",
        lines=lines,
        batteries=batteries,
        points=mark,
    )
    pub_bore.publish(_image_of(down, bore))
    if fwd is not None and fwd.pixel_format_type != 1:
        mux, seam_y = stack_views(stabilized, decode_rgb(fwd), args.forward_trim_bottom_frac)
    else:
        mux, seam_y = stabilized, None
    mux = annotate(
        smooth(mux, args.sigma),
        label="fpv mux",
        lines=lines,
        batteries=batteries,
        seam_y=seam_y,
    )
    pub_mux.publish(_image_of(down, mux))


def main() -> None:
    """Publish LED-centered bore FPV and mux FPV from downward/forward RGB."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    args = _parse_args()

    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

    latest: dict[str, Any] = {"down": None, "fwd": None}
    hud: dict[str, Any] = {"lines": ["status: waiting for bridge"], "batteries": []}
    cond = threading.Condition()

    def on_down(msg: Any) -> None:
        with cond:
            latest["down"] = msg
            cond.notify()

    def on_fwd(msg: Any) -> None:
        with cond:
            latest["fwd"] = msg
            cond.notify()

    def poll_status() -> None:
        while True:
            status = fetch_status(args.status_url)
            lines, batteries = hud_from_status(status)
            with cond:
                hud["lines"] = lines
                hud["batteries"] = batteries
            time.sleep(max(0.1, args.status_period))

    node = Node()
    if not node.subscribe(Image, args.down_topic, on_down):
        raise SystemExit(f"fpv: cannot subscribe to {args.down_topic}")
    if not node.subscribe(Image, args.forward_topic, on_fwd):
        raise SystemExit(f"fpv: cannot subscribe to {args.forward_topic}")
    pub_bore = node.advertise(args.out_bore_topic, Image)
    pub_mux = node.advertise(args.out_mux_topic, Image)
    threading.Thread(target=poll_status, name="fpv-status", daemon=True).start()
    log.info(
        "fpv: bore %s -> %s (LED CoM crop %.2f thr %d); mux + %s -> %s; status %s",
        args.down_topic,
        args.out_bore_topic,
        args.crop_frac,
        args.led_threshold,
        args.forward_topic,
        args.out_mux_topic,
        args.status_url,
    )

    try:
        while True:
            with cond:
                cond.wait(timeout=1.0)
                down = latest["down"]
                fwd = latest["fwd"]
                lines = list(hud["lines"])
                batteries = list(hud["batteries"])
            if down is None:
                continue
            _publish_frame(args, down, fwd, lines, batteries, pub_bore, pub_mux)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
