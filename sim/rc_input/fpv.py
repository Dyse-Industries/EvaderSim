"""View of the car for the drive page, with the car held at the center.

The quad's raw cameras stay on their own topics. This publishes /fpv/bore_rgb.
Each frame is cropped around the car, so the quad's bounce does not move the
car in the picture.

    python3 -m rc_input.fpv
"""
import argparse
import math
import threading
import time

import numpy as np


class CarTrack:
    """Image position of the car. A miss keeps the last position briefly."""

    def __init__(self, hold_s):
        self.hold_s = hold_s
        self.cx = self.cy = None
        self.seen_s = None

    def hint(self, stamp_s):
        if self.cx is None or self.seen_s is None or stamp_s - self.seen_s > self.hold_s:
            return None
        return self.cx, self.cy

    def follow(self, hit, stamp_s):
        if hit is not None:
            self.cx, self.cy = hit
            self.seen_s = stamp_s
            return hit
        if self.seen_s is not None and stamp_s - self.seen_s <= self.hold_s:
            return self.cx, self.cy
        return None


def find_car(gray, near=None, gate=100.0, margin=12):
    """Center of the dark car on flat ground, or None.

    A blob on the frame edge is ignored. With `near`, only a blob within
    `gate` pixels of that point is eligible.
    """
    import cv2
    blur = cv2.GaussianBlur(gray, (0, 0), 1.5)
    mean, std = cv2.meanStdDev(blur)
    mean, std = float(np.ravel(mean)[0]), float(np.ravel(std)[0])
    level = mean - max(8.0, 2.5 * std)
    mask = np.where(blur < level, np.uint8(255), np.uint8(0))
    n, _, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
    height, width = blur.shape[:2]
    best = None
    for i in range(1, n):
        area = int(stats[i, cv2.CC_STAT_AREA])
        w, h = int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT])
        if not 12 <= area <= 800 or w > 90 or h > 90 or w < 2 or h < 2:
            continue
        x, y = int(stats[i, cv2.CC_STAT_LEFT]), int(stats[i, cv2.CC_STAT_TOP])
        if x < margin or y < margin or x + w > width - margin or y + h > height - margin:
            continue
        darkness = mean - float(blur[y:y + h, x:x + w].mean())
        if darkness < 6.0:
            continue
        cx, cy = float(centroids[i][0]), float(centroids[i][1])
        if near is not None:
            dist = math.hypot(cx - near[0], cy - near[1])
            if dist > gate:
                continue
            rank = dist
        else:
            rank = -darkness
        if best is None or rank < best[0]:
            best = (rank, cx, cy)
    if best is None:
        return None
    return best[1], best[2]


def crop_zoom(img, cx, cy, zoom):
    """Crop centered on (cx, cy), including when that point is near the frame edge."""
    import cv2
    height, width = img.shape[:2]
    cw = max(2, int(round(width / zoom)))
    ch = max(2, int(round(height / zoom)))
    patch = cv2.getRectSubPix(img, (cw, ch), (float(cx), float(cy)))
    if cw == width and ch == height:
        return patch
    return cv2.resize(patch, (width, height), interpolation=cv2.INTER_LINEAR)


def sharpen(img):
    import cv2
    soft = cv2.GaussianBlur(img, (0, 0), 0.8)
    return cv2.addWeighted(img, 1.3, soft, -0.3, 0)


def to_gray(img):
    import cv2
    if img.ndim == 2:
        return img
    return cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)


def render(img, track, stamp_s, zoom):
    """Frame with the car at the center of the crop."""
    center = track.follow(find_car(to_gray(img), track.hint(stamp_s)), stamp_s)
    if center is not None and zoom > 1.0:
        img = crop_zoom(img, center[0], center[1], zoom)
    return sharpen(img)


def _image_of(src, frame):
    from gz.msgs10.image_pb2 import Image
    out = Image()
    out.width = frame.shape[1]
    out.height = frame.shape[0]
    out.pixel_format_type = src.pixel_format_type
    channels = 1 if frame.ndim == 2 else frame.shape[2]
    out.step = frame.shape[1] * channels
    out.data = np.ascontiguousarray(frame).tobytes()
    out.header.stamp.sec = src.header.stamp.sec
    out.header.stamp.nsec = src.header.stamp.nsec
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--mav", default="")
    ap.add_argument("--in-topic", default="/borecam_rgb/image")
    ap.add_argument("--out-topic", default="/fpv/bore_rgb")
    ap.add_argument("--zoom", type=float, default=2.0, help="crop around the car, 1 is the whole frame")
    ap.add_argument("--hold", type=float, default=0.1, help="keep the last car position this long")
    args = ap.parse_args()

    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

    track = CarTrack(args.hold)
    latest = {"msg": None}
    cond = threading.Condition()

    def on_image(msg):
        with cond:
            latest["msg"] = msg
            cond.notify()

    node = Node()
    if not node.subscribe(Image, args.in_topic, on_image):
        raise SystemExit(f"fpv: cannot subscribe to {args.in_topic}")
    pub = node.advertise(args.out_topic, Image)
    print(f"fpv: {args.in_topic} -> {args.out_topic}, zoom {args.zoom:g}, crop centered on the car",
          flush=True)

    frames = 0
    report = time.monotonic()
    try:
        while True:
            with cond:
                cond.wait(timeout=1.0)
                msg, latest["msg"] = latest["msg"], None
            if msg is None:
                continue
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.pixel_format_type == 1:
                img = buf.reshape(msg.height, msg.width).copy()
            else:
                img = buf.reshape(msg.height, msg.width, 3).copy()
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            frame = render(img, track, stamp, args.zoom)
            frames += 1
            pub.publish(_image_of(msg, frame))
            now = time.monotonic()
            if now - report >= 2.0:
                where = "no car" if track.cx is None else f"car {track.cx:.0f},{track.cy:.0f}"
                print(f"fpv: frames={frames} {where}", flush=True)
                report = now
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
