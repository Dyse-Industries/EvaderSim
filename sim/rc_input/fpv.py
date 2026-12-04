"""Straight-down view for the drive page: the whole bore RGB frame, smoothed.

The quad's raw cameras stay on their own topics. This publishes /fpv/bore_rgb:
the full frame (no crop, no zoom) with a light Gaussian blur to soften render
noise and aliasing. It does not look for the car.

    python3 -m rc_input.fpv
"""
import argparse
import threading

import numpy as np


def smooth(img, sigma):
    import cv2
    if sigma <= 0.0:
        return img
    return cv2.GaussianBlur(img, (0, 0), sigma)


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
    ap.add_argument("--in-topic", default="/borecam_rgb/image")
    ap.add_argument("--out-topic", default="/fpv/bore_rgb")
    ap.add_argument("--sigma", type=float, default=0.8, help="Gaussian blur in pixels, 0 turns it off")
    args = ap.parse_args()

    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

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
    print(f"fpv: {args.in_topic} -> {args.out_topic}, full frame, blur sigma {args.sigma:g} px", flush=True)

    try:
        while True:
            with cond:
                cond.wait(timeout=1.0)
                msg, latest["msg"] = latest["msg"], None
            if msg is None:
                continue
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.pixel_format_type == 1:
                img = buf.reshape(msg.height, msg.width)
            else:
                img = buf.reshape(msg.height, msg.width, 3)
            pub.publish(_image_of(msg, smooth(img, args.sigma)))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
