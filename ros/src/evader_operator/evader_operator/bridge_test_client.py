"""Scripted stand-in for the control page, for checking the bridge without a browser.

Holds the given keys (or gamepad axes) for a while, then lets go:

    python3 -m evader_operator.bridge_test_client --vehicle car --keys w d --seconds 2
    python3 -m evader_operator.bridge_test_client --vehicle quad --axis left_y=1 --axis left_x=1 --seconds 3

Without --hold-open the client closes the connection at the end, which the
bridge reports as a controller error.
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import logging
import os
import sys
import time
from typing import Any

from .browser_websocket import OP_TEXT, encode_frame, read_frame

log = logging.getLogger(__name__)


async def connect(host: str, port: int) -> tuple[asyncio.StreamReader, asyncio.StreamWriter]:
    """Open a WebSocket to the bridge and return the reader and writer."""
    reader, writer = await asyncio.open_connection(host, port)
    key = base64.b64encode(os.urandom(16)).decode()
    writer.write(
        (
            f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode()
    )
    await writer.drain()
    status = await reader.readuntil(b"\r\n\r\n")
    if b" 101 " not in status.split(b"\r\n", 1)[0]:
        raise RuntimeError(f"handshake failed: {status!r}")
    return reader, writer


def send(writer: asyncio.StreamWriter, obj: dict[str, Any]) -> None:
    """Send one JSON object as a text frame."""
    writer.write(encode_frame(json.dumps(obj).encode(), OP_TEXT, mask=os.urandom(4)))


async def run(args: argparse.Namespace) -> None:
    """Hold the requested input, then let go."""
    reader, writer = await connect(args.host, args.port)
    send(writer, {"type": "hello", "vehicle": args.vehicle})
    axes = {}
    for item in args.axis:
        name, _, value = item.partition("=")
        axes[name] = float(value)
    source = "keyboard" if args.keys else "gamepad"

    async def show_status() -> None:
        while True:
            _, payload = await read_frame(reader)
            msg = json.loads(payload)
            if msg.get("type") == "refused":
                log.info(f"refused: {msg['reason']}")
                return
            v = msg["vehicles"][args.vehicle]
            log.info(f"paused={msg['paused']} error={v['error']} pwm={v['pwm'][:8]}")

    status_task = asyncio.create_task(show_status())
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        send(
            writer,
            {
                "type": "input",
                "source": source,
                "connected": True,
                "keys": args.keys,
                "axes": axes,
                "buttons": dict.fromkeys(args.button, True),
            },
        )
        await writer.drain()
        await asyncio.sleep(0.02)
    # let go of everything
    send(
        writer,
        {
            "type": "input",
            "source": source,
            "connected": True,
            "keys": [],
            "axes": dict.fromkeys(axes, 0.0),
            "buttons": {},
        },
    )
    await writer.drain()
    if args.hold_open:
        await asyncio.sleep(args.hold_open)
    status_task.cancel()
    writer.close()


def main() -> None:
    """Parse arguments and run the scripted controller."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--vehicle", required=True)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--keys", nargs="*", default=[], help="keys to hold, e.g. w d")
    ap.add_argument("--axis", action="append", default=[], help="gamepad axis, e.g. left_y=1")
    ap.add_argument("--button", action="append", default=[], help="gamepad button to press")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument(
        "--hold-open",
        type=float,
        default=0.0,
        help="seconds to keep sending nothing afterwards (triggers the timeout)",
    )
    asyncio.run(run(ap.parse_args()))


if __name__ == "__main__":
    main()
