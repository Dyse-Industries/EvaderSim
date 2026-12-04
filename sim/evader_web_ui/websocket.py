"""Just enough of RFC 6455 for a browser page talking to the bridge.

Text, ping and close frames from one client; no extensions, no fragmentation
(browsers send small JSON messages as single frames).
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import struct

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
OP_TEXT, OP_CLOSE, OP_PING, OP_PONG = 0x1, 0x8, 0x9, 0xA
MAX_MESSAGE = 64 * 1024


class ConnectionClosed(Exception):
    """The peer or the socket closed the WebSocket."""


def accept_key(client_key: str) -> str:
    """The Sec-WebSocket-Accept value for a client key."""
    digest = hashlib.sha1((client_key + GUID).encode()).digest()
    return base64.b64encode(digest).decode()


def handshake_response(client_key: str) -> bytes:
    """The HTTP 101 response that completes the opening handshake."""
    return (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept_key(client_key)}\r\n\r\n"
    ).encode()


def encode_frame(payload: bytes, opcode: int = OP_TEXT, mask: bytes | None = None) -> bytes:
    """Encode one final frame. Servers send unmasked; clients pass a 4-byte mask."""
    head = bytes([0x80 | opcode])
    n = len(payload)
    mask_bit = 0x80 if mask else 0
    if n < 126:
        head += bytes([mask_bit | n])
    elif n < 1 << 16:
        head += bytes([mask_bit | 126]) + struct.pack("!H", n)
    else:
        head += bytes([mask_bit | 127]) + struct.pack("!Q", n)
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        head += mask
    return head + payload


async def read_frame(reader: asyncio.StreamReader) -> tuple[int, bytes]:
    """Read one frame and return its opcode and payload."""
    try:
        b0, b1 = await reader.readexactly(2)
        n = b1 & 0x7F
        if n == 126:
            (n,) = struct.unpack("!H", await reader.readexactly(2))
        elif n == 127:
            (n,) = struct.unpack("!Q", await reader.readexactly(8))
        if n > MAX_MESSAGE:
            raise ConnectionClosed(f"message of {n} bytes is too large")
        mask = await reader.readexactly(4) if b1 & 0x80 else None
        payload = await reader.readexactly(n)
    except (asyncio.IncompleteReadError, ConnectionError) as exc:
        raise ConnectionClosed(str(exc)) from exc
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return b0 & 0x0F, payload


class WebSocket:
    """One browser socket after the opening handshake."""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """Keep the socket's reader and writer."""
        self.reader, self.writer = reader, writer
        self.closed = False

    async def recv(self) -> str:
        """Return the next text message, answering pings along the way."""
        while True:
            opcode, payload = await read_frame(self.reader)
            if opcode == OP_TEXT:
                return payload.decode()
            if opcode == OP_PING:
                await self._send(payload, OP_PONG)
            elif opcode == OP_CLOSE:
                self.closed = True
                raise ConnectionClosed("client closed the connection")

    async def send(self, text: str) -> None:
        """Send one text message."""
        await self._send(text.encode(), OP_TEXT)

    async def _send(self, payload: bytes, opcode: int) -> None:
        if self.closed:
            return
        try:
            self.writer.write(encode_frame(payload, opcode))
            await self.writer.drain()
        except ConnectionError as exc:
            self.closed = True
            raise ConnectionClosed(str(exc)) from exc

    async def close(self) -> None:
        """Send a close frame and close the socket."""
        if not self.closed:
            try:
                self.writer.write(encode_frame(b"", OP_CLOSE))
                await self.writer.drain()
            except ConnectionError:
                pass
        self.closed = True
        self.writer.close()
