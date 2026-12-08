"""Unconditional raw-MAVLink v2 LAND burst for emergency/teardown shutdown."""

from __future__ import annotations

import socket
import struct
import time

# ArduCopter custom mode 9 = LAND; MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1.
_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
_ARDUPILOT_LAND_CUSTOM_MODE = 9
_MAV_CMD_NAV_LAND = 21

# MAVLink v2 message IDs and CRC_EXTRA bytes.
_MSG_ID_SET_MODE = 11
_CRC_EXTRA_SET_MODE = 89
_MSG_ID_COMMAND_LONG = 76
_CRC_EXTRA_COMMAND_LONG = 152


def _mavlink_crc(buf: bytes, crc_extra: int) -> int:
    """X.25 CRC-16 with MAVLink CRC_EXTRA byte."""
    crc = 0xFFFF
    for b in (*buf, crc_extra):
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def _encode_v2(
    msg_id: int, payload: bytes, crc_extra: int, seq: int, sys_id: int = 255, comp_id: int = 190
) -> bytes:
    """Encode one MAVLink v2 frame."""
    header = struct.pack(
        "<BBBBBBBHB",
        0xFD,
        len(payload),
        0,
        0,
        seq & 0xFF,
        sys_id,
        comp_id,
        msg_id & 0xFFFF,
        (msg_id >> 16) & 0xFF,
    )
    crc = _mavlink_crc(header[1:] + payload, crc_extra)
    return header + payload + struct.pack("<H", crc)


def encode_land_burst(
    target_system: int = 1, target_component: int = 1, seq_start: int = 0
) -> bytes:
    """Pre-encoded MAVLink v2 SET_MODE(LAND) + COMMAND_LONG(MAV_CMD_NAV_LAND) pair."""
    set_mode_payload = struct.pack(
        "<IBB",
        _ARDUPILOT_LAND_CUSTOM_MODE,
        target_system,
        _MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    )
    cmd_long_payload = struct.pack(
        "<fffffffHBBB",
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        _MAV_CMD_NAV_LAND,
        target_system,
        target_component,
        0,
    )
    f1 = _encode_v2(_MSG_ID_SET_MODE, set_mode_payload, _CRC_EXTRA_SET_MODE, seq_start)
    f2 = _encode_v2(_MSG_ID_COMMAND_LONG, cmd_long_payload, _CRC_EXTRA_COMMAND_LONG, seq_start + 1)
    return f1 + f2


def send_raw_land_burst(
    endpoints: tuple[tuple[str, int], ...] = (("127.0.0.1", 5790), ("127.0.0.1", 5762)),
    *,
    repeats: int = 3,
    interval_s: float = 0.02,
    timeout_s: float = 0.05,
) -> int:
    """Best-effort non-blocking TCP burst of raw MAVLink LAND frames. Returns bytes sent."""
    total = 0
    for i in range(repeats):
        frames = encode_land_burst(seq_start=i * 2)
        for host, port in endpoints:
            try:
                with socket.create_connection((host, port), timeout=timeout_s) as sock:
                    sock.settimeout(timeout_s)
                    sock.sendall(frames)
                    total += len(frames)
            except OSError:
                pass
        if i + 1 < repeats:
            time.sleep(interval_s)
    return total
