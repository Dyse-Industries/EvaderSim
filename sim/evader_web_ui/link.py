"""Read arm state and the flight-mode switch from a vehicle.

SITL's third serial port speaks MAVLink (5763 for the quad, 5773 for the
car; the companion's mavlink-router holds the second, and SITL serves one
client per port). This listens there and reads the six mode-switch parameters. It sends
a heartbeat and parameter reads only: no mode change, no arm command, and
no RC override.
"""

from __future__ import annotations

import asyncio
import struct
import time

# MAVLink 2 CRC extras for the messages this module handles.
CRC_EXTRA = {
    0: 50,  # HEARTBEAT
    1: 124,  # SYS_STATUS
    20: 214,  # PARAM_REQUEST_READ
    22: 220,  # PARAM_VALUE
    76: 152,  # COMMAND_LONG
}
AUTOPILOT_ARDUPILOT = 3
COMP_AUTOPILOT = 1
MAV_CMD_COMPONENT_ARM_DISARM = 400

# Mode numbers that exist on the pinned ArduCopter / ArduRover. A switch
# position whose parameter is not in this table does not select a mode.
COPTER_MODES = {
    0: "Stabilize",
    1: "Acro",
    2: "AltHold",
    3: "Auto",
    4: "Guided",
    5: "Loiter",
    6: "RTL",
    7: "Circle",
    9: "Land",
    11: "Drift",
    13: "Sport",
    14: "Flip",
    15: "Autotune",
    16: "PosHold",
    17: "Brake",
    18: "Throw",
    19: "AvoidADSB",
    20: "GuidedNoGPS",
    21: "SmartRTL",
    22: "FlowHold",
    23: "Follow",
    24: "ZigZag",
    25: "SystemID",
    26: "Autorotate",
    27: "AutoRTL",
    28: "Turtle",
}
ROVER_MODES = {
    0: "Manual",
    1: "Acro",
    3: "Steering",
    4: "Hold",
    5: "Loiter",
    6: "Follow",
    7: "Simple",
    9: "Circle",
    10: "Auto",
    11: "RTL",
    12: "SmartRTL",
    15: "Guided",
    16: "Initialising",
}
MODE_NAMES = {"copter": COPTER_MODES, "rover": ROVER_MODES}
PARAM_PREFIX = {"copter": "FLTMODE", "rover": "MODE"}


def x25(data: bytes) -> int:
    """MAVLink X.25 checksum."""
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode(
    msgid: int, payload: bytes, crc_extra: int, seq: int, sysid: int = 255, compid: int = 190
) -> bytes:
    """One MAVLink 2 frame. Trailing zero bytes are omitted, as MAVLink 2 requires."""
    trimmed = payload.rstrip(b"\x00")
    header = bytes([len(trimmed), 0, 0, seq & 0xFF, sysid & 0xFF, compid & 0xFF])
    header += struct.pack("<I", msgid)[:3]
    body = header + trimmed
    crc = x25(body + bytes([crc_extra]))
    return bytes([0xFD]) + body + struct.pack("<H", crc)


def gcs_heartbeat(seq: int) -> bytes:
    """A ground-station heartbeat: not armed, not a flight controller."""
    payload = struct.pack("<IBBBBB", 0, 6, 8, 0, 0, 3)  # custom, type GCS, autopilot invalid
    return encode(0, payload, CRC_EXTRA[0], seq)


def param_request(seq: int, target: int, name: str) -> bytes:
    """Ask one vehicle for one named parameter."""
    payload = struct.pack("<hBB16s", -1, target, COMP_AUTOPILOT, name.encode().ljust(16, b"\x00"))
    return encode(20, payload, CRC_EXTRA[20], seq)


def command_long(seq: int, target: int, command: int, param1: float) -> bytes:
    """One COMMAND_LONG frame to the vehicle autopilot component."""
    payload = struct.pack(
        "<fffffffHBBB",
        param1,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        command,
        target,
        COMP_AUTOPILOT,
        0,
    )
    return encode(76, payload, CRC_EXTRA[76], seq)


class Parser:
    """Pull MAVLink 2 frames out of a byte stream."""

    def __init__(self) -> None:
        """Start with an empty receive buffer."""
        self.buf = bytearray()

    def feed(self, data: bytes) -> list[tuple[int, int, int, bytes]]:
        """Take some bytes and return every complete frame they finish."""
        self.buf.extend(data)
        out = []
        while self.buf:
            if self.buf[0] != 0xFD:
                del self.buf[0]
                continue
            if len(self.buf) < 10:
                break
            length = self.buf[1]
            signature = 13 if self.buf[2] & 0x01 else 0
            total = 10 + length + 2 + signature
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            msgid = int.from_bytes(frame[7:10], "little")
            extra = CRC_EXTRA.get(msgid)
            if extra is None:
                # Not a message this reader decodes. Trust the length and move on.
                del self.buf[:total]
                continue
            body = frame[1 : 10 + length]
            crc = struct.unpack_from("<H", frame, 10 + length)[0]
            if x25(body + bytes([extra])) != crc:
                del self.buf[0]
                continue
            out.append((frame[5], frame[6], msgid, frame[10 : 10 + length]))
            del self.buf[:total]
        return out


class VehicleLink:
    """Arm flag, current mode name, and the six switch-position names."""

    def __init__(self, mode_set: str, vehicle_sysid: int | None = None) -> None:
        """Use the copter or rover mode table, and this vehicle's system id when given."""
        if mode_set not in MODE_NAMES:
            raise ValueError(mode_set)
        self.mode_set = mode_set
        # The autopilot forwards other systems' heartbeats (MAVLink_routing.cpp sends every
        # heartbeat on all channels), so with the companion's router on another port the car's
        # heartbeat reaches the quad's port and the other way round. Only this system counts.
        self.vehicle_sysid = vehicle_sysid
        self.names = MODE_NAMES[mode_set]
        self.wanted = [f"{PARAM_PREFIX[mode_set]}{i}" for i in range(1, 7)]
        self.got: dict[str, int] = {}
        self.slots: list[str | None] | None = None
        self.armed: bool | None = None
        self.mode: str | None = None
        self.sysid: int | None = None
        self.battery_pct: float | None = None
        self.voltage_v: float | None = None
        self.tx: asyncio.Queue[bytes] = asyncio.Queue()

    def clear_live(self) -> None:
        """Drop the live arm flag, mode, and battery. Switch names stay; they are parameters."""
        self.armed = None
        self.mode = None
        self.sysid = None
        self.battery_pct = None
        self.voltage_v = None

    def on_frame(self, sysid: int, compid: int, msgid: int, payload: bytes) -> None:
        """Update arm state, mode, battery, or a switch parameter from one autopilot frame."""
        if compid != COMP_AUTOPILOT:
            return
        if self.vehicle_sysid is not None and sysid != self.vehicle_sysid:
            return
        if msgid == 0:
            self._heartbeat(sysid, payload)
        elif msgid == 1:
            self._sys_status(payload)
        elif msgid == 22:
            self._param(payload)

    def _heartbeat(self, sysid: int, payload: bytes) -> None:
        custom, _type, autopilot, base, _status, _version = struct.unpack(
            "<IBBBBB", payload.ljust(9, b"\x00")[:9]
        )
        if autopilot != AUTOPILOT_ARDUPILOT:
            return
        self.sysid = sysid
        self.armed = bool(base & 128)
        self.mode = self.names.get(custom)

    def _sys_status(self, payload: bytes) -> None:
        """Read battery voltage and remaining percentage from SYS_STATUS."""
        if len(payload) < 19:
            return
        _load, voltage_mv, _current, remaining = struct.unpack_from("<HHhb", payload, 12)
        self.voltage_v = None if voltage_mv == 65535 else voltage_mv / 1000.0
        self.battery_pct = None if remaining < 0 else float(remaining)

    def _param(self, payload: bytes) -> None:
        if self.slots is not None:
            return
        value, _count, _index, raw, _ptype = struct.unpack(
            "<fHH16sB", payload.ljust(25, b"\x00")[:25]
        )
        name = raw.split(b"\x00", 1)[0].decode("ascii", "replace")
        if name not in self.wanted:
            return
        self.got[name] = round(value)
        if all(n in self.got for n in self.wanted):
            self.slots = [self.names.get(self.got[n]) for n in self.wanted]

    async def arm(self, armed: bool) -> bool:
        """Queue an arm or disarm command for this vehicle."""
        if self.sysid is None:
            return False
        seq = int(time.monotonic() * 1000) & 0xFF
        await self.tx.put(
            command_long(
                seq,
                self.sysid,
                MAV_CMD_COMPONENT_ARM_DISARM,
                1.0 if armed else 0.0,
            )
        )
        return True

    async def serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """Read one connection until it closes."""
        parser = Parser()
        seq = 0
        last_tx = 0.0
        while True:
            try:
                data = await asyncio.wait_for(reader.read(4096), 1.0)
            except TimeoutError:
                data = None
            except (ConnectionError, OSError):
                return
            if data == b"":
                return
            if data:
                for frame in parser.feed(data):
                    self.on_frame(*frame)
            now = time.monotonic()
            if now - last_tx < 1.0:
                continue
            last_tx = now
            try:
                # Heartbeat first, so a vehicle that waits for a ground station still talks.
                # Parameter reads start once its own heartbeat has given us a system id.
                writer.write(gcs_heartbeat(seq))
                seq = (seq + 1) & 0xFF
                if self.sysid is not None and self.slots is None:
                    for name in self.wanted:
                        if name not in self.got:
                            writer.write(param_request(seq, self.sysid, name))
                            seq = (seq + 1) & 0xFF
                while not self.tx.empty():
                    writer.write(await self.tx.get())
                await writer.drain()
            except (ConnectionError, OSError):
                return
