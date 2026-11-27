"""MAVLink session helpers for simulation scenarios."""
import time

from pymavlink import mavutil


def connect(url, source_system=255, timeout=120):
    m = mavutil.mavlink_connection(url, source_system=source_system)
    m.wait_heartbeat(timeout=timeout)
    return m


def set_interval(m, msgid, interval_us):
    m.mav.command_long_send(m.target_system, m.target_component, 511, 0, msgid, interval_us, 0, 0, 0, 0, 0)


def command(m, cmd, *params, timeout=3):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)
    end = time.time() + timeout
    while time.time() < end:  # ignore acknowledgements of earlier commands
        ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=max(0.0, end - time.time()))
        if ack and ack.command == cmd:
            return ack.result
    return None


def set_mode(m, mode):
    return command(m, 176, 1, mode)


def arm(m, value=True):
    return command(m, 400, 1 if value else 0, 0 if value else 21196)


def mode_now(m, timeout=3):
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=timeout)
    return (hb.custom_mode, bool(hb.base_mode & 128)) if hb else (None, None)


def pump(m, duration, on_text=None):
    """Read messages for `duration` seconds; return the latest of each type."""
    end = time.time() + duration
    last = {}
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=0.05)
        if msg is None:
            continue
        last[msg.get_type()] = msg
        if on_text and msg.get_type() == "STATUSTEXT":
            on_text(msg.text)
    return last
