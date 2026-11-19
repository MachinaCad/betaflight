"""A minimal MSP v1 client over the SITL's TCP serial port (UART1, 5761 plus the port offset).

In lockstep the firmware answers only when its serial task runs in virtual time, so the client
never blocks: ``send`` queues a request and ``poll`` collects whatever replies have arrived while
the harness keeps stepping. Replies are matched to requests by command.
"""

from __future__ import annotations

import socket
import struct
import time

MSP_STATUS = 101
MSP_ATTITUDE = 108
MSP_ANALOG = 110
MSP_BOXIDS = 119
MSP_BATTERY_STATE = 130

BOX_ARM, BOX_ANGLE, BOX_HORIZON, BOX_FAILSAFE = 0, 1, 2, 27


def frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([len(payload), cmd]) + payload
    crc = 0
    for b in body:
        crc ^= b
    return b"$M<" + body + bytes([crc])


class Msp:
    def __init__(self, port: int, timeout: float = 10.0):
        t_end = time.monotonic() + timeout
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", port), timeout=1.0)
                break
            except OSError:
                if time.monotonic() > t_end:
                    raise
                time.sleep(0.05)
        self.sock.setblocking(False)
        self.buf = bytearray()
        self.replies: dict[int, bytes] = {}

    def close(self) -> None:
        self.sock.close()

    def send(self, cmd: int, payload: bytes = b"") -> None:
        self.replies.pop(cmd, None)
        self.sock.sendall(frame(cmd, payload))

    def poll(self) -> None:
        try:
            while chunk := self.sock.recv(4096):
                self.buf += chunk
        except BlockingIOError:
            pass
        while True:
            start = self.buf.find(b"$M")
            if start < 0 or len(self.buf) < start + 6:
                return
            size, cmd = self.buf[start + 3], self.buf[start + 4]
            end = start + 5 + size + 1
            if len(self.buf) < end:
                return
            direction = self.buf[start + 2]
            payload = bytes(self.buf[start + 5 : end - 1])
            crc = 0
            for b in self.buf[start + 3 : end - 1]:
                crc ^= b
            ok = crc == self.buf[end - 1]
            del self.buf[:end]
            if direction == ord(">") and ok:
                self.replies[cmd] = payload

    def reply(self, cmd: int) -> bytes | None:
        self.poll()
        return self.replies.get(cmd)


def parse_status(payload: bytes) -> dict:
    """MSP_STATUS: the packed box flags (all bytes) and the arming-disable flags."""
    flags = int.from_bytes(payload[6:10], "little")
    extra = payload[15] & 0x0F
    flags |= int.from_bytes(payload[16 : 16 + extra], "little") << 32
    at = 16 + extra
    count, arming = payload[at], struct.unpack_from("<I", payload, at + 1)[0]
    return {"box_flags": flags, "arming_disable_count": count, "arming_disable_flags": arming}


def parse_analog(payload: bytes) -> dict:
    _, mah, _, amps, volts = struct.unpack_from("<BHHhH", payload)
    return {"mah": mah, "amperage_ca": amps, "voltage_cv": volts}


def parse_battery_state(payload: bytes) -> dict:
    cells, _, _, mah, amps, state, volts = struct.unpack_from("<BHBHhBH", payload)
    return {"cells": cells, "mah": mah, "amperage_ca": amps, "state": state, "voltage_cv": volts}


def parse_attitude(payload: bytes) -> dict:
    roll, pitch, yaw = struct.unpack_from("<hhh", payload)
    return {"roll_deg": roll / 10.0, "pitch_deg": pitch / 10.0, "yaw_deg": float(yaw)}


def box_active(box_ids: bytes, box_flags: int, permanent_id: int) -> bool | None:
    """Whether a box (by permanent id) is active in MSP_STATUS's packed flags; None if absent."""
    if permanent_id not in box_ids:
        return None
    return bool(box_flags >> box_ids.index(permanent_id) & 1)
