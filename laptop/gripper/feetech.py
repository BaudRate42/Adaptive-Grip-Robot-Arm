"""Feetech STS3215 servo protocol, for arm motors 1 to 5 on servo board 1.

Board 1 stays in USB mode (Section III), so it shows up as a COM port and
this module talks to the motors directly at 1,000,000 baud. It does not need
LeRobot. The calibration LeRobot already did (homing offsets and position
limits) is stored inside each motor, so it still applies.

Packet format (same as the firmware's sts_packet.c):
    instruction: FF FF ID LEN INSTR PARAMS... CHK
    status:      FF FF ID LEN ERROR PARAMS... CHK
    LEN = len(PARAMS) + 2, CHK = ~(ID + LEN + INSTR/ERROR + sum(PARAMS)) & 0xFF
Two-byte register values are sent low byte first.
"""
from __future__ import annotations

import time
from dataclasses import dataclass

# instructions
PING = 0x01
READ = 0x02
WRITE = 0x03
SYNC_READ = 0x82
SYNC_WRITE = 0x83
BROADCAST = 0xFE

# STS3215 registers
MIN_POS_LIMIT = 9
MAX_POS_LIMIT = 11
TORQUE_ENABLE = 40
ACCELERATION = 41
GOAL_POSITION = 42
GOAL_SPEED = 46
TORQUE_LIMIT = 48
PRESENT_POSITION = 56
PRESENT_LOAD = 60
MOVING = 66


class ServoError(RuntimeError):
    """A servo did not answer or answered with a bad packet."""


def checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def build_packet(servo_id: int, instr: int, params: bytes = b"") -> bytes:
    body = bytes([servo_id, len(params) + 2, instr]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


def u16(value: int) -> bytes:
    value &= 0xFFFF
    return bytes([value & 0xFF, value >> 8])


@dataclass
class Status:
    servo_id: int
    error: int
    params: bytes


def find_status(buf: bytes, servo_id: int, sent: bytes | None = None) -> tuple[Status | None, int]:
    """Looks for the status packet from servo_id in buf.

    Skips an exact copy (echo) of the request if the board sends one back.
    Returns (status, bytes_used); status is None if more bytes are needed.
    Raises ServoError if a packet from servo_id has a bad checksum.
    """
    i = 0
    while i + 4 <= len(buf):
        if buf[i] != 0xFF or buf[i + 1] != 0xFF:
            i += 1
            continue
        pid, plen = buf[i + 2], buf[i + 3]
        if pid == 0xFF or plen < 2:
            i += 1
            continue
        total = 4 + plen
        if i + total > len(buf):
            return None, i
        packet = buf[i:i + total]
        if sent is not None and packet == sent:
            i += total
            continue
        if pid != servo_id:
            i += total
            continue
        if checksum(packet[2:-1]) != packet[-1]:
            raise ServoError(f"bad checksum from servo {servo_id}")
        return Status(pid, packet[4], bytes(packet[5:-1])), i + total
    return None, i


class FeetechBus:
    """One serial port with several STS3215 servos on it."""

    def __init__(self, port: str, baud: int = 1_000_000, timeout_s: float = 0.03, serial_obj=None):
        self.port = port
        self.baud = baud
        self.timeout_s = timeout_s
        self._ser = serial_obj

    # ------------------------------------------------------------ port --
    def open(self) -> None:
        if self._ser is None:
            import serial  # pyserial
            self._ser = serial.Serial(self.port, self.baud, timeout=0)
        time.sleep(0.05)
        self._ser.reset_input_buffer()

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    # ------------------------------------------------------- low level --
    def _read_until(self, servo_id: int, sent: bytes) -> Status:
        buf = b""
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            waiting = getattr(self._ser, "in_waiting", 0)
            chunk = self._ser.read(waiting or 1)
            if chunk:
                buf += chunk
                status, _ = find_status(buf, servo_id, sent)
                if status is not None:
                    return status
        raise ServoError(f"no reply from servo {servo_id} on {self.port}")

    def transact(self, servo_id: int, instr: int, params: bytes = b"", retries: int = 2) -> Status:
        packet = build_packet(servo_id, instr, params)
        last: Exception | None = None
        for _ in range(retries + 1):
            self._ser.reset_input_buffer()
            self._ser.write(packet)
            try:
                return self._read_until(servo_id, packet)
            except ServoError as e:
                last = e
        raise last  # type: ignore[misc]

    # ----------------------------------------------------- single servo --
    def ping(self, servo_id: int) -> bool:
        try:
            self.transact(servo_id, PING, retries=1)
            return True
        except ServoError:
            return False

    def read(self, servo_id: int, address: int, length: int) -> bytes:
        st = self.transact(servo_id, READ, bytes([address, length]))
        if len(st.params) < length:
            raise ServoError(f"short reply from servo {servo_id}")
        return st.params[:length]

    def read_u16(self, servo_id: int, address: int) -> int:
        d = self.read(servo_id, address, 2)
        return d[0] | (d[1] << 8)

    def read_u8(self, servo_id: int, address: int) -> int:
        return self.read(servo_id, address, 1)[0]

    def write(self, servo_id: int, address: int, data: bytes) -> None:
        self.transact(servo_id, WRITE, bytes([address]) + bytes(data))

    def write_u8(self, servo_id: int, address: int, value: int) -> None:
        self.write(servo_id, address, bytes([value & 0xFF]))

    def write_u16(self, servo_id: int, address: int, value: int) -> None:
        self.write(servo_id, address, u16(value))

    # ------------------------------------------------------ many servos --
    def sync_write(self, address: int, values: dict[int, bytes]) -> None:
        """Writes the same register on several servos in one packet (no reply)."""
        if not values:
            return
        length = len(next(iter(values.values())))
        params = bytes([address, length])
        for sid, data in values.items():
            if len(data) != length:
                raise ValueError("all sync-write values must be the same length")
            params += bytes([sid]) + bytes(data)
        self._ser.write(build_packet(BROADCAST, SYNC_WRITE, params))

    def set_goal_positions(self, goals: dict[int, int]) -> None:
        self.sync_write(GOAL_POSITION, {sid: u16(int(round(p))) for sid, p in goals.items()})

    def read_positions(self, ids: list[int]) -> dict[int, int]:
        return {sid: self.read_u16(sid, PRESENT_POSITION) for sid in ids}

    def read_limits(self, servo_id: int) -> tuple[int, int]:
        return self.read_u16(servo_id, MIN_POS_LIMIT), self.read_u16(servo_id, MAX_POS_LIMIT)

    def set_torque(self, ids: list[int], on: bool) -> None:
        for sid in ids:
            self.write_u8(sid, TORQUE_ENABLE, 1 if on else 0)

    def is_moving(self, ids: list[int]) -> bool:
        return any(self.read_u8(sid, MOVING) for sid in ids)
