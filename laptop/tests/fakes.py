"""Simulated hardware for the tests: servo bus, STM32 link, arm, gripper."""
from __future__ import annotations

import threading
import time

from gripper.feetech import (BROADCAST, PING, READ, SYNC_WRITE, WRITE, build_packet)
from gripper.link import Message


class FakeServoSerial:
    """Acts like servo board 1: answers PING, READ and WRITE packets and
    applies SYNC_WRITE, using a 128-byte register table per servo."""

    def __init__(self, ids, echo: bool = False):
        self.regs = {sid: bytearray(128) for sid in ids}
        self.echo = echo
        self.out = bytearray()
        self.written: list[bytes] = []
        for sid in ids:
            self.set_u16(sid, 9, 0)        # min position limit
            self.set_u16(sid, 11, 4095)    # max position limit
            self.set_u16(sid, 56, 2048)    # present position

    def set_u16(self, sid, addr, value):
        self.regs[sid][addr] = value & 0xFF
        self.regs[sid][addr + 1] = (value >> 8) & 0xFF

    def get_u16(self, sid, addr):
        r = self.regs[sid]
        return r[addr] | (r[addr + 1] << 8)

    # pyserial-like interface
    @property
    def in_waiting(self):
        return len(self.out)

    def reset_input_buffer(self):
        self.out.clear()

    def read(self, n=1):
        data = bytes(self.out[:n])
        del self.out[:n]
        return data

    def close(self):
        pass

    def write(self, packet: bytes):
        self.written.append(bytes(packet))
        if self.echo:
            self.out += packet
        sid, instr, params = packet[2], packet[4], packet[5:-1]
        if sid == BROADCAST and instr == SYNC_WRITE:
            addr, length = params[0], params[1]
            body = params[2:]
            for i in range(0, len(body), length + 1):
                tid = body[i]
                if tid in self.regs:
                    self.regs[tid][addr:addr + length] = body[i + 1:i + 1 + length]
                    if addr == 42:   # goal position: pretend the motor gets there at once
                        self.regs[tid][56:58] = body[i + 1:i + 3]
            return
        if sid not in self.regs:
            return                     # nobody answers
        if instr == PING:
            reply = b""
        elif instr == READ:
            addr, length = params[0], params[1]
            reply = bytes(self.regs[sid][addr:addr + length])
        elif instr == WRITE:
            addr = params[0]
            self.regs[sid][addr:addr + len(params) - 1] = params[1:]
            if addr == 42:
                self.regs[sid][56:58] = params[1:3]
            reply = b""
        else:
            return
        # status packet: FF FF ID LEN ERR PARAMS CHK (the instr byte is the error byte)
        status = build_packet(sid, 0, reply)
        self.out += status


class FakeSTM32Serial:
    """Acts like the STM32 firmware's text protocol (enough for the link)."""

    def __init__(self):
        self.out = bytearray()
        self.lock = threading.Lock()
        self.lines_in: list[str] = []
        self.tel_rows = 0

    def _say(self, line: str):
        with self.lock:
            self.out += (line + "\n").encode()

    def write(self, data: bytes):
        for line in data.decode().splitlines():
            self.lines_in.append(line)
            w = line.split()
            if not w:
                continue
            if w[0] == "PING":
                self._say("PONG")
            elif w[0] == "SET":
                self._say(f"ACK SET {w[1]}={w[2]}")
            elif w[0] == "TEL":
                self._say(f"ACK TEL {w[1]}")
                self._say("TELHDR,t_ms,state,attempt,target_n,force_n,fsr_ratio,servo_cmd,servo_pos,"
                          "servo_load,tof_mm,tof_status,tof_age_ms,n_active,sum,u_mm,v_mm")
                if w[1] != "0":
                    for i in range(3):
                        self._say(f"TEL,{1000 + 20 * i},IDLE,0,0.00,0.12{i},0.0500,1000,1001,3,"
                                  f"40,0,12,0,0,0.00,0.00")
            elif w[0] == "STATUS":
                self._say("STATUS state=IDLE attempt=0 jaw_set=1 fsr=1 servo=1 tof=1 array=1")
            elif w[0] == "FSRCAL":
                self._say("ACK FSRCAL")
            elif w[0] == "BAD":
                self._say("ERR unknown command BAD")
            else:
                self._say(f"ACK {w[0]}")

    def read(self, n=1):
        with self.lock:
            data = bytes(self.out[:n])
            del self.out[:n]
        if not data:
            time.sleep(0.005)
        return data

    def close(self):
        pass


# ------------------------------------------------- pick-and-place fakes --

class FakeArm:
    """Records fingertip moves; the fingertip goes exactly where asked."""

    def __init__(self, start=(100.0, 50.0, 120.0), base=(-60.0, 50.0), reach=240.0):
        self.base, self.reach = base, reach
        self.pos = tuple(start)
        self.moves: list[tuple[float, float, float]] = []
        self.joint_moves = []

    def tip(self):
        return self.pos

    def goal_for(self, x, y, z):
        from gripper.kinematics import Unreachable
        if (x - self.base[0]) ** 2 + (y - self.base[1]) ** 2 > self.reach ** 2:
            raise Unreachable("too far")
        return [2048] * 5

    def move_to(self, x, y, z, speed_mm_s=None, start=None, settle_s=0.15, stop_if=None):
        self.goal_for(x, y, z)
        x0, y0, z0 = start if start is not None else self.pos
        if stop_if is not None and stop_if():
            # stopped halfway along the line
            x, y, z = (x0 + x) / 2, (y0 + y) / 2, (z0 + z) / 2
        self.pos = (x, y, z)
        self.moves.append(self.pos)
        return self.pos

    def jump_to(self, x, y, z):
        self.goal_for(x, y, z)
        self.pos = (x, y, z)
        self.moves.append(self.pos)

    def move_relative(self, dz, speed_mm_s=None, reference=None):
        x, y, z = reference if reference is not None else self.pos
        self.move_to(x, y, z + dz)
        return x, y, z + dz

    def move_joints(self, raw, wait=True):
        self.joint_moves.append(list(raw))

    def torque(self, on):
        pass

    def close(self):
        pass


class FakeGripper:
    """Plays the STM32's part of the grasp sequence (Fig. 7).

    hold_on_attempt: the test lift succeeds on this attempt (None = never)
    misaligned:      the array says the object is off center
    max_attempts:    ABORT after this many failed lifts
    slip_in_transport: report SLIP once the arm starts carrying
    object_top_mm:   height of the object's top; the ToF sees
                     (fingertip z + tof_offset) - object_top
    """

    def __init__(self, arm: FakeArm, hold_on_attempt=1, misaligned=False, max_attempts=4,
                 slip_in_transport=False, object_top_mm=30.0, tof_offset_mm=10.0, tof_valid=True):
        self.arm = arm
        self.hold_on = hold_on_attempt
        self.misaligned = misaligned
        self.max_attempts = max_attempts
        self.slip = slip_in_transport
        self.top = object_top_mm
        self.offset = tof_offset_mm
        self.tof_valid = tof_valid
        self.queue: list[Message] = []
        self.sent: list[str] = []
        self.state = "IDLE"
        self.attempt = 0
        self.target = 1.0
        self.slip_sent = False

    def _evt(self, name, **fields):
        raw = "EVT " + name + "".join(f" {k}={v}" for k, v in fields.items())
        self.queue.append(Message("EVT", name, dict(fields), raw, time.time()))

    # interface used by Sequence
    def latest_tel(self):
        z = self.arm.pos[2]
        return {"laptop_time": time.time(), "tof_mm": (z + self.offset) - self.top,
                "tof_status": 0 if self.tof_valid else 4, "tof_age_ms": 10}

    def set_telemetry(self, hz):
        pass

    def status(self, timeout_s=2.0):
        return Message("STATUS", "", {"jaw_set": 1.0, "state": "IDLE"}, "STATUS state=IDLE jaw_set=1", time.time())

    def apply_settings(self, settings):
        self.settings = getattr(self, "settings", {})
        self.settings.update(settings)

    def note(self, text):
        self.notes = getattr(self, "notes", [])
        self.notes.append(text)

    def close(self):
        pass

    def send(self, cmd):
        self.sent.append(cmd)
        if cmd == "RELEASE":
            self.state = "IDLE"
            self._evt("OPEN")
        elif cmd == "GRASP":
            self.attempt = 1
            self.target = 1.0
            self._evt("CONTACT", force=0.31)
            if self.misaligned:
                self._evt("MISALIGNED", n=3, u=6.0, v=0.5)
                self._evt("OPEN")
                return
            self.state = "WAIT_LIFT"
            self._evt("READY_TO_LIFT", attempt=self.attempt, target=self.target)
        elif cmd == "LIFTED":
            assert self.state == "WAIT_LIFT", "LIFTED sent at the wrong time"
            if self.hold_on is not None and self.attempt >= self.hold_on:
                self.state = "TRANSPORT"
                self._evt("HELD", attempt=self.attempt, dd=0.2)
            else:
                self.state = "WAIT_LOWER"
                self._evt("NOT_HELD", attempt=self.attempt, dd=4.5, reason="tof")
        elif cmd == "LOWERED":
            assert self.state == "WAIT_LOWER", "LOWERED sent at the wrong time"
            if self.attempt >= self.max_attempts:
                self.state = "IDLE"
                self._evt("ABORT", reason="retry_limit", attempt=self.attempt)
                self._evt("OPEN")
                return
            self.attempt += 1
            self.target *= 1.5
            self._evt("RETRY", attempt=self.attempt, target=round(self.target, 2))
            self.state = "WAIT_LIFT"
            self._evt("READY_TO_LIFT", attempt=self.attempt, target=round(self.target, 2))

    def command(self, cmd, timeout_s=2.0):
        self.send(cmd)
        return Message("ACK", cmd, {}, "ACK " + cmd, time.time())

    def wait_for(self, kinds=("EVT",), names=None, timeout_s=5.0):
        for i, m in enumerate(self.queue):
            if m.kind in kinds and (names is None or m.name in names):
                return self.queue.pop(i)
        raise TimeoutError(f"the fake STM32 has nothing matching {names}; sent so far: {self.sent}")

    def drain(self):
        out = list(self.queue)
        self.queue.clear()
        if self.slip and self.state == "TRANSPORT" and not self.slip_sent:
            self.slip_sent = True
            out.append(Message("EVT", "SLIP", {"dd": 3.1}, "EVT SLIP dd=3.1", time.time()))
        return out
