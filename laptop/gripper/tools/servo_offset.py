"""Moves the gripper servo's zero point so the jaw never crosses 0/4095.

    python -m gripper.tools.servo_offset --port COM10

Why: the servo counts 0 to 4095 per turn, then rolls over. If the jaw's
travel crosses that rollover, the count jumps between 0 and 4095 partway
through closing. The firmware compares positions as plain numbers, so it
then drives the jaw the wrong way into its end stops. This tool measures the
jaw's travel and sets the servo's Homing_Offset so the middle of the travel
reads 2047, which keeps the whole travel far from 0 and 4095.

Connection: servo board 2 in USB mode (jumper on B) with its USB-C cable to
the laptop and the 5 V supply on. Unplug the DISC1 first so nothing else
talks on the bus. Afterwards put the jumper back on A, unplug board 2's USB,
and run jaw_setup again (the old open_pos and limit_pos no longer apply).

Feetech STS3215 facts used here (the same as LeRobot's tables):
    Present_Position = Actual_Position - Homing_Offset   (wraps to 0..4095)
    Homing_Offset   register 31, 2 bytes, sign-magnitude, sign in bit 11
    Lock            register 55 (0 = EEPROM writable, 1 = locked)
    Min/Max_Position_Limit  registers 9 and 11
"""
from __future__ import annotations

import argparse
import sys
import time

from ..feetech import (MAX_POS_LIMIT, MIN_POS_LIMIT, PRESENT_POSITION, TORQUE_ENABLE,
                       FeetechBus, ServoError)

HOMING_OFFSET = 31
OPERATING_MODE = 33
LOCK = 55
COUNTS = 4096
CENTER = 2047
SIGN_BIT = 11
MAX_OFFSET = (1 << SIGN_BIT) - 1      # 2047
MIN_TRAVEL = 200                      # counts; less means the jaw was not moved


def decode_sm(raw: int, bit: int = SIGN_BIT) -> int:
    """Sign-magnitude register value to a signed number."""
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


def encode_sm(value: int, bit: int = SIGN_BIT) -> int:
    """Signed number to a sign-magnitude register value."""
    if abs(value) > (1 << bit) - 1:
        raise ValueError(f"offset {value} does not fit in {bit} bits")
    return ((1 << bit) | -value) if value < 0 else value


def plan(open_pos: int, closed_pos: int, old_offset: int) -> dict:
    """Works out the new Homing_Offset from the two measured jaw positions.

    The jaw's real travel is the shorter way around the circle between the
    two readings (a gripper turns well under half a turn).
    """
    d = (closed_pos - open_pos) % COUNTS
    if d <= COUNTS // 2:
        direction, travel = 1, d
    else:
        direction, travel = -1, COUNTS - d
    end = open_pos + direction * travel
    crosses = end < 0 or end > COUNTS - 1
    mid = (open_pos + direction * (travel // 2)) % COUNTS

    # Present_new = Present_old - (new_offset - old_offset); put mid at CENTER.
    new_offset = old_offset + (mid - CENTER)
    new_offset = ((new_offset + COUNTS // 2) % COUNTS) - COUNTS // 2   # -2048..2047
    if new_offset < -MAX_OFFSET:
        new_offset = -MAX_OFFSET          # 1 count off center; harmless
    shift = new_offset - old_offset
    return {
        "travel": travel,
        "degrees": travel * 360.0 / COUNTS,
        "crosses": crosses,
        "closing": "bigger" if direction > 0 else "smaller",
        "new_offset": new_offset,
        "new_open": (open_pos - shift) % COUNTS,
        "new_closed": (closed_pos - shift) % COUNTS,
    }


def read_steady(bus: FeetechBus, sid: int, n: int = 7) -> int:
    vals = sorted(bus.read_u16(sid, PRESENT_POSITION) for _ in range(n))
    return vals[n // 2]


def ask(prompt: str) -> str:
    return input(prompt).strip().lower()


def main(argv=None, bus: FeetechBus | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", required=bus is None, help="servo board COM port, e.g. COM10")
    ap.add_argument("--id", type=int, default=6, help="servo ID (gripper is 6)")
    ap.add_argument("--baud", type=int, default=1_000_000)
    args = ap.parse_args(argv)
    sid = args.id

    bus = bus or FeetechBus(args.port, args.baud)
    try:
        bus.open()
        if not bus.ping(sid):
            print(f"Servo {sid} did not answer on {args.port}. Check: board jumper on B (USB mode), "
                  "5 V supply on, servo plugged into this board.")
            return 1

        bus.write_u8(sid, TORQUE_ENABLE, 0)
        old_offset = decode_sm(bus.read_u16(sid, HOMING_OFFSET))
        lo, hi = bus.read_u16(sid, MIN_POS_LIMIT), bus.read_u16(sid, MAX_POS_LIMIT)
        mode = bus.read_u8(sid, OPERATING_MODE)
        print(f"Servo {sid}: homing offset {old_offset}, position limits {lo}..{hi}, mode {mode}")
        if mode != 0:
            print("  Note: mode is not 0 (position mode). The firmware expects position mode.")

        print("\nThe motor is off. Move the jaw by hand.")
        input("Open the jaw fully, hold it there, press Enter...")
        p_open = read_steady(bus, sid)
        input("Close it until the fingertips just touch, hold, press Enter...")
        p_closed = read_steady(bus, sid)
        print(f"  open {p_open}, closed {p_closed}")

        p = plan(p_open, p_closed, old_offset)
        if p["travel"] < MIN_TRAVEL:
            print("The jaw barely moved between the two readings. Nothing changed.")
            return 1
        print(f"  travel {p['travel']} counts ({p['degrees']:.0f} degrees), "
              f"{'CROSSES' if p['crosses'] else 'does not cross'} the 0/4095 rollover")
        print(f"\nNew homing offset {p['new_offset']} (was {old_offset}).")
        print(f"After the change: open reads about {p['new_open']}, closed about {p['new_closed']} "
              f"(closing makes the number {p['closing']}).")
        if (lo, hi) != (0, COUNTS - 1):
            print(f"The position limits ({lo}..{hi}) will be reset to 0..4095, because the old ones "
                  "were measured with the old offset. The firmware keeps its own jaw limits.")
        if ask("Write this to the servo? [y/N] ") != "y":
            print("Nothing changed.")
            return 1

        bus.write_u8(sid, LOCK, 0)                     # allow EEPROM writes
        time.sleep(0.02)
        bus.write_u16(sid, HOMING_OFFSET, encode_sm(p["new_offset"]))
        time.sleep(0.05)
        if (lo, hi) != (0, COUNTS - 1):
            bus.write_u16(sid, MIN_POS_LIMIT, 0)
            time.sleep(0.05)
            bus.write_u16(sid, MAX_POS_LIMIT, COUNTS - 1)
            time.sleep(0.05)
        bus.write_u8(sid, LOCK, 1)                     # save and lock
        time.sleep(0.05)

        got = decode_sm(bus.read_u16(sid, HOMING_OFFSET))
        if got != p["new_offset"]:
            print(f"Read back offset {got}, expected {p['new_offset']}. Run this again.")
            return 1
        print("Saved.")

        print("\nCheck: move the jaw again by hand.")
        input("Open the jaw fully, hold, press Enter...")
        a = read_steady(bus, sid)
        input("Close until the fingertips touch, hold, press Enter...")
        b = read_steady(bus, sid)
        plain = abs(b - a)
        ok = abs(plain - p["travel"]) <= 60 and min(a, b) > 100 and max(a, b) < COUNTS - 100
        print(f"  open {a}, closed {b}, difference {plain} counts")
        if ok:
            print("No rollover in the jaw's travel now.")
            print("Next: jumper back on A, unplug board 2's USB, plug the DISC1 back in, "
                  "then run  python -m gripper.tools.jaw_setup")
            return 0
        print("The readings still look wrong. Send these numbers to whoever is helping you.")
        return 1
    except ServoError as e:
        print(f"Servo error: {e}")
        return 1
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
