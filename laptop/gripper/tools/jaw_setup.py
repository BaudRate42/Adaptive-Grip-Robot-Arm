"""Measures the jaw's open and closed positions (open_pos and limit_pos).

    python -m gripper.tools.jaw_setup

The STM32 will not grasp until these two numbers are set, because it has to
know which way "closing" is and how far the jaw may go. This tool:
  1. turns the gripper motor off so you can move the jaw by hand,
  2. records the fully open position and the position where the
     fingertips just touch,
  3. keeps a small margin from both ends (so the motor never pushes into
     its own stop or presses the fingertips together),
  4. writes open_pos and limit_pos into config.yaml,
  5. turns the motor on and moves the jaw open and closed once to show it.
"""
from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

from ..config import load_config, resolve
from ..link import GripperLink

OPEN_MARGIN = 15     # counts kept away from the fully open stop
CLOSE_MARGIN = 30    # counts kept away from fingertips touching (about 2.6 degrees)
STEADY_SECONDS = 1.0
MOVE_PAUSE_S = 1.2


def steady_position(link: GripperLink, seconds: float | None = None) -> int:
    seconds = STEADY_SECONDS if seconds is None else seconds
    vals = []
    end = time.time() + seconds
    while time.time() < end:
        t = link.latest_tel()
        if t and t.get("servo_pos", -1) >= 0:
            vals.append(t["servo_pos"])
        time.sleep(0.05)
    if not vals:
        raise RuntimeError("no jaw position in telemetry: is the gripper servo connected to servo board 2?")
    vals.sort()
    return int(vals[len(vals) // 2])


def write_setting(config_path: Path, name: str, value: int) -> None:
    text = config_path.read_text(encoding="utf-8")
    new, n = re.subn(rf"^(\s*{name}:\s*)-?\d+", rf"\g<1>{value}", text, count=1, flags=re.MULTILINE)
    if n != 1:
        raise RuntimeError(f"could not find '{name}:' in {config_path}")
    config_path.write_text(new, encoding="utf-8")


def main(argv=None, serial_obj=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    link = GripperLink(cfg["ports"]["gripper"], resolve(cfg.get("log_dir", "logs")), serial_obj=serial_obj)
    link.open()
    try:
        if not link.ping():
            print("No answer from the STM32. Check the micro-USB cable and that the firmware is running.")
            return
        link.drain()
        link.set_telemetry(20)
        link.command("TORQUE 0")
        print(__doc__)
        input("Open the jaw by hand as far as it goes, hold it there, press Enter...")
        p_open = steady_position(link)
        print(f"  fully open: {p_open}")
        input("Close the jaw by hand until the fingertips just touch, hold, press Enter...")
        p_closed = steady_position(link)
        print(f"  fingertips touching: {p_closed}")

        span = p_closed - p_open
        if abs(span) < 50 + OPEN_MARGIN + CLOSE_MARGIN:
            print("The two positions are too close together. Was the jaw moved? Nothing saved.")
            return
        direction = 1 if span > 0 else -1
        open_pos = p_open + direction * OPEN_MARGIN
        limit_pos = p_closed - direction * CLOSE_MARGIN
        print(f"Using open_pos = {open_pos}, limit_pos = {limit_pos} "
              f"(closing makes the number {'bigger' if direction > 0 else 'smaller'}).")

        config_path = Path(cfg["_path"])
        write_setting(config_path, "open_pos", open_pos)
        write_setting(config_path, "limit_pos", limit_pos)
        print(f"Saved to {config_path}")

        link.command(f"SET open_pos {open_pos}")
        link.command(f"SET limit_pos {limit_pos}")
        input("Let go of the jaw and press Enter; it will open, close, and open again...")
        link.command("TORQUE 1")
        for target in (open_pos, limit_pos, open_pos):
            link.command(f"JAW {target}")
            time.sleep(MOVE_PAUSE_S)
        print("Done. If the jaw moved the wrong way or hit something, run this again.")
    finally:
        link.close()


if __name__ == "__main__":
    main()
