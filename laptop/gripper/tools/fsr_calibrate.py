"""Calibrates the installed FSR with known weights (Section IV-B, Table 3).

    python -m gripper.tools.fsr_calibrate

Turn the gripper so the moving jaw's pad faces up and is level. For each
weight, rest it centered on the pad (over the rigid disc), wait for the
prompt, and type its mass in grams. Start with 0 (nothing on the pad). Use
6 or more weights spread from about 30 g up to the heaviest you have
(1 kg reaches about 9.8 N, the top of the FSR's range).

The table is saved to data/fsr_table.json and uploaded to the STM32; it is
uploaded again automatically every time the laptop connects.
"""
from __future__ import annotations

import argparse
import time

from ..config import load_config, save_json
from ..link import GripperLink, connect_gripper

G = 9.81
AVERAGE_SECONDS = 3.0


def average_ratio(link: GripperLink, seconds: float | None = None) -> tuple[float, float]:
    seconds = AVERAGE_SECONDS if seconds is None else seconds
    values = []
    last_t = None
    end = time.time() + seconds
    while time.time() < end:
        t = link.latest_tel()
        if t and t.get("laptop_time") != last_t:
            last_t = t.get("laptop_time")
            values.append(float(t["fsr_ratio"]))
        time.sleep(0.01)
    if not values:
        raise RuntimeError("no telemetry received")
    mean = sum(values) / len(values)
    spread = max(values) - min(values)
    return mean, spread


def make_monotonic(points: list[tuple[float, float]]) -> list[list[float]]:
    """Sorts by force and keeps only points whose ratio keeps rising."""
    pts = sorted(points, key=lambda p: (p[1], p[0]))
    table = []
    for ratio, newtons in pts:
        if table and ratio <= table[-1][0]:
            print(f"  skipping {newtons:.2f} N: its reading ({ratio:.4f}) is not above the previous one")
            continue
        table.append([round(ratio, 4), round(newtons, 3)])
    return table


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    link = connect_gripper(cfg, echo=False)
    link.set_telemetry(50)
    points: list[tuple[float, float]] = []
    print(__doc__)
    try:
        while True:
            text = input("Mass on the pad in grams (or 'done'): ").strip().lower()
            if text == "done":
                break
            try:
                grams = float(text)
            except ValueError:
                print("  type a number, e.g. 200")
                continue
            print("  hold still...")
            time.sleep(AVERAGE_SECONDS / 3)
            ratio, spread = average_ratio(link)
            newtons = grams / 1000.0 * G
            points.append((ratio, newtons))
            print(f"  {grams:.0f} g = {newtons:.2f} N -> reading {ratio:.4f} (wobble {spread:.4f})")
    finally:
        link.set_telemetry(int(cfg["gripper_settings"].get("tel_hz", 20)))

    table = make_monotonic(points)
    if len(table) < 2:
        print("Need at least 2 good points; nothing saved.")
        link.close()
        return
    if len(table) > 12:
        table = [table[round(i * (len(table) - 1) / 11)] for i in range(12)]
    path = save_json(cfg.get("fsr_table_file", "data/fsr_table.json"),
                     {"table": table, "date": time.strftime("%Y-%m-%d %H:%M")})
    link.load_fsr_table(table)
    link.send("FSRCAL?")
    time.sleep(0.3)
    print(f"Saved {len(table)} points to {path} and loaded them into the STM32.")
    link.close()


if __name__ == "__main__":
    main()
