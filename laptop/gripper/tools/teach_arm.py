"""Teaches the arm where the table is (Section IV-G).

    python -m gripper.tools.teach_arm             teach new points and fit
    python -m gripper.tools.teach_arm --refit     fit again from the saved points
    python -m gripper.tools.teach_arm --park      only record a new park pose

The motors go limp (torque off) so you can move the arm by hand.
HOLD THE ARM before pressing Enter at the first prompt: it will sag.

For every prompt, move the arm so the point midway between the two open
fingertips touches the spot asked for, with the gripper pointing roughly
straight down, then press Enter. Keep the wrist roll the way you want the
jaws to face during grasps; the arm keeps that roll for every move.

  Round 1: touch each table mark (height 0).
  Round 2: stand a ruler upright on each mark (zero end on the table) and
           hold the fingertip point against it at the height you choose.
  Park:    move the arm out of the camera's view; it waits there.

The fit finds the arm's zero offsets, motor directions, base position and
fingertip length from these touches, so the arm and the camera share the
same table coordinates. A typical result is 2 to 4 mm of error.
"""
from __future__ import annotations

import argparse
import time

import numpy as np

from ..arm import Arm, JOINTS
from ..config import load_config, load_json, resolve, save_json
from ..feetech import FeetechBus
from ..kinematics import ArmModel, fit, point_errors

GOOD_RMS_MM = 4.0
BAD_POINT_MM = 8.0


def read_steady(arm: Arm, n: int = 5) -> list[int]:
    """Median of a few readings, so a shaky hand does not matter."""
    reads = []
    for _ in range(n):
        reads.append(arm.read_raw())
        time.sleep(0.03)
    return [int(v) for v in np.median(np.array(reads), axis=0)]


def ask_enter(prompt: str) -> bool:
    """Returns False if the user typed 's' to skip this point."""
    text = input(prompt + "  [Enter = record, s = skip] ").strip().lower()
    return text != "s"


def teach_points(arm: Arm, marks: dict) -> list[dict]:
    samples = []
    print("\nRound 1: touch each mark on the table.")
    for name, (x, y) in marks.items():
        if ask_enter(f"  Fingertip point on mark {name} ({x}, {y}) mm, height 0."):
            samples.append({"raw": read_steady(arm), "xyz": [float(x), float(y), 0.0], "label": f"{name}@0"})
    while True:
        text = input("\nRound 2: height on the ruler to use, in mm (for example 60): ").strip()
        try:
            h = float(text)
            if 20 <= h <= 200:
                break
        except ValueError:
            pass
        print("  type a number between 20 and 200")
    for name, (x, y) in marks.items():
        if ask_enter(f"  Fingertip point against the ruler on mark {name} at {h:.0f} mm."):
            samples.append({"raw": read_steady(arm), "xyz": [float(x), float(y), h], "label": f"{name}@{h:.0f}"})
    print("\nExtra points are optional. They help if the error is high.")
    while True:
        text = input("  Type 'x y z' in mm for another touched point, or Enter to finish: ").strip()
        if not text:
            break
        try:
            x, y, z = (float(v) for v in text.replace(",", " ").split())
        except ValueError:
            print("  three numbers please, for example: 100 75 0")
            continue
        if ask_enter(f"  Fingertip point at ({x:.0f}, {y:.0f}, {z:.0f}) mm."):
            samples.append({"raw": read_steady(arm), "xyz": [x, y, z], "label": "extra"})
    return samples


def report_fit(model: ArmModel, samples: list[dict]) -> None:
    errs = point_errors(model, samples)
    print("\nFit result")
    print(f"  typical error (rms): {model.rms_mm:.1f} mm")
    for s, e in zip(samples, errs):
        flag = "   <- check this touch" if e > BAD_POINT_MM else ""
        print(f"  {s.get('label', ''):10s} error {e:4.1f} mm{flag}")
    print(f"  motor directions {model.signs}, fingertip length L3 = {model.L3:.0f} mm, "
          f"base at ({model.xb:.0f}, {model.yb:.0f}) mm, shoulder height {model.h0:.0f} mm")
    if model.rms_mm > GOOD_RMS_MM:
        print("  The error is high. Redo the touches more carefully, or add extra points\n"
              "  spread over the workspace, then run this again.")


def do_fit(cfg: dict, samples: list[dict]) -> ArmModel:
    print(f"\nFitting the arm model to {len(samples)} points (this takes a few seconds)...")
    model = fit(samples)
    model.save(resolve(cfg["arm"]["model_file"]))
    report_fit(model, samples)
    print(f"Saved the arm model to {cfg['arm']['model_file']}")
    return model


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--refit", action="store_true", help="fit again from the saved points, no teaching")
    ap.add_argument("--park", action="store_true", help="only record a new park pose")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    teach_path = resolve(cfg["arm"]["teach_file"])
    old = load_json(teach_path) if teach_path.exists() else {}

    if args.refit:
        if not old.get("samples"):
            print("No saved points yet. Run without --refit first.")
            return
        do_fit(cfg, old["samples"])
        return

    bus = FeetechBus(cfg["ports"]["arm"], int(cfg["arm"].get("baud", 1_000_000)))
    arm = Arm(bus, cfg["arm"], None)
    arm.connect()
    print(__doc__)
    input("HOLD THE ARM, then press Enter to turn the motors off...")
    arm.torque(False)
    try:
        samples = old.get("samples", []) if args.park else teach_points(arm, cfg["camera"]["marks_mm"])
        input("\nPark: move the arm out of the camera's view, then press Enter.")
        park_raw = read_steady(arm)
        save_json(teach_path, {"samples": samples, "park_raw": park_raw,
                               "joints": JOINTS, "date": time.strftime("%Y-%m-%d %H:%M")})
        print(f"Saved the touches and park pose to {cfg['arm']['teach_file']}")
        input("Keep holding the arm. Press Enter to turn the motors on (they hold this pose)...")
    finally:
        arm.torque(True)
        arm.close()
    if not args.park:
        if len(samples) < 6:
            print("Fewer than 6 points were recorded; cannot fit. Run this again.")
            return
        do_fit(cfg, samples)
        print("\nNext: check the result with  python -m gripper.tools.jog  and the command  marks")


if __name__ == "__main__":
    main()
