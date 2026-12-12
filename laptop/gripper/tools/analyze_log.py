"""Plots a logged run and summarizes it (for the tests in Section III).

    python -m gripper.tools.analyze_log                 newest run in logs/
    python -m gripper.tools.analyze_log logs/run_20261028_141500_tel.csv
    python -m gripper.tools.analyze_log --tof-noise     ToF noise check

Every program that talks to the STM32 writes two files to logs/:
    run_<date>_tel.csv      telemetry rows (force, jaw, ToF, array)
    run_<date>_events.txt   events and commands with the laptop's time

The plot shows force and target force, the jaw position, the ToF distance
and the array contact point, with every event marked. It is saved as a PNG
next to the log.

--tof-noise: run the console with the gripper holding still and an object
under the ToF for about 10 seconds first. This prints how much the ToF
reading wobbles, which is what the slip threshold d_th has to stay above.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

from ..config import load_config, resolve

EVENT_COLORS = {"HELD": "green", "NOT_HELD": "red", "SLIP": "red", "FAULT": "black",
                "ABORT": "black", "MISALIGNED": "orange", "READY_TO_LIFT": "blue"}


def newest_log(log_dir: Path) -> Path:
    logs = sorted(log_dir.glob("run_*_tel.csv"))
    if not logs:
        raise SystemExit(f"no logs in {log_dir}")
    return logs[-1]


def load_tel(path: Path) -> list[dict]:
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            out = {}
            for k, v in row.items():
                try:
                    out[k] = float(v)
                except (TypeError, ValueError):
                    out[k] = v
            rows.append(out)
    return rows


def load_events(tel_path: Path) -> list[tuple[float, str]]:
    path = tel_path.with_name(tel_path.name.replace("_tel.csv", "_events.txt"))
    events = []
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            stamp, _, text = line.partition(" ")
            try:
                events.append((float(stamp), text))
            except ValueError:
                continue
    return events


def summarize(events: list[tuple[float, str]]) -> None:
    grasps = []
    current = None
    for _, text in events:
        words = text.split()
        if text.startswith("-> GRASP"):
            current = {"tries": 0, "result": "unfinished", "detail": ""}
            grasps.append(current)
        elif words[:1] == ["EVT"] and current is not None and len(words) > 1:
            name = words[1]
            if name == "READY_TO_LIFT":
                current["tries"] += 1
            if name in ("HELD", "ABORT", "MISALIGNED", "NO_CONTACT", "FAULT"):
                current["result"] = name
                current["detail"] = " ".join(words[2:])
            if name == "SLIP":
                current["result"] += " then SLIP"
    if not grasps:
        print("No grasps in this log.")
        return
    print(f"{len(grasps)} grasp(s):")
    for i, g in enumerate(grasps, 1):
        print(f"  {i}: {g['result']:12s} test lifts {g['tries']}  {g['detail']}")


def tof_noise(rows: list[dict], n_avg: int) -> None:
    vals = [r["tof_mm"] for r in rows if r.get("tof_status") == 0 and isinstance(r.get("tof_mm"), float)]
    if len(vals) < 20:
        print("Not enough valid ToF readings in this log.")
        return
    mean = sum(vals) / len(vals)
    std = math.sqrt(sum((v - mean) ** 2 for v in vals) / (len(vals) - 1))
    # The slip test compares two averages of n_avg readings each, so the
    # wobble of their difference is std * sqrt(2 / n_avg).
    diff_std = std * math.sqrt(2.0 / n_avg)
    print(f"ToF over {len(vals)} readings: mean {mean:.1f} mm, std {std:.2f} mm, "
          f"min {min(vals):.0f}, max {max(vals):.0f}")
    print(f"Wobble of the before/after difference ({n_avg}-reading averages): {diff_std:.2f} mm")
    print(f"d_th should be well above that; 4 times it is {4 * diff_std:.2f} mm. "
          "Pick d_th from this and from the slip tests, not from this number alone.")


def plot(rows: list[dict], events: list[tuple[float, str]], out_png: Path, show: bool) -> None:
    import matplotlib.pyplot as plt

    t0 = rows[0]["laptop_time"]
    t = [r["laptop_time"] - t0 for r in rows]

    def col(name):
        return [r.get(name) if isinstance(r.get(name), float) else float("nan") for r in rows]

    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    ax[0].plot(t, col("force_n"), label="force (N)")
    ax[0].plot(t, col("target_n"), "--", label="target (N)")
    ax[0].set_ylabel("N")
    ax[0].legend(loc="upper left")
    ax[1].plot(t, col("servo_pos"), label="jaw position")
    ax[1].plot(t, col("servo_cmd"), "--", label="jaw command")
    ax[1].set_ylabel("servo counts")
    ax[1].legend(loc="upper left")
    tof = [r["tof_mm"] if r.get("tof_status") == 0 else float("nan") for r in rows]
    ax[2].plot(t, tof, label="ToF (mm)")
    ax[2].set_ylabel("mm")
    ax[2].legend(loc="upper left")
    ax[3].plot(t, col("u_mm"), label="contact u (mm)")
    ax[3].plot(t, col("v_mm"), label="contact v (mm)")
    ax[3].plot(t, col("n_active"), ":", label="active points")
    ax[3].set_xlabel("time (s)")
    ax[3].legend(loc="upper left")
    for stamp, text in events:
        words = text.split()
        if words[:1] != ["EVT"] or len(words) < 2:
            continue
        x = stamp - t0
        color = EVENT_COLORS.get(words[1], "gray")
        for a in ax:
            a.axvline(x, color=color, alpha=0.4, lw=1)
        ax[0].text(x, ax[0].get_ylim()[1], words[1], rotation=90, va="top", fontsize=7, color=color)
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    print(f"Plot saved to {out_png}")
    if show:
        plt.show()


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?", help="a run_*_tel.csv file (default: newest)")
    ap.add_argument("--config", default=None)
    ap.add_argument("--tof-noise", action="store_true")
    ap.add_argument("--no-show", action="store_true", help="save the plot without opening a window")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    path = Path(args.log) if args.log else newest_log(resolve(cfg.get("log_dir", "logs")))
    rows = load_tel(path)
    events = load_events(path)
    print(f"Log: {path}  ({len(rows)} telemetry rows, {len(events)} event lines)")
    if args.tof_noise:
        tof_noise(rows, int(cfg["gripper_settings"].get("n_hold", 10)))
        return
    summarize(events)
    if rows:
        plot(rows, events, path.with_suffix(".png"), show=not args.no_show)


if __name__ == "__main__":
    main()
