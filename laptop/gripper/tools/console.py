"""Interactive console for the STM32 gripper controller.

    python -m gripper.tools.console            (port from config.yaml)
    python -m gripper.tools.console --port COM7 --no-settings

Type firmware commands (STATUS, GRASP, LIFTED, RELEASE, TORQUE 0, ...).
Replies and events are printed as they arrive. Extra console commands:
    !tel      show the latest telemetry row
    !watch    print a short telemetry line twice a second (Enter stops it)
    !quit     leave
Everything is logged in the logs folder, so bench tests (Section III) can be
analyzed later with  python -m gripper.tools.analyze_log.
"""
from __future__ import annotations

import argparse
import threading
import time

from ..config import load_config, resolve
from ..link import GripperLink, connect_gripper


def watch(link: GripperLink, stop: threading.Event) -> None:
    while not stop.is_set():
        t = link.latest_tel()
        if t:
            print(f"  {t.get('state', '?'):10s} force={t.get('force_n', 0):5.2f} N "
                  f"target={t.get('target_n', 0):4.2f} servo={t.get('servo_pos', 0):5.0f} "
                  f"tof={t.get('tof_mm', 0):4.0f} mm array n={t.get('n_active', 0):2.0f} "
                  f"u={t.get('u_mm', 0):5.1f} v={t.get('v_mm', 0):5.1f}")
        time.sleep(0.5)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--port", default=None, help="override the gripper port from config.yaml")
    ap.add_argument("--no-settings", action="store_true",
                    help="do not send config.yaml settings (useful before the jaw positions are known)")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    if args.port:
        cfg["ports"]["gripper"] = args.port

    if args.no_settings:
        link = GripperLink(cfg["ports"]["gripper"], resolve(cfg.get("log_dir", "logs")), echo=True)
        link.open()
        link.send("TEL 20")
    else:
        link = connect_gripper(cfg, echo=True)
    print(f"Connected to {cfg['ports']['gripper']}. Type HELP for a reminder, !quit to leave.")
    link.send("STATUS")
    try:
        while True:
            line = input("> ").strip()
            if not line:
                continue
            if line == "!quit":
                break
            if line == "!tel":
                print(link.latest_tel())
                continue
            if line == "!watch":
                stop = threading.Event()
                th = threading.Thread(target=watch, args=(link, stop), daemon=True)
                th.start()
                input()
                stop.set()
                continue
            if line.upper() == "HELP":
                print(__doc__)
                print("Firmware commands: PING VER STATUS GRASP LIFTED LOWERED RELEASE STOP CLEAR "
                      "TARE TEL <hz> SET <name> <value> CFG? FSRCAL? TORQUE <0|1> JAW <pos>")
                continue
            link.send(line)
            time.sleep(0.1)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()
