"""Moves the arm by hand-typed commands, and checks the camera mapping.

    python -m gripper.tools.jog                  arm commands (below)
    python -m gripper.tools.jog --where-camera   camera check (no arm needed)

Arm commands (positions in table mm, z = fingertip height above the table):
    where             print the motor positions and fingertip position
    goto X Y Z        move the fingertip in a straight line
    up N / down N     move straight up or down by N mm
    marks             visit every mark and stop 5 mm above it (accuracy check)
    park              go to the park pose
    limp / hold       motors off (HOLD THE ARM) / motors on
    quit

Camera check: press  b  with the workspace empty to take the background
photo, then put an object down. The window shows the object's center and
its table position. Crosses are drawn where the marks should be; if they
do not sit on the marks, run calibrate_camera again. q quits.
"""
from __future__ import annotations

import argparse

from ..config import load_config, resolve
from ..kinematics import ArmModel, Unreachable


def camera_check(cfg: dict) -> None:
    import cv2

    from ..vision import Camera, detect_object, load_table_map, workspace_mask

    tm = load_table_map(cfg)
    marks = cfg["camera"]["marks_mm"]
    cam = Camera(int(cfg["camera"]["index"]), int(cfg["camera"]["width"]), int(cfg["camera"]["height"]))
    cam.open()
    background = None
    mask = None
    ref_h = float(cfg["objects"].get("ref_height_mm", 0))
    while True:
        frame = cam.read()
        view = frame.copy()
        for name, (x, y) in marks.items():
            u, v = tm.to_image(x, y)
            cv2.drawMarker(view, (int(u), int(v)), (255, 0, 0), cv2.MARKER_CROSS, 20, 2)
            cv2.putText(view, name, (int(u) + 8, int(v) + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
        if background is None:
            cv2.putText(view, "empty the workspace, press b", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        else:
            det = detect_object(frame, background, mask, int(cfg["camera"]["diff_threshold"]),
                                float(cfg["camera"]["min_area_px"]))
            if det is not None:
                cv2.drawContours(view, [det.contour], -1, (0, 255, 255), 2)
                u, v = det.center_px
                x, y = tm.to_table(u, v, height_mm=ref_h)
                cv2.circle(view, (int(u), int(v)), 5, (0, 0, 255), -1)
                cv2.putText(view, f"({x:.0f}, {y:.0f}) mm  {det.area_px:.0f} px", (int(u) + 10, int(v) - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imshow("camera check", view)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q") or key == 27:
            break
        if key == ord("b"):
            background = cam.read_average(8)
            mask = workspace_mask(background.shape, tm, list(marks.values()),
                                  float(cfg["camera"]["workspace_margin_mm"]))
    cam.close()
    cv2.destroyAllWindows()


def arm_console(cfg: dict) -> None:
    from ..arm import ArmError, connect_arm
    from ..pick_and_place import park

    model_path = resolve(cfg["arm"]["model_file"])
    model = ArmModel.load(model_path) if model_path.exists() else None
    if model is None:
        print("No arm model yet: only where (motor positions), park, limp and hold work.")
    arm = connect_arm(cfg, model)
    arm.torque(True)
    hover = float(cfg["arm"].get("hover_height_mm", 120))
    print(__doc__)
    try:
        while True:
            words = input("jog> ").strip().lower().split()
            if not words:
                continue
            cmd, nums = words[0], words[1:]
            try:
                values = [float(v) for v in nums]
                if cmd == "quit":
                    break
                elif cmd == "where":
                    raw = arm.read_raw()
                    print(f"  motors {raw}")
                    if model is not None:
                        x, y, z, pitch = model.fk(raw)
                        print(f"  fingertip ({x:.1f}, {y:.1f}, {z:.1f}) mm, tool pitch {pitch:.0f} deg")
                elif cmd == "goto" and len(values) == 3:
                    arm.move_to(*values)
                elif cmd in ("up", "down") and len(values) == 1:
                    arm.move_relative(values[0] if cmd == "up" else -values[0])
                elif cmd == "marks":
                    for name, (x, y) in cfg["camera"]["marks_mm"].items():
                        arm.jump_to(x, y, hover)
                        arm.move_to(x, y, 5.0, speed_mm_s=float(cfg["arm"].get("fine_speed_mm_s", 10)),
                                    start=(x, y, hover))
                        input(f"  above mark {name}: the fingertip point should be 5 mm above it. Enter for next...")
                        arm.move_to(x, y, hover, start=(x, y, 5.0))
                elif cmd == "park":
                    park(arm, cfg)
                elif cmd == "limp":
                    input("  HOLD THE ARM, then press Enter...")
                    arm.torque(False)
                elif cmd == "hold":
                    arm.torque(True)
                else:
                    print("  unknown command; see the list above")
            except (Unreachable, ArmError) as e:
                print(f"  not moving: {e}")
            except ValueError:
                print("  numbers please, for example: goto 100 75 60")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        arm.close()


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--where-camera", action="store_true", help="camera check instead of arm commands")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    if args.where_camera:
        camera_check(cfg)
    else:
        arm_console(cfg)


if __name__ == "__main__":
    main()
