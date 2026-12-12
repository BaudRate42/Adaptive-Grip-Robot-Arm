"""Camera-to-table calibration (Section IV-G).

    python -m gripper.tools.calibrate_camera

Put small marks on the table at the positions listed under camera >
marks_mm in config.yaml (mark A is the origin; measure the others with a
ruler). Fix the camera in its mount; it must not move after this.

A window shows the camera. Click the center of each mark in the order
listed (A, B, C, D, ...). Press Backspace to undo a click, Enter to finish,
Esc to quit without saving. The mapping is saved to data/camera_cal.json.
"""
from __future__ import annotations

import argparse
import time

import cv2

from ..config import load_config, save_json
from ..vision import Camera, TableMap


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    marks = cfg["camera"]["marks_mm"]
    names = list(marks.keys())
    table_pts = [marks[n] for n in names]
    if len(names) < 4:
        print("config.yaml needs at least 4 marks")
        return

    cam = Camera(int(cfg["camera"]["index"]), int(cfg["camera"]["width"]), int(cfg["camera"]["height"]))
    cam.open()
    clicks: list[tuple[int, int]] = []

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < len(names):
            clicks.append((x, y))

    win = "calibrate camera"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    saved = False
    while True:
        frame = cam.read()
        view = frame.copy()
        for i, (x, y) in enumerate(clicks):
            cv2.circle(view, (x, y), 6, (0, 0, 255), 2)
            cv2.putText(view, names[i], (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        prompt = f"click mark {names[len(clicks)]}" if len(clicks) < len(names) else "press Enter to save"
        cv2.putText(view, prompt, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        cv2.imshow(win, view)
        key = cv2.waitKey(30) & 0xFF
        if key == 27:
            break
        if key == 8 and clicks:
            clicks.pop()
        if key in (13, 10) and len(clicks) == len(names):
            tm = TableMap.from_points(clicks, table_pts)
            errs = tm.reprojection_errors(clicks, table_pts)
            save_json(cfg["camera"]["calibration_file"], {
                "homography": tm.H.tolist(),
                "image_points": clicks,
                "table_points": table_pts,
                "mark_names": names,
                "image_size": [int(frame.shape[1]), int(frame.shape[0])],
                "date": time.strftime("%Y-%m-%d %H:%M"),
            })
            print("Saved. Mapping error at each mark (mm): " + ", ".join(f"{e:.1f}" for e in errs))
            if len(names) == 4:
                print("(With exactly 4 marks the error is always 0. Add a 5th mark to check accuracy.)")
            saved = True
            break
    cam.close()
    cv2.destroyAllWindows()
    if saved:
        print("Check: move a small object around and run  python -m gripper.tools.jog --where-camera")


if __name__ == "__main__":
    main()
