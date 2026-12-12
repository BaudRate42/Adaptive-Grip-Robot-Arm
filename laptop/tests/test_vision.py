import cv2
import numpy as np
import pytest

from gripper.vision import TableMap, detect_object, workspace_mask

MARKS = [(0, 0), (200, 0), (200, 150), (0, 150)]
# a tilted camera view: table mm -> image px
H_TRUE = np.array([[2.1, 0.35, 330.0],
                   [-0.12, 1.75, 260.0],
                   [0.0002, 0.0009, 1.0]])


def table_to_image(x, y):
    p = H_TRUE @ np.array([x, y, 1.0])
    return p[0] / p[2], p[1] / p[2]


def test_mapping_from_clicked_marks():
    clicks = [table_to_image(x, y) for x, y in MARKS]
    tm = TableMap.from_points(clicks, MARKS)
    for x, y in [(37, 120), (150, 20), (100, 75)]:
        u, v = table_to_image(x, y)
        mx, my = tm.to_table(u, v)
        assert abs(mx - x) < 0.05 and abs(my - y) < 0.05
        iu, iv = tm.to_image(x, y)
        assert abs(iu - u) < 0.05 and abs(iv - v) < 0.05
    assert max(tm.reprojection_errors(clicks, MARKS)) < 0.01


def test_height_correction_uses_similar_triangles():
    clicks = [table_to_image(x, y) for x, y in MARKS]
    cam = (100.0, -250.0, 600.0)
    tm = TableMap.from_points(clicks, MARKS, camera_xyz_mm=cam)
    u, v = table_to_image(150, 50)
    x, y = tm.to_table(u, v, height_mm=25)
    # true = C + (seen - C) * (H - h) / H with H = 600 and h = 25
    k = (600.0 - 25.0) / 600.0
    assert x == pytest.approx(100.0 + (150.0 - 100.0) * k, abs=0.05)
    assert y == pytest.approx(-250.0 + (50.0 + 250.0) * k, abs=0.05)


def test_detects_the_object_center():
    rng = np.random.default_rng(0)
    background = np.full((720, 1280, 3), 140, np.uint8)
    background = cv2.add(background, rng.integers(0, 8, background.shape, dtype=np.uint8))
    frame = background.copy()
    cv2.circle(frame, (700, 400), 40, (40, 60, 200), -1)
    det = detect_object(frame, background, diff_threshold=35, min_area_px=800)
    assert det is not None
    assert abs(det.center_px[0] - 700) < 1.5 and abs(det.center_px[1] - 400) < 1.5
    assert det.area_px == pytest.approx(np.pi * 40 ** 2, rel=0.1)


def test_ignores_things_outside_the_workspace_and_small_specks():
    clicks = [table_to_image(x, y) for x, y in MARKS]
    tm = TableMap.from_points(clicks, MARKS)
    background = np.full((720, 1280, 3), 140, np.uint8)
    frame = background.copy()
    cv2.circle(frame, (20, 20), 40, (0, 0, 0), -1)            # outside the marks
    u, v = (int(c) for c in table_to_image(100, 75))
    cv2.circle(frame, (u, v), 5, (0, 0, 0), -1)               # a speck inside
    mask = workspace_mask(frame.shape, tm, MARKS, 20)
    assert detect_object(frame, background, mask, 35, 800) is None


def test_empty_workspace_gives_nothing():
    background = np.full((480, 640, 3), 120, np.uint8)
    assert detect_object(background.copy(), background) is None
