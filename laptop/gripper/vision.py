"""Camera, image-to-table mapping, and object detection (Section IV-G).

Mapping: during calibration the user clicks the table marks in the image.
OpenCV's findHomography turns those clicks into a mapping from image
pixels to table millimeters. The camera stays fixed after that (Section III).

Height correction: the mapping is exact only for points on the table. A
point higher up looks farther from the spot under the camera than it is.
If the camera position is measured with a tape (camera_position_mm in
config.yaml), the position is pulled back toward that spot by similar
triangles:  true = C + (seen - C) * (H - h) / H.

Detection: a photo of the empty workspace is taken first. Anything that
differs enough from it, inside the workspace, is a candidate; the largest
one is the object, and its center comes from the outline's moments.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    center_px: tuple[float, float]
    area_px: float
    contour: np.ndarray
    angle_deg: float          # long-axis angle of the outline in the image


class TableMap:
    def __init__(self, homography: np.ndarray, camera_xyz_mm=None):
        self.H = np.asarray(homography, dtype=float)
        self.H_inv = np.linalg.inv(self.H)
        self.camera = None if camera_xyz_mm is None else np.asarray(camera_xyz_mm, dtype=float)

    @classmethod
    def from_points(cls, image_px, table_mm, camera_xyz_mm=None) -> "TableMap":
        src = np.asarray(image_px, dtype=np.float32)
        dst = np.asarray(table_mm, dtype=np.float32)
        if len(src) < 4:
            raise ValueError("need at least 4 marks")
        H, _ = cv2.findHomography(src, dst, method=0)
        if H is None:
            raise ValueError("could not compute the mapping; are the marks in a straight line?")
        return cls(H, camera_xyz_mm)

    def to_table(self, u: float, v: float, height_mm: float = 0.0) -> tuple[float, float]:
        p = cv2.perspectiveTransform(np.array([[[u, v]]], dtype=np.float32), self.H)[0, 0]
        x, y = float(p[0]), float(p[1])
        if self.camera is not None and height_mm > 0.0:
            cx, cy, ch = self.camera
            k = (ch - height_mm) / ch
            x, y = cx + (x - cx) * k, cy + (y - cy) * k
        return x, y

    def to_image(self, x: float, y: float) -> tuple[float, float]:
        p = cv2.perspectiveTransform(np.array([[[x, y]]], dtype=np.float32), self.H_inv)[0, 0]
        return float(p[0]), float(p[1])

    def reprojection_errors(self, image_px, table_mm) -> list[float]:
        return [float(np.hypot(*(np.array(self.to_table(u, v)) - np.array(t))))
                for (u, v), t in zip(image_px, table_mm)]


def workspace_mask(shape, table_map: TableMap, marks_mm, margin_mm: float) -> np.ndarray:
    """Image mask covering the area around the marks (plus a margin)."""
    pts = np.asarray(marks_mm, dtype=float)
    lo, hi = pts.min(axis=0) - margin_mm, pts.max(axis=0) + margin_mm
    corners = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
    poly = np.array([table_map.to_image(x, y) for x, y in corners], dtype=np.int32)
    mask = np.zeros(shape[:2], dtype=np.uint8)
    cv2.fillPoly(mask, [poly], 255)
    return mask


def _prep(img: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    return cv2.GaussianBlur(gray, (7, 7), 0)


def detect_object(frame: np.ndarray, background: np.ndarray, mask: np.ndarray | None = None,
                  diff_threshold: int = 35, min_area_px: float = 800) -> Detection | None:
    """Largest region that differs from the empty-workspace photo."""
    diff = cv2.absdiff(_prep(frame), _prep(background))
    _, fg = cv2.threshold(diff, diff_threshold, 255, cv2.THRESH_BINARY)
    if mask is not None:
        fg = cv2.bitwise_and(fg, mask)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, kernel)
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, kernel, iterations=2)
    contours, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < min_area_px:
        return None
    m = cv2.moments(c)
    center = (m["m10"] / m["m00"], m["m01"] / m["m00"])
    (_, _), (w, h), ang = cv2.minAreaRect(c)
    angle = ang if w >= h else ang + 90.0
    return Detection(center, area, c, angle)


class Camera:
    def __init__(self, index: int = 0, width: int = 1280, height: int = 720):
        self.index, self.width, self.height = index, width, height
        self.cap = None

    def open(self) -> None:
        backend = cv2.CAP_DSHOW if hasattr(cv2, "CAP_DSHOW") else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(self.index, backend)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(self.index)
        if not self.cap.isOpened():
            raise RuntimeError(f"camera {self.index} did not open (try camera index 1 in config.yaml)")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        for _ in range(10):          # let auto exposure settle
            self.cap.read()

    def read(self) -> np.ndarray:
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError("camera read failed")
        return frame

    def read_average(self, n: int = 5) -> np.ndarray:
        """Average of a few frames, which lowers image noise."""
        acc = None
        for _ in range(n):
            f = self.read().astype(np.float32)
            acc = f if acc is None else acc + f
        return (acc / n).astype(np.uint8)

    def close(self) -> None:
        if self.cap is not None:
            self.cap.release()


def load_table_map(cfg: dict) -> TableMap:
    from .config import load_json, resolve
    path = resolve(cfg["camera"]["calibration_file"])
    if not path.exists():
        raise RuntimeError("no camera calibration yet: run  python -m gripper.tools.calibrate_camera")
    data = load_json(path)
    return TableMap(np.array(data["homography"]), cfg["camera"].get("camera_position_mm"))
