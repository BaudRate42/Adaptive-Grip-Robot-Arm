"""Runs pick_and_place.main() from start to finish with simulated hardware,
to check that the program's steps are wired together correctly."""
import builtins

import cv2
import numpy as np
import yaml

import gripper.arm
import gripper.link
import gripper.vision
from fakes import FakeArm, FakeGripper
from gripper import pick_and_place
from gripper.config import LAPTOP_DIR
from gripper.kinematics import ArmModel
from gripper.vision import TableMap

MARKS = [(0, 0), (150, 0), (150, 100), (0, 100)]
H = np.array([[2.0, 0.3, 330.0], [-0.1, 1.8, 260.0], [0.0002, 0.0008, 1.0]])


def to_image(x, y):
    p = H @ np.array([x, y, 1.0])
    return p[0] / p[2], p[1] / p[2]


class FakeCamera:
    def __init__(self, *a, **k):
        self.calls = 0
        self.background = np.full((720, 1280, 3), 150, np.uint8)
        self.with_object = self.background.copy()
        u, v = to_image(100, 50)
        cv2.circle(self.with_object, (int(round(u)), int(round(v))), 35, (30, 30, 30), -1)

    def open(self):
        pass

    def close(self):
        pass

    def read_average(self, n=5):
        self.calls += 1
        return self.background if self.calls == 1 else self.with_object


def run_main(tmp_path, monkeypatch, extra_args=(), **gripper_kw):
    cfg = yaml.safe_load((LAPTOP_DIR / "config.yaml").read_text())
    cfg["arm"]["model_file"] = str(tmp_path / "arm_model.json")
    cfg["arm"]["teach_file"] = str(tmp_path / "teach.json")
    cfg["log_dir"] = str(tmp_path / "logs")
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg))
    ArmModel().save(cfg["arm"]["model_file"])

    arm = FakeArm()
    grip = FakeGripper(arm, **gripper_kw)
    monkeypatch.setattr(gripper.link, "connect_gripper", lambda c, **k: grip)
    monkeypatch.setattr(gripper.arm, "connect_arm", lambda c, m: arm)
    monkeypatch.setattr(gripper.vision, "Camera", FakeCamera)
    monkeypatch.setattr(gripper.vision, "load_table_map",
                        lambda c: TableMap.from_points([to_image(*m) for m in MARKS], MARKS))
    monkeypatch.setattr(builtins, "input", lambda *a: "")
    code = pick_and_place.main(["--config", str(cfg_path), *extra_args])
    return code, arm, grip, cfg


def test_full_run(tmp_path, monkeypatch):
    code, arm, grip, cfg = run_main(tmp_path, monkeypatch, hold_on_attempt=2)
    assert code == 0
    assert grip.sent == ["RELEASE", "GRASP", "LIFTED", "LOWERED", "LIFTED", "RELEASE"]
    # the arm went above the object the camera saw (100, 50) ...
    hover = cfg["arm"]["hover_height_mm"]
    first = arm.moves[0]
    assert abs(first[0] - 100) < 2 and abs(first[1] - 50) < 2 and first[2] == hover
    # ... and finished above the place position
    px, py = cfg["grasp"]["place_xy_mm"]
    assert arm.moves[-1] == (px, py, hover)
    assert any("pick result: HELD" in n for n in grip.notes)


def test_baseline_run_restores_settings(tmp_path, monkeypatch):
    code, arm, grip, cfg = run_main(tmp_path, monkeypatch, ["--baseline", "1.0"])
    assert code == 0
    gs = cfg["gripper_settings"]
    assert grip.settings == {"verify": gs["verify"], "max_attempts": gs["max_attempts"], "f0": gs["f0"]}
    assert any("BASELINE" in n for n in grip.notes)
