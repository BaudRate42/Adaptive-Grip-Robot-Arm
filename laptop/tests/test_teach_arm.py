"""Runs the teach_arm tool with a simulated arm that a 'hand' moves to each
point the tool asks for."""
import builtins
import re

import yaml

from fakes import FakeServoSerial
from gripper.config import LAPTOP_DIR, load_json
from gripper.feetech import FeetechBus
from gripper.kinematics import ArmModel
from gripper.tools import teach_arm
from test_kinematics import TRUE

PARK = [2048, 1200, 3000, 2600, 2100]


def test_teach_arm_end_to_end(tmp_path, monkeypatch):
    cfg = yaml.safe_load((LAPTOP_DIR / "config.yaml").read_text())
    cfg["arm"]["model_file"] = str(tmp_path / "arm_model.json")
    cfg["arm"]["teach_file"] = str(tmp_path / "teach.json")
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg))
    marks = cfg["camera"]["marks_mm"]

    ser = FakeServoSerial([1, 2, 3, 4, 5])
    monkeypatch.setattr(teach_arm, "FeetechBus", lambda port, baud: FeetechBus(port, baud, serial_obj=ser))

    def put_arm(raw):
        for sid, value in zip([1, 2, 3, 4, 5], raw):
            ser.set_u16(sid, 56, value)

    def hand(prompt=""):
        m = re.search(r"mark (\w) .*height 0", prompt)
        if m:
            x, y = marks[m.group(1)]
            put_arm(TRUE.ik(x, y, 0.0, pitch_deg=-85))
            return ""
        m = re.search(r"ruler on mark (\w) at (\d+) mm", prompt)
        if m:
            x, y = marks[m.group(1)]
            put_arm(TRUE.ik(x, y, float(m.group(2)), pitch_deg=-95))
            return ""
        if "height on the ruler" in prompt:
            return "60"
        if prompt.strip().startswith("Park"):
            put_arm(PARK)
        return ""

    monkeypatch.setattr(builtins, "input", hand)
    teach_arm.main(["--config", str(cfg_path)])

    data = load_json(cfg["arm"]["teach_file"])
    assert len(data["samples"]) == 8 and data["park_raw"] == PARK
    model = ArmModel.load(cfg["arm"]["model_file"])
    assert model.rms_mm < 1.0
    assert all(abs(a - b) <= 12 for a, b in zip(model.ik(75, 50, 30)[:4], TRUE.ik(75, 50, 30)[:4]))
    assert ser.regs[1][40] == 1          # motors switched back on at the end
