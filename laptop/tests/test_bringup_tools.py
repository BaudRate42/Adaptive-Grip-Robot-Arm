"""Runs jaw_setup and fsr_calibrate against the simulated STM32."""
import builtins
import shutil
import time

import yaml

from fakes import FakeSTM32Serial
from gripper.config import LAPTOP_DIR, load_config, load_json
from gripper.link import GripperLink
from gripper.tools import fsr_calibrate, jaw_setup


def tel_row(ser, pos=1000, ratio=0.05):
    for _ in range(3):
        ser._say(f"TEL,1,IDLE,0,0.00,0.000,{ratio:.4f},{pos},{pos},0,40,0,10,0,0,0.00,0.00")


def wait_for_tel(link, key, value):
    end = time.time() + 1.0
    while time.time() < end:
        if link.latest_tel().get(key) == value:
            return
        time.sleep(0.01)


def test_jaw_setup(tmp_path, monkeypatch):
    cfg_path = tmp_path / "config.yaml"
    shutil.copy(LAPTOP_DIR / "config.yaml", cfg_path)
    cfg_text = cfg_path.read_text().replace("log_dir: logs", f"log_dir: {tmp_path / 'logs'}")
    cfg_path.write_text(cfg_text)
    monkeypatch.setattr(jaw_setup, "STEADY_SECONDS", 0.2)
    monkeypatch.setattr(jaw_setup, "MOVE_PAUSE_S", 0.0)
    ser = FakeSTM32Serial()

    def hand(prompt=""):
        if prompt.startswith("Open the jaw"):
            tel_row(ser, pos=1800)
            time.sleep(0.1)
        elif prompt.startswith("Close the jaw"):
            tel_row(ser, pos=2700)
            time.sleep(0.1)
        return ""

    monkeypatch.setattr(builtins, "input", hand)
    jaw_setup.main(["--config", str(cfg_path)], serial_obj=ser)
    cfg = load_config(cfg_path)
    assert cfg["gripper_settings"]["open_pos"] == 1815      # 1800 + 15 margin
    assert cfg["gripper_settings"]["limit_pos"] == 2670     # 2700 - 30 margin
    for cmd in ["TORQUE 0", "SET open_pos 1815", "SET limit_pos 2670", "TORQUE 1", "JAW 2670"]:
        assert cmd in ser.lines_in
    assert "# MEASURE" in cfg_path.read_text()               # comments kept


def test_fsr_calibrate(tmp_path, monkeypatch):
    cfg = yaml.safe_load((LAPTOP_DIR / "config.yaml").read_text())
    cfg["fsr_table_file"] = str(tmp_path / "fsr_table.json")
    cfg["log_dir"] = str(tmp_path / "logs")
    cfg_path = tmp_path / "config.yaml"
    cfg_path.write_text(yaml.safe_dump(cfg))
    monkeypatch.setattr(fsr_calibrate, "AVERAGE_SECONDS", 0.3)
    ser = FakeSTM32Serial()
    holder = {}

    def connect(c, **k):
        link = GripperLink("FAKE", None, serial_obj=ser)
        link.open()
        holder["link"] = link
        return link

    monkeypatch.setattr(fsr_calibrate, "connect_gripper", connect)
    answers = iter([("0", 0.0), ("100", 0.40), ("250", 0.62), ("500", 0.78), ("done", None)])

    def person(prompt=""):
        text, ratio = next(answers)
        if ratio is not None:
            tel_row(ser, ratio=ratio)
            wait_for_tel(holder["link"], "fsr_ratio", ratio)
        return text

    monkeypatch.setattr(builtins, "input", person)
    fsr_calibrate.main(["--config", str(cfg_path)])
    table = load_json(cfg["fsr_table_file"])["table"]
    assert table == [[0.0, 0.0], [0.4, 0.981], [0.62, 2.453], [0.78, 4.905]]
    sent = [l for l in ser.lines_in if l.startswith("FSRCAL 4")]
    assert sent == ["FSRCAL 4 0.0000 0.000 0.4000 0.981 0.6200 2.453 0.7800 4.905"]
