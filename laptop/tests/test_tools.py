import importlib
import shutil

import pytest

from gripper.config import LAPTOP_DIR, load_config
from gripper.tools.analyze_log import load_events, load_tel, plot, summarize, tof_noise
from gripper.tools.fsr_calibrate import make_monotonic
from gripper.tools.jaw_setup import write_setting


@pytest.mark.parametrize("name", ["find_ports", "console", "fsr_calibrate", "calibrate_camera",
                                  "teach_arm", "jog", "jaw_setup", "analyze_log"])
def test_every_tool_imports(name):
    mod = importlib.import_module(f"gripper.tools.{name}")
    assert hasattr(mod, "main")


def test_pick_and_place_imports():
    assert hasattr(importlib.import_module("gripper.pick_and_place"), "main")


def test_config_loads():
    cfg = load_config()
    assert set(cfg["gripper_settings"]) >= {"open_pos", "limit_pos", "f0", "f_growth", "f_max", "d_th"}


def test_fsr_table_drops_points_that_go_backwards():
    pts = [(0.0, 0.0), (0.40, 0.49), (0.38, 0.98), (0.70, 1.96), (0.90, 4.9)]
    table = make_monotonic(pts)
    assert table == [[0.0, 0.0], [0.4, 0.49], [0.7, 1.96], [0.9, 4.9]]


def test_jaw_setup_edits_only_the_two_settings(tmp_path):
    p = tmp_path / "config.yaml"
    shutil.copy(LAPTOP_DIR / "config.yaml", p)
    before = p.read_text().splitlines()
    write_setting(p, "open_pos", 1830)
    write_setting(p, "limit_pos", 2650)
    after = p.read_text().splitlines()
    changed = [(a, b) for a, b in zip(before, after) if a != b]
    assert len(changed) == 2
    cfg = load_config(p)
    assert cfg["gripper_settings"]["open_pos"] == 1830
    assert cfg["gripper_settings"]["limit_pos"] == 2650
    assert "# MEASURE" in after[[i for i, l in enumerate(after) if "open_pos:" in l][0]]


def make_log(tmp_path):
    t0 = 1_700_000_000.0
    hdr = ("laptop_time,t_ms,state,attempt,target_n,force_n,fsr_ratio,servo_cmd,servo_pos,servo_load,"
           "tof_mm,tof_status,tof_age_ms,n_active,sum,u_mm,v_mm")
    rows = [hdr]
    for i in range(100):
        tof = 40 + (0.5 if i % 2 else -0.5)
        rows.append(f"{t0 + i * 0.02},{i * 20},HOLD,1,1.00,{0.9 + 0.001 * i},0.3,1500,1501,40,"
                    f"{tof},0,10,4,800,0.5,-0.2")
    tel = tmp_path / "run_20261028_120000_tel.csv"
    tel.write_text("\n".join(rows) + "\n")
    ev = tmp_path / "run_20261028_120000_events.txt"
    ev.write_text("\n".join([
        f"{t0 + 0.1:.3f} -> GRASP",
        f"{t0 + 0.3:.3f} EVT CONTACT force=0.31 pos=1500",
        f"{t0 + 0.6:.3f} EVT READY_TO_LIFT attempt=1 target=1.00",
        f"{t0 + 0.9:.3f} EVT NOT_HELD attempt=1 dd=3.1 reason=tof",
        f"{t0 + 1.1:.3f} EVT READY_TO_LIFT attempt=2 target=1.50",
        f"{t0 + 1.5:.3f} EVT HELD attempt=2 dd=0.2",
    ]) + "\n")
    return tel


def test_analyze_log(tmp_path, capsys):
    tel = make_log(tmp_path)
    rows = load_tel(tel)
    events = load_events(tel)
    assert len(rows) == 100 and len(events) == 6
    summarize(events)
    out = capsys.readouterr().out
    assert "HELD" in out and "test lifts 2" in out
    tof_noise(rows, 10)
    out = capsys.readouterr().out
    assert "std 0.50" in out
    png = tmp_path / "plot.png"
    plot(rows, events, png, show=False)
    assert png.exists() and png.stat().st_size > 1000
