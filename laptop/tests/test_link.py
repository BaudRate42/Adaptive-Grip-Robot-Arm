import time

import pytest

from fakes import FakeSTM32Serial
from gripper.link import GripperError, GripperLink, parse_line, parse_tel


def test_parse_event_line():
    m = parse_line("EVT READY_TO_LIFT attempt=1 target=1.00 force=0.90 d0=30.0")
    assert m.kind == "EVT" and m.name == "READY_TO_LIFT"
    assert m.fields == {"attempt": 1.0, "target": 1.0, "force": 0.9, "d0": 30.0}


def test_parse_text_field_and_ack():
    m = parse_line("EVT NOT_HELD attempt=2 dd=3.10 reason=tof")
    assert m.fields["reason"] == "tof"
    a = parse_line("ACK TEL 20")
    assert a.kind == "ACK" and a.name == "TEL"


def test_parse_tel_row():
    hdr = ["t_ms", "state", "force_n"]
    row = parse_tel(hdr, "TEL,1020,HOLD,1.234")
    assert row == {"t_ms": 1020.0, "state": "HOLD", "force_n": 1.234}


@pytest.fixture
def link(tmp_path):
    ser = FakeSTM32Serial()
    lk = GripperLink("FAKE", tmp_path / "logs", serial_obj=ser)
    lk.open()
    yield lk, ser, tmp_path
    lk.close()


def test_ping_settings_and_telemetry(link):
    lk, ser, tmp = link
    assert lk.ping()
    lk.apply_settings({"f0": 1.0, "d_th": 2.0})
    assert "SET d_th 2.0" in ser.lines_in
    lk.set_telemetry(20)
    deadline = time.time() + 1.0
    while not lk.latest_tel() and time.time() < deadline:
        time.sleep(0.01)
    t = lk.latest_tel()
    assert t["state"] == "IDLE" and t["tof_mm"] == 40.0 and "laptop_time" in t
    st = lk.status()
    assert st.fields["jaw_set"] == 1.0


def test_unmatched_messages_are_kept_for_later(link):
    lk, ser, _ = link
    ser._say("EVT CONTACT force=0.31")
    ser._say("EVT READY_TO_LIFT attempt=1 target=1.00")
    m = lk.wait_for(names={"READY_TO_LIFT"}, timeout_s=1.0)
    assert m.name == "READY_TO_LIFT"
    m = lk.wait_for(names={"CONTACT"}, timeout_s=1.0)   # not lost
    assert m.fields["force"] == 0.31


def test_err_stops_a_wait(link):
    lk, _, _ = link
    with pytest.raises(GripperError):
        lk.command("BAD", timeout_s=1.0)


def test_timeout(link):
    lk, _, _ = link
    with pytest.raises(GripperError):
        lk.wait_for(names={"HELD"}, timeout_s=0.1)


def test_logs_are_written(link):
    lk, ser, tmp = link
    lk.set_telemetry(20)
    ser._say("EVT HELD attempt=1")
    lk.wait_for(names={"HELD"}, timeout_s=1.0)
    lk.close()
    logs = list((tmp / "logs").iterdir())
    names = sorted(p.name for p in logs)
    assert any(n.endswith("_events.txt") for n in names)
    assert any(n.endswith("_tel.csv") for n in names)
    ev = [p for p in logs if p.name.endswith("_events.txt")][0].read_text()
    assert "EVT HELD attempt=1" in ev and "-> TEL 20" in ev
