import pytest

from fakes import FakeServoSerial
from gripper.feetech import (GOAL_POSITION, PRESENT_POSITION, TORQUE_ENABLE, FeetechBus, ServoError,
                             build_packet, checksum, find_status)


def test_ping_packet_matches_the_datasheet_example():
    # FF FF ID=1 LEN=2 PING=1 CHK=~(1+2+1)=0xFB
    assert build_packet(1, 1) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])
    assert checksum(bytes([1, 2, 1])) == 0xFB


def test_find_status_skips_the_echo_and_other_servos():
    sent = build_packet(3, 2, bytes([56, 2]))
    other = build_packet(4, 0, bytes([1, 2]))
    mine = build_packet(3, 0, bytes([0x00, 0x08]))
    st, used = find_status(sent + other + mine, 3, sent)
    assert st is not None and st.servo_id == 3 and st.params == bytes([0x00, 0x08])
    assert used == len(sent + other + mine)


def test_find_status_waits_for_a_whole_packet():
    mine = build_packet(3, 0, bytes([1, 2]))
    st, _ = find_status(mine[:-2], 3)
    assert st is None


def test_bad_checksum_is_reported():
    bad = bytearray(build_packet(3, 0, bytes([1, 2])))
    bad[-1] ^= 0xFF
    with pytest.raises(ServoError):
        find_status(bytes(bad), 3)


@pytest.mark.parametrize("echo", [False, True])
def test_bus_read_write_and_sync_write(echo):
    ser = FakeServoSerial([1, 2, 3], echo=echo)
    ser.set_u16(2, PRESENT_POSITION, 1234)
    bus = FeetechBus("FAKE", serial_obj=ser)
    assert bus.ping(1)
    assert not bus.ping(9)
    assert bus.read_u16(2, PRESENT_POSITION) == 1234
    bus.write_u8(3, TORQUE_ENABLE, 1)
    assert ser.regs[3][TORQUE_ENABLE] == 1
    bus.set_goal_positions({1: 1000, 2: 3000})
    assert ser.get_u16(1, GOAL_POSITION) == 1000
    assert ser.get_u16(2, GOAL_POSITION) == 3000
    assert bus.read_positions([1, 2]) == {1: 1000, 2: 3000}
    assert bus.read_limits(1) == (0, 4095)


def test_missing_servo_raises():
    bus = FeetechBus("FAKE", serial_obj=FakeServoSerial([1]), timeout_s=0.005)
    with pytest.raises(ServoError):
        bus.read_u16(7, PRESENT_POSITION)
