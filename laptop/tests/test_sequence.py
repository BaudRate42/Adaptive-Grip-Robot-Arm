import pytest

from fakes import FakeArm, FakeGripper
from gripper.config import load_config
from gripper.pick_and_place import HELD, MISSED, Sequence


@pytest.fixture
def cfg():
    c = load_config()
    c["grasp"]["descend_tof_mm"] = 25
    c["grasp"]["lift_mm"] = 5
    return c


def run_pick(cfg, **kw):
    arm = FakeArm()
    grip = FakeGripper(arm, **kw)
    seq = Sequence(arm, grip, cfg, log=lambda *_: None)
    return seq, arm, grip, seq.pick(100.0, 75.0)


def test_descends_until_the_tof_reads_the_planned_distance(cfg):
    seq, arm, grip, result = run_pick(cfg)
    # ToF = (z + 10) - 30 reaches 25 mm at z = 45; 2 mm steps from 120 stop at 44
    assert seq.grasp_point == (100.0, 75.0, 44.0)
    assert result == HELD
    assert grip.sent == ["RELEASE", "GRASP", "LIFTED"]
    assert seq.carry_point == (100.0, 75.0, 49.0)


def test_retries_with_lower_and_lift_until_held(cfg):
    seq, arm, grip, result = run_pick(cfg, hold_on_attempt=3)
    assert result == HELD
    assert grip.sent == ["RELEASE", "GRASP", "LIFTED", "LOWERED", "LIFTED", "LOWERED", "LIFTED"]
    z = [m[2] for m in arm.moves if m[:2] == (100.0, 75.0)]
    # after reaching 44 mm: up 5, down 5, up 5, down 5, up 5 (no drift)
    assert z[-5:] == [49.0, 44.0, 49.0, 44.0, 49.0]


def test_gives_up_after_the_stm32_aborts(cfg):
    seq, arm, grip, result = run_pick(cfg, hold_on_attempt=None, max_attempts=2)
    assert result == "ABORT"
    assert arm.pos == (100.0, 75.0, cfg["arm"]["hover_height_mm"])


def test_misaligned_backs_off(cfg):
    seq, arm, grip, result = run_pick(cfg, misaligned=True)
    assert result == "MISALIGNED"
    assert "LIFTED" not in grip.sent
    assert arm.pos[2] == cfg["arm"]["hover_height_mm"]


def test_no_tof_reading_means_missed(cfg):
    seq, arm, grip, result = run_pick(cfg, tof_valid=False)
    assert result == MISSED
    assert "GRASP" not in grip.sent


def test_place_sets_the_object_down_at_the_goal(cfg):
    seq, arm, grip, result = run_pick(cfg)
    assert seq.place(130.0, 80.0) == "PLACED"
    clearance = cfg["grasp"]["place_clearance_mm"]
    assert (130.0, 80.0, 44.0 + clearance) in arm.moves
    assert grip.sent[-1] == "RELEASE"


def test_slip_while_carrying_sets_the_object_down_right_there(cfg):
    seq, arm, grip, result = run_pick(cfg, slip_in_transport=True)
    assert seq.place(130.0, 80.0) == "SLIP"
    hover = cfg["arm"]["hover_height_mm"]
    clearance = cfg["grasp"]["place_clearance_mm"]
    # it slipped on the first leg (straight up) and stopped halfway,
    # then went straight back down there
    assert (100.0, 75.0, (49.0 + hover) / 2) in arm.moves
    assert (100.0, 75.0, 44.0 + clearance) in arm.moves
    assert (130.0, 80.0, hover) not in arm.moves
    assert grip.sent[-1] == "RELEASE"


def test_out_of_reach_object_is_refused_before_any_motion(cfg):
    from gripper.kinematics import Unreachable
    arm = FakeArm()
    grip = FakeGripper(arm)
    seq = Sequence(arm, grip, cfg, log=lambda *_: None)
    with pytest.raises(Unreachable):
        seq.pick(400.0, 75.0)
    assert arm.moves == [] and grip.sent == []


def test_held_event_details_are_kept(cfg):
    seq, arm, grip, result = run_pick(cfg)
    assert result == HELD and seq.held_info["attempt"] == 1


def test_carry_goes_joint_by_joint_if_the_straight_line_is_out_of_reach(cfg):
    seq, arm, grip, result = run_pick(cfg)
    real_move_to = arm.move_to

    def no_sideways(x, y, z, start=None, **kw):
        from gripper.kinematics import Unreachable
        if start is not None and (start[0], start[1]) != (x, y):
            raise Unreachable("line passes too close to the base")
        return real_move_to(x, y, z, start=start, **kw)

    arm.move_to = no_sideways
    assert seq.place(130.0, 80.0) == "PLACED"
    assert (130.0, 80.0, cfg["arm"]["hover_height_mm"]) in arm.moves


def test_descent_uses_one_quick_step_while_there_is_room(cfg):
    seq, arm, grip, result = run_pick(cfg)
    z = [m[2] for m in arm.moves]
    # hover 120: ToF 100 mm, 75 mm of room -> one step of 60 mm, then 2 mm steps
    assert z[:3] == [120.0, 60.0, 58.0]
