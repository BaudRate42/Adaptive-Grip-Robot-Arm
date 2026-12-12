import math

import numpy as np
import pytest

from gripper.kinematics import ArmModel, Unreachable, fit, point_errors

# A made-up "true" arm: base 60 mm behind mark A, some motors reversed.
TRUE = ArmModel(signs=[1, -1, 1, -1], offsets_deg=[12.0, 95.0, -88.0, 7.0],
                xb=-60.0, yb=50.0, h0=105.0, d0=4.0, L3=108.0, e=2.5,
                elbow_branch=1, roll_raw=2100)
MARKS = [(0, 0), (150, 0), (150, 100), (0, 100)]


def taught_samples(model, noise_mm=0.0, seed=1):
    """What teach_arm would record: touches at the marks, at 0 and 60 mm,
    with the hand holding the gripper at slightly different tilts."""
    rng = np.random.default_rng(seed)
    samples = []
    tilts = [-90, -80, -100, -85]
    for z in (0.0, 60.0):
        for (x, y), tilt in zip(MARKS, tilts):
            raw = model.ik(x, y, z, pitch_deg=tilt)
            xyz = np.array([x, y, z]) + rng.normal(0, noise_mm, 3)
            samples.append({"raw": raw, "xyz": xyz.tolist()})
    return samples


def test_fk_undoes_ik():
    for x, y, z in [(0, 0, 0), (150, 100, 60), (100, 75, 120)]:
        raw = TRUE.ik(x, y, z)
        fx, fy, fz, pitch = TRUE.fk(raw)
        # raw counts are whole numbers (0.088 deg each), so allow ~1 mm
        assert math.dist((fx, fy, fz), (x, y, z)) < 1.0
        assert abs(pitch + 90) < 0.5


def test_unreachable_point_is_refused():
    with pytest.raises(Unreachable):
        TRUE.ik(900, 0, 0)


def test_fit_recovers_the_arm_from_touches():
    samples = taught_samples(TRUE, noise_mm=0.0)
    model = fit(samples, starts_per_combo=6)
    assert model.rms_mm < 1.0
    assert max(point_errors(model, samples)) < 1.5
    # the fitted model must send the motors where the true arm needs them
    for x, y, z in [(50, 40, 10), (130, 90, 80), (100, 75, 120)]:
        mine = model.ik(x, y, z)
        theirs = TRUE.ik(x, y, z)
        assert all(abs(a - b) <= 12 for a, b in zip(mine[:4], theirs[:4])), (mine, theirs)
        assert mine[4] == TRUE.roll_raw


def test_fit_with_hand_noise_stays_close():
    samples = taught_samples(TRUE, noise_mm=1.0, seed=3)
    model = fit(samples, starts_per_combo=6)
    assert model.rms_mm < 3.0
    for x, y, z in [(100, 75, 20), (150, 30, 50)]:
        fx, fy, fz, _ = TRUE.fk(model.ik(x, y, z))
        assert math.dist((fx, fy, fz), (x, y, z)) < 4.0


def test_save_and_load(tmp_path):
    p = tmp_path / "arm.json"
    TRUE.save(p)
    again = ArmModel.load(p)
    assert again.ik(100, 75, 50) == TRUE.ik(100, 75, 50)


def mirrored(m: ArmModel) -> ArmModel:
    """The same physical arm described 'backward' (pan + 180, arm folded over)."""
    from gripper.kinematics import wrap180
    s, o = m.signs, m.offsets_deg
    return ArmModel(signs=[s[0], -s[1], -s[2], -s[3]],
                    offsets_deg=[wrap180(o[0] + 180), wrap180(180 - o[1]), wrap180(-o[2]), wrap180(-o[3])],
                    xb=m.xb, yb=m.yb, h0=m.h0, d0=-m.d0, L3=m.L3, e=-m.e,
                    elbow_branch=-m.elbow_branch, roll_raw=m.roll_raw)


def test_backward_description_is_turned_forward():
    from gripper.kinematics import _canonical
    back = mirrored(TRUE)
    raws = [s["raw"] for s in taught_samples(TRUE)]
    # same fingertip for the same motor positions...
    for raw in raws:
        assert math.dist(back.fk(raw)[:3], TRUE.fk(raw)[:3]) < 1e-6
    # ...but its ik would flip the arm over, until it is made canonical
    assert abs(back.ik(100, 75, 50)[0] - TRUE.ik(100, 75, 50)[0]) > 1000
    fixed = _canonical(back, raws)
    fixed.elbow_branch = TRUE.elbow_branch
    assert all(abs(a - b) <= 1 for a, b in zip(fixed.ik(100, 75, 50), TRUE.ik(100, 75, 50)))


@pytest.mark.parametrize("signs,offsets", [([-1, 1, 1, 1], [-30.0, 80.0, -95.0, 0.0]),
                                           ([1, 1, -1, -1], [170.0, -100.0, 90.0, -15.0])])
def test_fit_other_arms(signs, offsets):
    true = ArmModel(signs=signs, offsets_deg=offsets, xb=-50.0, yb=45.0, h0=95.0, d0=-3.0,
                    L3=98.0, e=-1.5, elbow_branch=1, roll_raw=1900)
    model = fit(taught_samples(true), starts_per_combo=6)
    assert model.rms_mm < 1.0
    for x, y, z in [(50, 40, 10), (130, 90, 80)]:
        assert all(abs(a - b) <= 12 for a, b in zip(model.ik(x, y, z)[:4], true.ik(x, y, z)[:4]))
