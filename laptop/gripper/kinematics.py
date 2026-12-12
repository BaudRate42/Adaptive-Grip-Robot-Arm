"""Arm geometry: turns motor positions into a fingertip position and back.

Model
-----
The SO-100's shoulder_lift, elbow_flex and wrist_flex joints all turn about
parallel axes, so above the base the arm moves like a flat three-link arm
that the shoulder_pan joint swings around:

    side view (in the arm's plane)          top view
        L2                                    y
     o-------o  wrist                         |   tip
    / L1      \\ L3                           |  /
   o shoulder   * fingertip                   | / psi = pan angle
   |                                          o------- x   (base)

Link lengths L1 = 116.0 mm and L2 = 135.0 mm come from the official SO-100
URDF (shoulder_lift to elbow_flex, elbow_flex to wrist_flex). Everything
else is found by fit():
    offsets      motor zero to model zero for pan, lift, elbow, wrist (deg)
    signs        which way each motor turns (+1 or -1)
    xb, yb, h0   where the shoulder sits in table coordinates (mm)
    d0           forward offset of the shoulder from the pan axis (mm)
    L3           wrist_flex axis to the point between the fingertips (mm)
    e            sideways offset of that point from the arm's plane (mm)

The fit uses fingertip positions recorded by touching the table marks
(tools/teach_arm.py), so the arm and the camera share one table frame and
no separate camera-to-robot calibration is needed.

Positions are in the table frame from config.yaml (mark A is the origin,
z = 0 is the table top). Motor positions are raw servo counts, 4096 per turn.
"""
from __future__ import annotations

import itertools
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

COUNTS_PER_REV = 4096
MID_COUNT = 2048
L1_MM = 116.0   # sqrt(112.57^2 + 28.0^2) from so100.urdf (upper arm)
L2_MM = 135.0   # sqrt(5.2^2 + 134.9^2) from so100.urdf (forearm)


class Unreachable(ValueError):
    """The requested fingertip position is outside the arm's reach."""


def raw_to_deg(raw: float) -> float:
    return (raw - MID_COUNT) * 360.0 / COUNTS_PER_REV


def deg_to_raw(deg: float) -> float:
    return deg * COUNTS_PER_REV / 360.0 + MID_COUNT


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


@dataclass
class ArmModel:
    signs: list[int] = field(default_factory=lambda: [1, 1, 1, 1])
    offsets_deg: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    xb: float = 0.0
    yb: float = 0.0
    h0: float = 100.0
    d0: float = 0.0
    L3: float = 100.0
    e: float = 0.0
    L1: float = L1_MM
    L2: float = L2_MM
    elbow_branch: int = 1       # which of the two elbow solutions the arm uses
    roll_raw: int = MID_COUNT   # wrist_roll is held at this position
    rms_mm: float = float("nan")  # fit quality: typical fingertip error

    # --------------------------------------------------------- storage --
    def save(self, path: str | Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2)

    @classmethod
    def load(cls, path: str | Path) -> "ArmModel":
        with open(path, "r", encoding="utf-8") as f:
            return cls(**json.load(f))

    # ------------------------------------------------------- geometry --
    def joint_angles(self, raw4) -> np.ndarray:
        """Model angles (deg) for pan, lift, elbow, wrist motor positions."""
        q = np.array([raw_to_deg(r) for r in raw4[:4]])
        return np.array(self.signs) * q + np.array(self.offsets_deg)

    def fk(self, raw) -> tuple[float, float, float, float]:
        """Fingertip (x, y, z) in mm and tool pitch in degrees
        (-90 = pointing straight down) for motor positions raw[0..3]."""
        a = np.radians(self.joint_angles(raw))
        psi = a[0]
        p1 = a[1]
        p2 = p1 + a[2]
        p3 = p2 + a[3]
        r = self.d0 + self.L1 * math.cos(p1) + self.L2 * math.cos(p2) + self.L3 * math.cos(p3)
        z = self.h0 + self.L1 * math.sin(p1) + self.L2 * math.sin(p2) + self.L3 * math.sin(p3)
        x = self.xb + r * math.cos(psi) - self.e * math.sin(psi)
        y = self.yb + r * math.sin(psi) + self.e * math.cos(psi)
        return x, y, z, wrap180(math.degrees(p3))

    def ik(self, x: float, y: float, z: float, pitch_deg: float = -90.0) -> list[int]:
        """Motor positions [pan, lift, elbow, wrist, roll] that put the
        fingertip at (x, y, z) with the given tool pitch."""
        dx, dy = x - self.xb, y - self.yb
        rho2 = dx * dx + dy * dy
        if rho2 <= self.e * self.e:
            raise Unreachable("too close to the base")
        r = math.sqrt(rho2 - self.e * self.e)
        psi = math.atan2(dy, dx) - math.atan2(self.e, r)

        p3 = math.radians(pitch_deg)
        rw = r - self.d0 - self.L3 * math.cos(p3)
        zw = z - self.h0 - self.L3 * math.sin(p3)
        c = (rw * rw + zw * zw - self.L1 ** 2 - self.L2 ** 2) / (2.0 * self.L1 * self.L2)
        if abs(c) > 1.0:
            raise Unreachable(f"({x:.0f}, {y:.0f}, {z:.0f}) mm is out of reach")
        beta = self.elbow_branch * math.acos(c)
        p1 = math.atan2(zw, rw) - math.atan2(self.L2 * math.sin(beta), self.L1 + self.L2 * math.cos(beta))
        p2 = p1 + beta

        angles = [math.degrees(psi), math.degrees(p1), math.degrees(beta), math.degrees(p3 - p2)]
        raw = []
        for i, a in enumerate(angles):
            q = wrap180(a - self.offsets_deg[i]) / self.signs[i]
            raw.append(int(round(deg_to_raw(q))))
        raw.append(int(self.roll_raw))
        return raw


# ------------------------------------------------------------------ fit --

def _model_from_vector(signs, v, roll_raw) -> ArmModel:
    return ArmModel(signs=list(signs), offsets_deg=[float(t) for t in v[0:4]],
                    xb=float(v[4]), yb=float(v[5]), h0=float(v[6]), d0=float(v[7]),
                    L3=float(v[8]), e=float(v[9]), roll_raw=int(roll_raw))


def _reach(model: ArmModel, raw) -> float:
    """Signed forward reach of the arm's plane for one pose (mm)."""
    a = np.radians(model.joint_angles(raw))
    p1 = a[1]
    p2 = p1 + a[2]
    p3 = p2 + a[3]
    return model.d0 + model.L1 * math.cos(p1) + model.L2 * math.cos(p2) + model.L3 * math.cos(p3)


def _canonical(model: ArmModel, raws) -> ArmModel:
    """Every pose can be described two ways: reaching forward, or with the
    pan turned 180 degrees and the arm folded back over the top. Both fit
    the taught points equally well, but ik() always reaches forward, so a
    model in the "backward" description would make the arm flip over.
    If the taught poses reach backward in this model, switch to the
    forward description of the same arm:
        pan + 180,  each plane angle p -> 180 - p,  d0 -> -d0,  e -> -e
    """
    if np.median([_reach(model, raw) for raw in raws]) >= 0:
        return model
    s, o = model.signs, model.offsets_deg
    # a1' = 180 - a1, a2' = -a2, a3' = -a3 (from p1' = 180 - p1, p2' = 180 - p2, p3' = 180 - p3)
    model.signs = [s[0], -s[1], -s[2], -s[3]]
    model.offsets_deg = [wrap180(o[0] + 180.0), wrap180(180.0 - o[1]), wrap180(-o[2]), wrap180(-o[3])]
    model.d0 = -model.d0
    model.e = -model.e
    return model


def _fk_batch(v, signs, q_deg):
    """Vectorized fk for many samples at once. q_deg: N x 4 motor angles."""
    a = np.radians(np.asarray(signs) * q_deg + v[0:4])
    psi, p1 = a[:, 0], a[:, 1]
    p2 = p1 + a[:, 2]
    p3 = p2 + a[:, 3]
    xb, yb, h0, d0, L3, e = v[4], v[5], v[6], v[7], v[8], v[9]
    r = d0 + L1_MM * np.cos(p1) + L2_MM * np.cos(p2) + L3 * np.cos(p3)
    z = h0 + L1_MM * np.sin(p1) + L2_MM * np.sin(p2) + L3 * np.sin(p3)
    x = xb + r * np.cos(psi) - e * np.sin(psi)
    y = yb + r * np.sin(psi) + e * np.cos(psi)
    return np.stack([x, y, z], axis=1)


def _residuals(v, signs, q_deg, xyz):
    res = (_fk_batch(v, signs, q_deg) - xyz).ravel()
    # gentle pull toward a realistic fingertip length; it only matters if
    # the touches did not vary enough to pin L3 down by themselves
    return np.append(res, (v[8] - 100.0) * 0.05)


def fit(samples: list[dict], starts_per_combo: int = 12, seed: int = 0) -> ArmModel:
    """Finds the model that best matches taught samples.

    samples: [{"raw": [pan, lift, elbow, wrist, roll], "xyz": [x, y, z]}, ...]
    At least 6 samples are needed; 8 or more at two heights is better.
    """
    from scipy.optimize import least_squares

    if len(samples) < 6:
        raise ValueError("need at least 6 taught points")
    raws = [s["raw"] for s in samples]
    xyz = np.array([s["xyz"] for s in samples], dtype=float)
    q_deg = np.array([[raw_to_deg(r) for r in raw[:4]] for raw in raws])
    roll_raw = int(np.median([r[4] for r in raws])) if len(raws[0]) > 4 else MID_COUNT

    rng = np.random.default_rng(seed)
    cx, cy = xyz[:, 0].mean(), xyz[:, 1].mean()
    lo = np.array([-360, -360, -360, -360, cx - 800, cy - 800, -100, -80, 30, -60], float)
    hi = np.array([360, 360, 360, 360, cx + 800, cy + 800, 300, 80, 200, 60], float)

    best = None
    for signs in itertools.product([1, -1], repeat=4):
        for _ in range(starts_per_combo):
            v0 = np.array([
                rng.uniform(-180, 180), rng.uniform(-180, 180), rng.uniform(-180, 180), rng.uniform(-180, 180),
                cx + rng.uniform(-300, 300), cy + rng.uniform(-300, 300),
                rng.uniform(50, 150), rng.uniform(-20, 20), rng.uniform(80, 120), rng.uniform(-10, 10),
            ])
            try:
                r = least_squares(_residuals, v0, bounds=(lo, hi), args=(signs, q_deg, xyz),
                                  max_nfev=400)
            except ValueError:
                continue
            if best is None or r.cost < best[0].cost:
                best = (r, signs)

    r, signs = best
    model = _canonical(_model_from_vector(signs, r.x, roll_raw), raws)
    errors = []
    for raw, p in zip(raws, xyz):
        x, y, z, _ = model.fk(raw)
        errors.append(math.dist((x, y, z), p))
    model.rms_mm = float(np.sqrt(np.mean(np.square(errors))))
    # use the elbow solution the arm was actually in while teaching
    model.elbow_branch = 1 if np.median([wrap180(model.joint_angles(raw)[2]) for raw in raws]) >= 0 else -1
    return model


def point_errors(model: ArmModel, samples: list[dict]) -> list[float]:
    """Distance (mm) between each taught point and where the model puts it."""
    out = []
    for s in samples:
        x, y, z, _ = model.fk(s["raw"])
        out.append(math.dist((x, y, z), s["xyz"]))
    return out
