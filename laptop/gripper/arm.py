"""Arm motion for motors 1 to 5 (the laptop's job in Section III).

Moves are straight lines for the fingertip: the path is split into small
steps, each step is converted to motor positions with the arm model, and the
goals are sent to the motors at a steady rate. Every goal is checked against
the motor's own position limits (set when the arm was calibrated with
LeRobot) and the fingertip is never sent below min_tip_height_mm.
"""
from __future__ import annotations

import math
import time

from .feetech import ACCELERATION, GOAL_SPEED, FeetechBus, ServoError
from .kinematics import ArmModel, Unreachable

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


class ArmError(RuntimeError):
    pass


class Arm:
    def __init__(self, bus: FeetechBus, cfg: dict, model: ArmModel | None):
        self.bus = bus
        self.cfg = cfg
        self.model = model
        self.ids = [int(cfg["motor_ids"][j]) for j in JOINTS]
        self.limits: dict[int, tuple[int, int]] = {}
        self.margin = int(cfg.get("limit_margin", 20))
        self.min_z = float(cfg.get("min_tip_height_mm", 3))
        self.rate_hz = 25.0
        self._last_goal: list[int] | None = None

    # ---------------------------------------------------------- set up --
    def connect(self) -> None:
        self.bus.open()
        missing = [sid for sid in self.ids if not self.bus.ping(sid)]
        if missing:
            raise ArmError(f"arm motors {missing} did not answer on {self.bus.port}. "
                           "Is servo board 1 powered and in USB mode?")
        for sid in self.ids:
            lo, hi = self.bus.read_limits(sid)
            if hi <= lo:          # no limits stored: allow the full turn
                lo, hi = 0, 4095
            self.limits[sid] = (lo, hi)
            self.bus.write_u16(sid, GOAL_SPEED, int(self.cfg.get("joint_speed", 800)))
            self.bus.write_u8(sid, ACCELERATION, int(self.cfg.get("joint_acceleration", 30)))

    def close(self) -> None:
        self.bus.close()

    def torque(self, on: bool) -> None:
        if on:
            # hold the present position first so the arm does not jump
            pos = self.read_raw()
            self.bus.set_goal_positions(dict(zip(self.ids, pos)))
        self.bus.set_torque(self.ids, on)

    # ------------------------------------------------------------ read --
    def read_raw(self) -> list[int]:
        pos = self.bus.read_positions(self.ids)
        return [pos[sid] for sid in self.ids]

    def tip(self) -> tuple[float, float, float]:
        self._need_model()
        x, y, z, _ = self.model.fk(self.read_raw())
        return x, y, z

    # ------------------------------------------------------------ move --
    def _need_model(self) -> None:
        if self.model is None:
            raise ArmError("no arm model yet: run  python -m gripper.tools.teach_arm  first")

    def _check_limits(self, raw: list[int]) -> list[int]:
        for sid, value in zip(self.ids, raw):
            lo, hi = self.limits.get(sid, (0, 4095))
            if not (lo + self.margin <= value <= hi - self.margin):
                raise Unreachable(f"motor {sid} would need position {value}, outside its limits {lo}..{hi}")
        return raw

    def goal_for(self, x: float, y: float, z: float) -> list[int]:
        self._need_model()
        if z < self.min_z:
            raise Unreachable(f"z = {z:.1f} mm is below the {self.min_z} mm minimum fingertip height")
        return self._check_limits(self.model.ik(x, y, z))

    def send_joints(self, raw: list[int]) -> None:
        self.bus.set_goal_positions(dict(zip(self.ids, raw)))
        self._last_goal = list(raw)

    def wait_until_reached(self, raw: list[int], tol: int = 12, timeout_s: float = 6.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            now = self.read_raw()
            if all(abs(a - b) <= tol for a, b in zip(now, raw)):
                return
            time.sleep(0.02)
        # not an error: a loaded joint can sit a few counts off its goal

    def move_joints(self, raw: list[int], wait: bool = True) -> None:
        self._check_limits(raw)
        self.send_joints(raw)
        if wait:
            self.wait_until_reached(raw, timeout_s=8.0)
            time.sleep(0.2)

    def jump_to(self, x: float, y: float, z: float) -> None:
        """Moves to (x, y, z) with every joint turning at once. The path is
        NOT a straight line, so use this only up at hover height (leaving
        the park pose, or when a straight line would pass out of reach)."""
        self.move_joints(self.goal_for(x, y, z))

    def move_to(self, x: float, y: float, z: float, speed_mm_s: float | None = None,
                start: tuple[float, float, float] | None = None, settle_s: float = 0.15,
                stop_if=None) -> tuple[float, float, float]:
        """Moves the fingertip in a straight line to (x, y, z).

        stop_if: optional function checked at every step; if it returns True
        the arm stops early. Returns the point the arm was sent to."""
        speed = float(speed_mm_s or self.cfg.get("move_speed_mm_s", 60))
        x0, y0, z0 = start if start is not None else self.tip()
        dist = math.dist((x0, y0, z0), (x, y, z))
        step_mm = max(0.5, speed / self.rate_hz)
        n = max(1, int(math.ceil(dist / step_mm)))

        # check the whole path before moving at all
        points, path = [], []
        for i in range(1, n + 1):
            t = i / n
            p = (x0 + (x - x0) * t, y0 + (y - y0) * t, z0 + (z - z0) * t)
            points.append(p)
            path.append(self.goal_for(*p))

        period = 1.0 / self.rate_hz
        t_next = time.monotonic()
        last = 0
        for i, raw in enumerate(path):
            self.send_joints(raw)
            last = i
            if stop_if is not None and stop_if():
                break
            t_next += period
            delay = t_next - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        self.wait_until_reached(path[last])
        if settle_s > 0:
            time.sleep(settle_s)
        return points[last]

    def move_relative(self, dz: float, speed_mm_s: float | None = None,
                      reference: tuple[float, float, float] | None = None) -> tuple[float, float, float]:
        """Moves straight up (dz > 0) or down. Returns the new target point.

        reference: use this commanded point instead of the measured one, so
        small sag under load does not build up over several lifts.        """
        x, y, z = reference if reference is not None else self.tip()
        self.move_to(x, y, z + dz, speed_mm_s=speed_mm_s, start=(x, y, z))
        return x, y, z + dz


def connect_arm(cfg: dict, model: ArmModel | None) -> Arm:
    bus = FeetechBus(cfg["ports"]["arm"], int(cfg["arm"].get("baud", 1_000_000)))
    arm = Arm(bus, cfg["arm"], model)
    try:
        arm.connect()
    except ServoError as e:
        raise ArmError(str(e)) from e
    return arm
